#![allow(unsafe_code)]

use embedded_hal::digital::{InputPin, OutputPin};
use stm32g0_hal::adc::{Adc, AdcExt};
use stm32g0_hal::exti::{Event, ExtiExt};
use stm32g0_hal::gpio::gpiob::{PB2, PB6, PB7, PB8, PB9, PB10, PB11, PB12, PB13, PB14, PB15};
use stm32g0_hal::gpio::{Analog, GpioExt, Input, PinState, PullUp, PushPull, SignalEdge};
use stm32g0_hal::i2c::{self, I2c, I2cExt};
use stm32g0_hal::iwdg::{self, Iwdg, IwdgExt, IwdgPrescaler};
use stm32g0_hal::pac::{CorePeripherals, Peripherals};
use stm32g0_hal::pac::{EXTI, I2C3, NVIC, SYSCFG, TIM4};
use stm32g0_hal::pac::{Interrupt, interrupt};
use stm32g0_hal::pwr::PwrExt;
use stm32g0_hal::rcc::config::{Config, Prescaler};
use stm32g0_hal::rcc::{RccExt, ResetEnable};
use stm32g0_hal::timer::{Channel1, Channel2, Channel3, LptimExt, PwmPin, TimerExt};
use stm32g0_hal::usb::UsbExt;

use firmware::error::Error;

use crate::system_time::Ticker;
use crate::usb::{UsbPowerControl, UsbSerialPort};

pub type I2cBus = I2c<I2C3>;
pub type I2cError = <I2cBus as embedded_hal::i2c::ErrorType>::Error;

pub struct Joystick {
    up: PB13<Input<PullUp>>,
    down: PB14<Input<PullUp>>,
    left: PB11<Input<PullUp>>,
    right: PB12<Input<PullUp>>,
    select: PB15<Input<PullUp>>,
    button: PB10<Input<PullUp>>,
}

impl firmware::types::Joystick for Joystick {
    fn up(&mut self) -> bool {
        self.up.is_low().expect("use into_ok()")
    }

    fn down(&mut self) -> bool {
        self.down.is_low().expect("use into_ok()")
    }

    fn left(&mut self) -> bool {
        self.left.is_low().expect("use into_ok()")
    }

    fn right(&mut self) -> bool {
        self.right.is_low().expect("use into_ok()")
    }

    fn select(&mut self) -> bool {
        self.select.is_low().expect("use into_ok()")
    }

    fn button(&mut self) -> bool {
        self.button.is_low().expect("use into_ok()")
    }
}

impl firmware::types::EventWaiter for Joystick {
    async fn wait(&self) {
        JOYSTICK_EVENT.read().await.expect("use into_ok()");
    }
}

pub struct VBat {
    adc: Adc,
    vbat: PB2<Analog>,
}

impl VBat {
    // Ratio of the voltage divider on the board.
    const VBAT_NUMERATOR: u32 = 1622;
    const VBAT_DENOMINATOR: u32 = 1000;
}

impl firmware::types::VoltageReader for VBat {
    fn millivolts(&mut self) -> u16 {
        // Refresh cached VDDA/VREF+ via VREFINT so VBat stays accurate if
        // VDD droops near regulator dropout as the battery discharges.
        self.adc.read_vref();
        let adc_mv = self.adc.read_voltage(&mut self.vbat);
        let battery_mv = adc_mv as u32 * Self::VBAT_NUMERATOR / Self::VBAT_DENOMINATOR;
        battery_mv as u16
    }
}

pub type Backlight = firmware::types::Backlight<
    PwmPin<TIM4, Channel1, PB6<Analog>>,
    PwmPin<TIM4, Channel2, PB7<Analog>>,
    PwmPin<TIM4, Channel3, PB8<Analog>>,
>;

pub struct DisplayPowerPin(PB9<stm32g0_hal::gpio::Output<PushPull>>);

impl DisplayPowerPin {
    fn new(pin: PB9<stm32g0_hal::gpio::Output<PushPull>>) -> Self {
        Self(pin)
    }
}

impl firmware::types::OnOff for DisplayPowerPin {
    fn on(&mut self) {
        self.0.set_low().expect("use into_ok()");
    }

    fn off(&mut self) {
        self.0.set_high().expect("use into_ok()");
    }
}

pub struct EventWaiter(&'static async_scheduler::sync::mailbox::Mailbox<()>);

impl EventWaiter {
    pub fn new(event: &'static async_scheduler::sync::mailbox::Mailbox<()>) -> Self {
        Self(event)
    }
}

impl firmware::types::EventWaiter for EventWaiter {
    async fn wait(&self) {
        self.0.read().await.expect("Error waiting for event")
    }
}

pub struct Watchdog(Iwdg);

impl firmware::types::Watchdog for Watchdog {
    fn feed(&mut self) {
        self.0.feed();
    }
}

pub struct Board {
    joystick: Joystick,
    vbat: VBat,
    backlight: Backlight,
    display_power: DisplayPowerPin,
    usb_serial: UsbSerialPort,
    usb_power: UsbPowerControl,
    charger_event: EventWaiter,
    i2c: I2cBus,
    watchdog: Watchdog,
}

impl firmware::types::Board for Board {
    type I2cError = I2cError;
    type I2cBus = I2cBus;
    type Joystick = Joystick;
    type VBat = VBat;
    type DisplayPower = DisplayPowerPin;
    type UsbSerial = UsbSerialPort;
    type UsbPower = UsbPowerControl;
    type ChargerEvent = EventWaiter;
    type Watchdog = Watchdog;
    type RedPwm = PwmPin<TIM4, Channel1, PB6<Analog>>;
    type GreenPwm = PwmPin<TIM4, Channel2, PB7<Analog>>;
    type BluePwm = PwmPin<TIM4, Channel3, PB8<Analog>>;

    fn split(self) -> firmware::types::BoardParts<Self> {
        firmware::types::BoardParts {
            joystick: self.joystick,
            vbat: self.vbat,
            backlight: self.backlight,
            display_power: self.display_power,
            usb_serial: self.usb_serial,
            usb_power: self.usb_power,
            charger_event: self.charger_event,
            i2c: self.i2c,
            watchdog: self.watchdog,
        }
    }
}

pub fn init() -> Result<(super::env::Env, Board), Error<I2cError>> {
    let _cp = CorePeripherals::take().ok_or(Error::AlreadyTaken)?;
    let mut dp = Peripherals::take().ok_or(Error::AlreadyTaken)?;

    // Enable debug while stopped to keep probe-rs happy while WFI
    // Enabling DMA resolves another instability issue:
    // https://github.com/probe-rs/probe-rs/issues/350
    #[cfg(debug_assertions)]
    {
        dp.DBG.cr().modify(|_, w| w.dbg_stop().set_bit());
        dp.RCC.ahbenr().modify(|_, w| w.dma1en().set_bit());
    }

    let mut pwr = dp.PWR.constrain(&mut dp.RCC);

    // Set clock to 16MHz.
    // Check I2C clock requirements (RM0444 32.4.4) before lowering.
    let clocks = Config::sysclk_hsi(Prescaler::Div1).enable_lsi();
    let mut rcc = dp.RCC.constrain(clocks, &mut pwr, &mut dp.FLASH);

    // Upon reset, UCPD dead-battery pull-down resistors may be connected on PB15, PA8, PD0,
    // or PD2. Clock SYSCFG, strobe UCPDx_STROBE in SYSCFG_CFGR1 to disconnect them (PB15 is
    // joystick.select), and gate SYSCFG back off once the APB write completes.
    SYSCFG::enable(&mut rcc);
    let syscfg = dp.SYSCFG;
    syscfg
        .cfgr1()
        .modify(|_, w| w.ucpd1_strobe().set_bit().ucpd2_strobe().set_bit());
    let _ = syscfg.cfgr1().read();
    SYSCFG::disable(&mut rcc);

    let gpiob = dp.GPIOB.split(&mut rcc);

    let _pwrctl = gpiob.pb0.into_push_pull_output_in_state(PinState::High);

    let pwm_channels = dp.TIM4.constrain().pwm(0, u16::MAX, &mut rcc);
    let mut adc = dp.ADC.constrain(&mut rcc);

    adc.calibrate();

    let mut joystick = Joystick {
        up: gpiob.pb13.into_pullup_input(),
        down: gpiob.pb14.into_pullup_input(),
        left: gpiob.pb11.into_pullup_input(),
        right: gpiob.pb12.into_pullup_input(),
        select: gpiob.pb15.into_pullup_input(),
        button: gpiob.pb10.into_pullup_input(),
    };

    let config = i2c::Config::from_cubemx(true, 0, 0x00503D58);
    let i2c = dp.I2C3.constrain(gpiob.pb4, gpiob.pb3, &config, &mut rcc);

    let system_timer = dp.LPTIM2.constrain();
    let ticker = Ticker::new(system_timer, &mut rcc);

    let mut exti = dp.EXTI;

    let mut charger_interrupt = gpiob.pb5.into_floating_input();
    charger_interrupt.make_interrupt_source(&mut exti);
    charger_interrupt.trigger_on_edge(SignalEdge::Falling, &mut exti);

    joystick.up.make_interrupt_source(&mut exti);
    joystick.up.trigger_on_edge(SignalEdge::Falling, &mut exti);
    joystick.down.make_interrupt_source(&mut exti);
    joystick
        .down
        .trigger_on_edge(SignalEdge::Falling, &mut exti);
    joystick.left.make_interrupt_source(&mut exti);
    joystick
        .left
        .trigger_on_edge(SignalEdge::Falling, &mut exti);
    joystick.right.make_interrupt_source(&mut exti);
    joystick
        .right
        .trigger_on_edge(SignalEdge::Falling, &mut exti);
    joystick.button.make_interrupt_source(&mut exti);
    joystick
        .button
        .trigger_on_edge(SignalEdge::Falling, &mut exti);
    joystick.select.make_interrupt_source(&mut exti);
    joystick
        .select
        .trigger_on_edge(SignalEdge::Falling, &mut exti);

    exti.listen(Event::Gpio5);
    exti.listen(Event::Gpio10);
    exti.listen(Event::Gpio11);
    exti.listen(Event::Gpio12);
    exti.listen(Event::Gpio13);
    exti.listen(Event::Gpio14);
    exti.listen(Event::Gpio15);
    exti.listen(Event::LpTim2);

    let usb = dp.USB.constrain(dp.CRS, &mut rcc);
    let usb_serial = super::usb::serial_port(usb, rcc);

    unsafe {
        NVIC::unmask(Interrupt::TIM7_LPTIM2);
        NVIC::unmask(Interrupt::EXTI4_15);
        NVIC::unmask(Interrupt::UCPD1_UCPD2_USB);
    }

    let mut iwdg = dp.IWDG.constrain();
    iwdg.start(IwdgPrescaler::DivideBy256, iwdg::MAX_RELOAD);

    Ok((
        super::env::Env::new(ticker),
        Board {
            joystick,
            vbat: VBat {
                adc,
                vbat: gpiob.pb2.into_analog(),
            },
            backlight: Backlight {
                red: pwm_channels.ch1.bind_pin(gpiob.pb6),
                green: pwm_channels.ch2.bind_pin(gpiob.pb7),
                blue: pwm_channels.ch3.bind_pin(gpiob.pb8),
            },
            display_power: DisplayPowerPin::new(
                gpiob.pb9.into_push_pull_output_in_state(PinState::High),
            ),
            usb_serial,
            usb_power: UsbPowerControl,
            charger_event: EventWaiter::new(&CHARGER_EVENT),
            i2c,
            watchdog: Watchdog(iwdg),
        },
    ))
}

static CHARGER_EVENT: async_scheduler::sync::mailbox::Mailbox<()> =
    async_scheduler::sync::mailbox::Mailbox::new();
static JOYSTICK_EVENT: async_scheduler::sync::mailbox::Mailbox<()> =
    async_scheduler::sync::mailbox::Mailbox::new();

#[interrupt]
fn EXTI4_15() {
    let mut exti = unsafe { EXTI::steal() };

    if exti.is_pending(Event::Gpio5, SignalEdge::Falling) {
        // Charger interrupt
        CHARGER_EVENT.post(());
        exti.unpend(Event::Gpio5);
    }

    if exti.fpr1().read().bits() != 0 {
        // Remaining lines are assigned to joystick.
        JOYSTICK_EVENT.post(());

        // Clear interrupt for joystick GPIO lines
        exti.fpr1().write(|w| {
            w.fpif10()
                .clear()
                .fpif11()
                .clear()
                .fpif12()
                .clear()
                .fpif13()
                .clear()
                .fpif14()
                .clear()
                .fpif15()
                .clear()
        });
    }
}
