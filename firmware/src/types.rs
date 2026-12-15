use embedded_hal::i2c::I2c;
use embedded_hal::pwm::SetDutyCycle;

use crate::error::Error;

pub trait EventWaiter {
    #[allow(async_fn_in_trait)]
    async fn wait(&self);
}

pub trait OnOff {
    fn on(&mut self);
    fn off(&mut self);
}

pub trait Watchdog {
    fn feed(&mut self);
}

pub trait Joystick {
    fn up(&mut self) -> bool;
    fn down(&mut self) -> bool;
    fn left(&mut self) -> bool;
    fn right(&mut self) -> bool;
    fn select(&mut self) -> bool;
    fn button(&mut self) -> bool;
}

pub trait VoltageReader {
    fn millivolts(&mut self) -> u16;
}

pub trait UsbSerial {
    type Error;

    /// Synchronously writes as much of `buf` as possible without blocking.
    fn write(&self, buf: &[u8]) -> Result<usize, Self::Error>;
}

pub struct Backlight<R: SetDutyCycle, G: SetDutyCycle, B: SetDutyCycle> {
    pub red: R,
    pub green: G,
    pub blue: B,
}

pub struct BoardParts<B: Board> {
    pub joystick: B::Joystick,
    pub vbat: B::VBat,
    pub backlight: Backlight<B::RedPwm, B::GreenPwm, B::BluePwm>,
    pub display_power: B::DisplayPower,
    pub usb_serial: B::UsbSerial,
    pub usb_power: B::UsbPower,
    pub charger_event: B::ChargerEvent,
    pub i2c: B::I2cBus,
    pub watchdog: B::Watchdog,
}

/// Hardware abstraction over all peripherals required to run the firmware.
pub trait Board: Sized {
    type I2cError: embedded_hal::i2c::Error;
    type I2cBus: I2c<Error = Self::I2cError>;
    type Joystick: Joystick + EventWaiter;
    type VBat: VoltageReader;
    type DisplayPower: OnOff;
    type UsbSerial: UsbSerial<Error: Into<Error<Self::I2cError>>>;
    type UsbPower: OnOff;
    type ChargerEvent: EventWaiter;
    type Watchdog: Watchdog;
    type RedPwm: SetDutyCycle<Error: Into<Error<Self::I2cError>>>;
    type GreenPwm: SetDutyCycle<Error: Into<Error<Self::I2cError>>>;
    type BluePwm: SetDutyCycle<Error: Into<Error<Self::I2cError>>>;

    /// Consumes the board handle and returns its individual peripheral drivers.
    fn split(self) -> BoardParts<Self>;
}
