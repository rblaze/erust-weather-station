use core::pin::pin;

use bq24259::registers::Chrg;
use embedded_hal::i2c::I2c;
use embedded_hal::pwm::SetDutyCycle;
use futures::{FutureExt, select_biased};
use rtt_target::debug_rprintln;

use crate::error::Error;
use crate::screen::Lcd;
use crate::station_data::{SensorData, StationData};
use crate::time::{Duration, Instant, MicrosDuration, now, sleep, sleep_at_least};
use crate::types::{Backlight, DeepSleepControl};

use super::state::{DisplayData, DisplayPage, DisplayState, Power};

const DISPLAY_RETRY_INTERVAL: Duration = Duration::from_secs(1);
// ST7036 requires >= 40 ms after VDD rises above 2.7 V before accepting instructions.
const POWER_ON_RESET_DELAY: MicrosDuration = MicrosDuration::from_millis(40);

pub struct View<'a, E: DeepSleepControl, I2cBus, R: SetDutyCycle, G: SetDutyCycle, B: SetDutyCycle>
{
    current_state: DisplayState,
    needs_power_sync: bool,
    display: Lcd<I2cBus>,
    backlight: Backlight<R, G, B>,
    deep_sleep_control: &'a E,
    deep_sleep_lock: Option<E::DeepSleepLock<'a>>,
    state: &'a DisplayData,
    data: &'a StationData,
}

impl<'a, E, I2cBus, R, G, B> View<'a, E, I2cBus, R, G, B>
where
    E: DeepSleepControl,
    I2cBus: I2c,
    R: SetDutyCycle<Error: Into<Error<I2cBus::Error>>>,
    G: SetDutyCycle<Error: Into<Error<I2cBus::Error>>>,
    B: SetDutyCycle<Error: Into<Error<I2cBus::Error>>>,
{
    pub fn new(
        display: Lcd<I2cBus>,
        backlight: Backlight<R, G, B>,
        deep_sleep_control: &'a E,
        state: &'a DisplayData,
        data: &'a StationData,
    ) -> Self {
        Self {
            current_state: DisplayState::default(),
            needs_power_sync: false,
            display,
            backlight,
            deep_sleep_control,
            deep_sleep_lock: None,
            state,
            data,
        }
    }

    pub async fn task(&mut self) -> Result<(), Error<I2cBus::Error>> {
        sleep_at_least(POWER_ON_RESET_DELAY).await;

        loop {
            let should_retry_display = self.needs_power_sync;
            let state_waiter = pin!(self.state.wait_for_update());
            let data_waiter = pin!(self.data.wait_for_update());
            let retry_waiter = pin!(async {
                if should_retry_display {
                    sleep(DISPLAY_RETRY_INTERVAL).await;
                } else {
                    core::future::pending::<()>().await;
                }
            });

            select_biased! {
                v = state_waiter.fuse() => {
                    match v? {
                        Some(new_state) => self.update_state(&new_state).await,
                        None => self.refresh_display().await,
                    }
                },
                v = data_waiter.fuse() => {
                    v?;
                    self.refresh_display().await;
                },
                () = retry_waiter.fuse() => {
                    self.refresh_display().await;
                },
            }
        }
    }

    async fn update_state(&mut self, state: &DisplayState) {
        let mut should_redraw = self.current_state.page != state.page;

        if state.power != self.current_state.power {
            self.needs_power_sync = true;
            if state.power == Power::On {
                should_redraw = true;
            }
        }

        if state.backlight != self.current_state.backlight {
            debug_rprintln!("backlight {}%", state.backlight.brightness_pct);
            if let Err(err) = self.set_backlight(state.backlight.brightness_pct) {
                debug_rprintln!("backlight error: {:?}", err);
            }
        }

        // Record the new UI state before talking to the LCD so transient I2C errors do not
        // desynchronize power or page tracking.
        self.current_state = *state;

        if should_redraw || self.needs_power_sync {
            self.refresh_display().await;
        }
    }

    fn set_backlight(&mut self, brightness_pct: u8) -> Result<(), Error<I2cBus::Error>> {
        self.backlight
            .red
            .set_duty_cycle_percent(brightness_pct)
            .map_err(Into::into)?;
        self.backlight
            .green
            .set_duty_cycle_percent(brightness_pct)
            .map_err(Into::into)?;
        self.backlight
            .blue
            .set_duty_cycle_percent(brightness_pct)
            .map_err(Into::into)?;

        // TIM4 latches static Low (0%) and High (100%) outputs immediately, whereas
        // intermediate duty cycles require TIM4's clock to stay active in Sleep mode.
        if brightness_pct == 0 || brightness_pct >= 100 {
            self.deep_sleep_lock = None;
        } else {
            self.deep_sleep_lock
                .get_or_insert_with(|| self.deep_sleep_control.lock_deep_sleep());
        }

        Ok(())
    }

    async fn refresh_display(&mut self) {
        if let Err(err) = self.update_display().await {
            debug_rprintln!("LCD error: {:?}", err);
            // Retry the power transition or re-initialize ST7036 on the next refresh in case
            // a bus glitch or brownout corrupted the controller configuration.
            self.needs_power_sync = true;
        }
    }

    async fn update_display(&mut self) -> Result<(), Error<I2cBus::Error>> {
        if self.current_state.power == Power::Off {
            if self.needs_power_sync {
                self.display.power_down().await?;
                self.needs_power_sync = false;
            }
            return Ok(());
        }

        if self.needs_power_sync {
            self.display.reset().await?;
            self.needs_power_sync = false;
        }

        match self.current_state.page {
            DisplayPage::AirData => self.show_air_data(&self.data.sensor_data()).await,
            DisplayPage::BatteryStatus => self.show_battery_status(&self.data.sensor_data()),
            DisplayPage::ChargerStatus => self.show_charger_status(&self.data.sensor_data()),
            DisplayPage::History(timestamp) => self.show_history(self.data, timestamp).await,
        }
    }

    async fn show_air_data(&mut self, data: &SensorData) -> Result<(), Error<I2cBus::Error>> {
        self.display.write_line(
            0,
            format_args!(
                "{} ppm {:.0}\u{df}C {:.0}% RH",
                data.co2_ppm, data.temp_celsius, data.humidity_percent
            ),
        )?;

        let uptime_secs = now().await.duration_since_epoch().as_secs();
        match data.voc_index {
            Some(voc_index) => self
                .display
                .write_line(1, format_args!("VOC {} up {}", voc_index, uptime_secs))?,
            None => self
                .display
                .write_line(1, format_args!("no VOC up {}", uptime_secs))?,
        }

        Ok(())
    }

    fn show_battery_status(&mut self, data: &SensorData) -> Result<(), Error<I2cBus::Error>> {
        self.display
            .write_line(0, format_args!("{:?}", data.charger_status.chrg()))?;
        self.display.write_line(
            1,
            format_args!(
                "vbat {}.{:02}V",
                data.battery_millivolts / 1000,
                data.battery_millivolts % 1000 / 10
            ),
        )?;

        Ok(())
    }

    fn show_charger_status(&mut self, data: &SensorData) -> Result<(), Error<I2cBus::Error>> {
        self.display.write_line(
            0,
            format_args!("status {:08b}", u8::from(data.charger_status)),
        )?;

        let fault_bits = u8::from(data.charger_faults);
        if fault_bits == 0 {
            self.display.write_line(1, format_args!("no faults"))?;
        } else {
            self.display
                .write_line(1, format_args!("faults {:08b}", fault_bits))?;
        }

        Ok(())
    }

    async fn show_history(
        &mut self,
        data: &StationData,
        timestamp: Instant,
    ) -> Result<(), Error<I2cBus::Error>> {
        match data.get_history_at(timestamp) {
            Some(entry) => {
                let age = now().await.checked_duration_since(entry.timestamp);
                let power_symbol =
                    if entry.snapshot.charger_status.chrg() == Chrg::ChargeTermination {
                        "="
                    } else if entry.snapshot.charger_status.pg() {
                        "\u{17}"
                    } else {
                        ""
                    };

                self.display.write_line(
                    0,
                    format_args!(
                        "{}m: {}vbat {}.{:02}V",
                        age.map_or(999999, |age| age.as_minutes()),
                        power_symbol,
                        entry.snapshot.battery_millivolts / 1000,
                        entry.snapshot.battery_millivolts % 1000 / 10
                    ),
                )?;

                self.display.write_line(
                    1,
                    format_args!(
                        "{} ppm {:.0}\u{df}C {:.0}% RH",
                        entry.snapshot.co2_ppm,
                        entry.snapshot.temp_celsius,
                        entry.snapshot.humidity_percent
                    ),
                )?;
            }
            None => {
                self.display.write_line(0, format_args!("end of history"))?;
                self.display.clear_line(1)?;
            }
        }

        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use core::cell::RefCell;
    use core::convert::Infallible;

    use async_scheduler::executor::LocalExecutor;
    use embedded_hal::i2c::{Error as HalI2cError, ErrorKind, ErrorType, Operation};
    use embedded_hal::pwm::ErrorType as PwmErrorType;

    use crate::time::tests::SimEnv;

    use super::*;

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    struct MockLcdError;

    impl HalI2cError for MockLcdError {
        fn kind(&self) -> ErrorKind {
            ErrorKind::NoAcknowledge(embedded_hal::i2c::NoAcknowledgeSource::Address)
        }
    }

    struct MockLcdBus<'a>(&'a RefCell<MockLcdState>);

    struct MockLcdState {
        fail_next_write: bool,
        entry_mode_count: usize,
        booster_off_count: usize,
        row1: [u8; 20],
    }

    impl ErrorType for MockLcdBus<'_> {
        type Error = MockLcdError;
    }

    impl I2c for MockLcdBus<'_> {
        fn transaction(
            &mut self,
            _address: u8,
            operations: &mut [Operation<'_>],
        ) -> Result<(), Self::Error> {
            let mut state = self.0.borrow_mut();
            for op in operations {
                if let Operation::Write(bytes) = op {
                    if state.fail_next_write {
                        state.fail_next_write = false;
                        return Err(MockLcdError);
                    }
                    // 0x06 is Entry Mode Set (last command in Lcd::reset).
                    // 0x52 is Power/ICON/Contrast Set with Ion=0, Bon=0 (last command in
                    // Lcd::power_down).
                    if *bytes == [0x00, 0x06] {
                        state.entry_mode_count += 1;
                    } else if *bytes == [0x00, 0x52] {
                        state.booster_off_count += 1;
                    } else if bytes.len() == 21 && bytes[0] == 0x40 {
                        state.row1.copy_from_slice(&bytes[1..]);
                    }
                }
            }
            Ok(())
        }
    }

    struct NoopPwm;

    impl PwmErrorType for NoopPwm {
        type Error = Infallible;
    }

    impl SetDutyCycle for NoopPwm {
        fn max_duty_cycle(&self) -> u16 {
            100
        }

        fn set_duty_cycle(&mut self, _duty: u16) -> Result<(), Self::Error> {
            Ok(())
        }
    }

    #[test]
    fn view_powers_down_in_software_and_retries_transient_i2c_errors() {
        let env = SimEnv::default();
        let data = StationData::new();
        let state = DisplayData::new();
        let lcd_state = RefCell::new(MockLcdState {
            fail_next_write: true, // Fail initial power-on Lcd::reset()
            entry_mode_count: 0,
            booster_off_count: 0,
            row1: [b' '; 20],
        });

        data.set_battery_millivolts(4050);
        // Use BatteryStatus (non-periodic page) to verify retry_waiter recovers without
        // relying on AirData's 1 Hz uptime refresh.
        state.show_next_page(Instant::from_ticks(0));
        state.set_display_power(Power::On);

        let mut view = View::new(
            Lcd::new(MockLcdBus(&lcd_state)),
            Backlight {
                red: NoopPwm,
                green: NoopPwm,
                blue: NoopPwm,
            },
            &env,
            &state,
            &data,
        );

        LocalExecutor::new(&env).run([pin!(async {
            select_biased! {
                res = view.task().fuse() => panic!("view task unexpectedly exited: {res:?}"),
                () = async {
                    // Wait past 40 ms POR + 1 s retry + 200 ms follower stabilization.
                    sleep(Duration::from_secs(2)).await;
                    assert_eq!(lcd_state.borrow().entry_mode_count, 1);
                    assert_eq!(&lcd_state.borrow().row1, b"vbat 4.05V          ");

                    // Inject a transient I2C error during a row update and verify View
                    // re-runs Lcd::reset() and redraws 1 s later.
                    lcd_state.borrow_mut().fail_next_write = true;
                    data.set_battery_millivolts(3820);
                    sleep(Duration::from_secs(2)).await;
                    assert_eq!(lcd_state.borrow().entry_mode_count, 2);
                    assert_eq!(&lcd_state.borrow().row1, b"vbat 3.82V          ");

                    // Inject a transient I2C error during software power-down and verify View
                    // retries Lcd::power_down() 1 s later.
                    lcd_state.borrow_mut().fail_next_write = true;
                    state.set_display_power(Power::Off);
                    sleep(Duration::from_secs(2)).await;
                }.fuse() => {}
            }
        })]);

        assert_eq!(lcd_state.borrow().booster_off_count, 1);
    }

    #[test]
    fn view_locks_deep_sleep_only_for_intermediate_backlight_pwm() {
        let env = SimEnv::default();
        let data = StationData::new();
        let state = DisplayData::new();
        let lcd_state = RefCell::new(MockLcdState {
            fail_next_write: false,
            entry_mode_count: 0,
            booster_off_count: 0,
            row1: [b' '; 20],
        });

        state.show_next_page(Instant::from_ticks(0));
        state.set_display_power(Power::On);

        let mut view = View::new(
            Lcd::new(MockLcdBus(&lcd_state)),
            Backlight {
                red: NoopPwm,
                green: NoopPwm,
                blue: NoopPwm,
            },
            &env,
            &state,
            &data,
        );

        LocalExecutor::new(&env).run([pin!(async {
            select_biased! {
                res = view.task().fuse() => panic!("view task unexpectedly exited: {res:?}"),
                () = async {
                    sleep(Duration::from_secs(1)).await;
                    assert_eq!(env.deep_sleep_lock_count(), 0);

                    // 0% -> 50%: acquire deep sleep lock.
                    state.set_next_backlight_mode();
                    sleep(Duration::from_secs(1)).await;
                    assert_eq!(env.deep_sleep_lock_count(), 1);

                    // 50% -> 100%: release deep sleep lock.
                    state.set_next_backlight_mode();
                    sleep(Duration::from_secs(1)).await;
                    assert_eq!(env.deep_sleep_lock_count(), 0);

                    // 100% -> 0%: keep deep sleep unlocked.
                    state.set_next_backlight_mode();
                    sleep(Duration::from_secs(1)).await;
                    assert_eq!(env.deep_sleep_lock_count(), 0);

                    // 0% -> 50%: re-acquire deep sleep lock before exiting to verify Drop.
                    state.set_next_backlight_mode();
                    sleep(Duration::from_secs(1)).await;
                    assert_eq!(env.deep_sleep_lock_count(), 1);
                }.fuse() => {}
            }
        })]);

        drop(view);
        assert_eq!(env.deep_sleep_lock_count(), 0);
    }
}
