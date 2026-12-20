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
use crate::types::{Backlight, OnOff};

use super::state::{DisplayData, DisplayPage, DisplayState, Power};

const DISPLAY_RETRY_INTERVAL: Duration = Duration::from_secs(1);

pub struct View<'a, I2cBus, DisplayPowerPin, R: SetDutyCycle, G: SetDutyCycle, B: SetDutyCycle> {
    current_state: DisplayState,
    needs_display_reset: bool,
    display: Lcd<I2cBus>,
    power_pin: DisplayPowerPin,
    backlight: Backlight<R, G, B>,
    state: &'a DisplayData,
    data: &'a StationData,
}

impl<'a, I2cBus, DisplayPowerPin, R, G, B> View<'a, I2cBus, DisplayPowerPin, R, G, B>
where
    I2cBus: I2c,
    DisplayPowerPin: OnOff,
    R: SetDutyCycle<Error: Into<Error<I2cBus::Error>>>,
    G: SetDutyCycle<Error: Into<Error<I2cBus::Error>>>,
    B: SetDutyCycle<Error: Into<Error<I2cBus::Error>>>,
{
    pub fn new(
        display: Lcd<I2cBus>,
        backlight: Backlight<R, G, B>,
        power_pin: DisplayPowerPin,
        state: &'a DisplayData,
        data: &'a StationData,
    ) -> Self {
        Self {
            current_state: DisplayState::default(),
            needs_display_reset: false,
            display,
            power_pin,
            backlight,
            state,
            data,
        }
    }

    pub async fn task(&mut self) -> Result<(), Error<I2cBus::Error>> {
        loop {
            let should_retry_display =
                self.current_state.power == Power::On && self.needs_display_reset;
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
            if state.power == Power::On {
                self.power_pin.on();
                sleep_at_least(MicrosDuration::from_millis(200)).await;
                self.needs_display_reset = true;
                should_redraw = true;
            } else {
                self.power_pin.off();
                self.needs_display_reset = false;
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

        if should_redraw || self.needs_display_reset {
            self.refresh_display().await;
        }
    }

    fn set_backlight(&mut self, brightness_pct: u8) -> Result<(), Error<I2cBus::Error>> {
        match brightness_pct {
            0 => {
                self.backlight
                    .red
                    .set_duty_cycle_fully_off()
                    .map_err(Into::into)?;
                self.backlight
                    .green
                    .set_duty_cycle_fully_off()
                    .map_err(Into::into)?;
                self.backlight
                    .blue
                    .set_duty_cycle_fully_off()
                    .map_err(Into::into)?;
            }
            100 => {
                self.backlight
                    .red
                    .set_duty_cycle_fully_on()
                    .map_err(Into::into)?;
                self.backlight
                    .green
                    .set_duty_cycle_fully_on()
                    .map_err(Into::into)?;
                self.backlight
                    .blue
                    .set_duty_cycle_fully_on()
                    .map_err(Into::into)?;
            }
            pct => {
                self.backlight
                    .red
                    .set_duty_cycle_percent(pct)
                    .map_err(Into::into)?;
                self.backlight
                    .green
                    .set_duty_cycle_percent(pct)
                    .map_err(Into::into)?;
                self.backlight
                    .blue
                    .set_duty_cycle_percent(pct)
                    .map_err(Into::into)?;
            }
        }

        Ok(())
    }

    async fn refresh_display(&mut self) {
        if self.current_state.power == Power::Off {
            return;
        }

        if self.needs_display_reset {
            if let Err(err) = self.display.reset().await {
                debug_rprintln!("LCD reset error: {:?}", err);
                return;
            }
            self.needs_display_reset = false;
        }

        if let Err(err) = self.update_display(self.data).await {
            debug_rprintln!("LCD update error: {:?}", err);
            // Re-run ST7036 initialization on the next refresh in case a bus glitch or
            // brownout corrupted the controller configuration.
            self.needs_display_reset = true;
        }
    }

    async fn update_display(&mut self, data: &StationData) -> Result<(), Error<I2cBus::Error>> {
        if self.current_state.power == Power::Off {
            // No update needed
            return Ok(());
        }

        match self.current_state.page {
            DisplayPage::AirData => self.show_air_data(&data.sensor_data()).await,
            DisplayPage::BatteryStatus => self.show_battery_status(&data.sensor_data()),
            DisplayPage::ChargerStatus => self.show_charger_status(&data.sensor_data()),
            DisplayPage::History(timestamp) => self.show_history(data, timestamp).await,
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
