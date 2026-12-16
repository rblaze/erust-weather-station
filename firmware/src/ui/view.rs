use core::pin::pin;

use bq24259::registers::Chrg;
use embedded_hal::i2c::I2c;
use embedded_hal::pwm::SetDutyCycle;
use futures::{FutureExt, select_biased};
use rtt_target::debug_rprintln;

use crate::error::Error;
use crate::screen::Lcd;
use crate::station_data::{SensorData, StationData};
use crate::time::{Instant, MicrosDuration, now, sleep_at_least};
use crate::types::{Backlight, OnOff};

use super::state::{DisplayData, DisplayPage, DisplayState, Power};

pub struct View<'a, I2cBus, DisplayPowerPin, R: SetDutyCycle, G: SetDutyCycle, B: SetDutyCycle> {
    current_state: DisplayState,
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
            display,
            power_pin,
            backlight,
            state,
            data,
        }
    }

    pub async fn task(&mut self) -> Result<(), Error<I2cBus::Error>> {
        loop {
            let state_waiter = pin!(self.state.wait_for_update());
            let data_waiter = pin!(self.data.wait_for_update());

            select_biased! {
                v = state_waiter.fuse() => {
                    match v? {
                        Some(new_state) => self.update_state(&new_state).await?,
                        None => self.update_display(self.data).await?,
                    }
                },
                v = data_waiter.fuse() => {
                    v?;
                    self.update_display(self.data).await?;
                },
            }
        }
    }

    async fn update_state(&mut self, state: &DisplayState) -> Result<(), Error<I2cBus::Error>> {
        let mut update_display = self.current_state.page != state.page;

        if state.power != self.current_state.power {
            if state.power == Power::On {
                // Turn on display
                self.power_pin.on();
                sleep_at_least(MicrosDuration::from_millis(200)).await;
                self.display.reset().await?;
                update_display = true;
            } else {
                // Turn off display
                self.power_pin.off();
            }
        }

        if state.backlight != self.current_state.backlight {
            debug_rprintln!("backlight {}%", state.backlight.brightness_pct);
            match state.backlight.brightness_pct {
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
        }

        // Update current_state: update_display() uses it.
        self.current_state = *state;

        if update_display {
            self.update_display(self.data).await?;
        }

        Ok(())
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
