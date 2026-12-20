use core::convert::Infallible;

use bq24259::BQ24259;
use embedded_hal::i2c::I2c;
use futures::FutureExt;
use rtt_target::debug_rprintln;

use crate::station_data::StationData;
use crate::time::{Duration, now, timeout};
use crate::types::{EventWaiter, OnOff, VoltageReader, Watchdog};

pub struct Charger<'a, I2cBus, ChargerEvent, VBat, UsbPower, Wd> {
    charger: BQ24259<I2cBus>,
    charger_event: ChargerEvent,
    vbat: VBat,
    usb_power: UsbPower,
    watchdog: Wd,
    system_data: &'a StationData,
    power_good: bool,
}

impl<'a, I2cBus, ChargerEvent, VBat, UsbPower, Wd>
    Charger<'a, I2cBus, ChargerEvent, VBat, UsbPower, Wd>
where
    I2cBus: I2c,
    ChargerEvent: EventWaiter,
    VBat: VoltageReader,
    UsbPower: OnOff,
    Wd: Watchdog,
{
    pub fn new(
        charger: BQ24259<I2cBus>,
        charger_event: ChargerEvent,
        vbat: VBat,
        usb_power: UsbPower,
        watchdog: Wd,
        system_data: &'a StationData,
    ) -> Self {
        Self {
            charger,
            charger_event,
            vbat,
            usb_power,
            watchdog,
            system_data,
            power_good: false,
        }
    }

    pub async fn task(&mut self) {
        self.watchdog.feed();
        self.reset_charger_watchdog();
        self.update_battery_state();
        match self.update_charger_state() {
            Ok(power_good) => self.power_good = power_good,
            Err(err) => debug_rprintln!("charger status error: {:?}", err),
        }
        self.report_power_state();

        loop {
            // Default charger watchdog timeout is 40 seconds.
            // IWDG timeout is 32.7 seconds.
            let _ = timeout(
                Duration::from_secs(31),
                self.charger_event.wait().map(Ok::<(), Infallible>),
            )
            .await;

            debug_rprintln!("charger watchdog reset");

            // Feed IWDG before touching I2C so a bus fault never starves the hardware watchdog.
            self.watchdog.feed();
            self.reset_charger_watchdog();
            self.update_battery_state();

            // Refresh status and faults on every wakeup (both INT edges and 31 s watchdog ticks)
            // so PG, charge state, and cleared faults self-heal if a 256 µs INT pulse is missed.
            match self.update_charger_state() {
                Ok(power_good) => {
                    if power_good != self.power_good {
                        self.power_good = power_good;
                        self.report_power_state();
                    }
                }
                Err(err) => debug_rprintln!("charger status error: {:?}", err),
            }

            self.system_data.maybe_record_history(now().await);
        }
    }

    fn reset_charger_watchdog(&mut self) {
        if let Err(err) = self.charger.reset_watchdog() {
            debug_rprintln!("charger watchdog error: {:?}", err);
        }
    }

    fn report_power_state(&mut self) {
        if self.power_good {
            self.usb_power.on();
        } else {
            self.usb_power.off();
        }
    }

    fn update_charger_state(&mut self) -> Result<bool, I2cBus::Error> {
        let charger_status = self.charger.status()?;
        self.system_data.set_charger_status(charger_status);

        // First read returns fault that triggered the interrupt.
        self.charger.new_fault()?;
        // Second read returns current state.
        self.system_data
            .set_charger_faults(self.charger.new_fault()?);

        Ok(charger_status.pg())
    }

    fn update_battery_state(&mut self) {
        self.system_data
            .set_battery_millivolts(self.vbat.millivolts());
    }
}

#[cfg(test)]
mod tests {
    use core::cell::Cell;
    use core::pin::pin;

    use async_scheduler::executor::LocalExecutor;
    use bq24259::registers::{Chrg, REG_NEW_FAULT, REG_POWER_ON_CONFIGURATION, REG_SYSTEM_STATUS};
    use embedded_hal::i2c::{Error as HalI2cError, ErrorKind, ErrorType, Operation};
    use futures::select_biased;

    use crate::time::sleep;
    use crate::time::tests::SimEnv;

    use super::*;

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    struct MockBusError;

    impl HalI2cError for MockBusError {
        fn kind(&self) -> ErrorKind {
            ErrorKind::NoAcknowledge(embedded_hal::i2c::NoAcknowledgeSource::Unknown)
        }
    }

    struct MockChargerI2c {
        reg_power_on: u8,
        reg_status: u8,
        reg_fault: u8,
        last_reg: u8,
        watchdog_resets: usize,
        fail_on_reset: Option<usize>,
        power_good_from_reset: usize,
    }

    impl ErrorType for MockChargerI2c {
        type Error = MockBusError;
    }

    impl I2c for MockChargerI2c {
        fn transaction(
            &mut self,
            _address: u8,
            operations: &mut [Operation<'_>],
        ) -> Result<(), Self::Error> {
            for op in operations {
                match op {
                    Operation::Write(bytes) => {
                        self.last_reg = bytes[0];
                        // BQ24259::reset_watchdog starts with a 1-byte register pointer write
                        // to read REG_POWER_ON_CONFIGURATION before writing back the reset bit.
                        if bytes.len() == 1 && bytes[0] == REG_POWER_ON_CONFIGURATION {
                            self.watchdog_resets += 1;
                            if self.watchdog_resets >= self.power_good_from_reset {
                                self.reg_status = (1 << 2) | (0b10 << 4); // PG = 1, FastCharging
                            }
                        }
                        if self.fail_on_reset == Some(self.watchdog_resets) {
                            return Err(MockBusError);
                        }
                        if bytes.len() == 2 && bytes[0] == REG_POWER_ON_CONFIGURATION {
                            self.reg_power_on = bytes[1];
                        }
                    }
                    Operation::Read(buf) => {
                        if self.fail_on_reset == Some(self.watchdog_resets) {
                            return Err(MockBusError);
                        }
                        buf[0] = match self.last_reg {
                            REG_POWER_ON_CONFIGURATION => self.reg_power_on,
                            REG_SYSTEM_STATUS => self.reg_status,
                            REG_NEW_FAULT => self.reg_fault,
                            _ => 0,
                        };
                    }
                }
            }
            Ok(())
        }
    }

    struct NeverEvent;

    impl EventWaiter for NeverEvent {
        async fn wait(&self) {
            core::future::pending().await
        }
    }

    struct ConstVBat(u16);

    impl VoltageReader for ConstVBat {
        fn millivolts(&mut self) -> u16 {
            self.0
        }
    }

    struct TrackUsbPower<'a>(&'a Cell<Option<bool>>);

    impl OnOff for TrackUsbPower<'_> {
        fn on(&mut self) {
            self.0.set(Some(true));
        }

        fn off(&mut self) {
            self.0.set(Some(false));
        }
    }

    struct CountWatchdog<'a>(&'a Cell<usize>);

    impl Watchdog for CountWatchdog<'_> {
        fn feed(&mut self) {
            self.0.set(self.0.get() + 1);
        }
    }

    #[test]
    fn watchdog_timeout_refreshes_charger_status_without_interrupt() {
        let env = SimEnv::default();
        let data = StationData::new();
        let usb_state = Cell::new(None);
        let feeds = Cell::new(0);

        let i2c = MockChargerI2c {
            reg_power_on: 0,
            reg_status: 0, // PG = 0 at boot
            reg_fault: 0,
            last_reg: 0,
            watchdog_resets: 0,
            fail_on_reset: None,
            power_good_from_reset: 2,
        };

        let mut charger = Charger::new(
            BQ24259::new(i2c),
            NeverEvent,
            ConstVBat(3950),
            TrackUsbPower(&usb_state),
            CountWatchdog(&feeds),
            &data,
        );

        LocalExecutor::new(&env).run([pin!(async {
            select_biased! {
                () = charger.task().fuse() => unreachable!("charger task should not exit"),
                () = sleep(Duration::from_secs(40)).fuse() => {}
            }
        })]);

        assert_eq!(feeds.get(), 2);
        assert_eq!(usb_state.get(), Some(true));
        assert!(data.sensor_data().charger_status.pg());
        assert_eq!(data.sensor_data().charger_status.chrg(), Chrg::FastCharging);
        assert_eq!(data.sensor_data().battery_millivolts, 3950);
    }

    #[test]
    fn transient_i2c_error_still_feeds_watchdog_and_recovers() {
        let env = SimEnv::default();
        let data = StationData::new();
        let usb_state = Cell::new(None);
        let feeds = Cell::new(0);

        let i2c = MockChargerI2c {
            reg_power_on: 0,
            reg_status: 0,
            reg_fault: 0,
            last_reg: 0,
            watchdog_resets: 0,
            fail_on_reset: Some(2),
            power_good_from_reset: 2,
        };

        let mut charger = Charger::new(
            BQ24259::new(i2c),
            NeverEvent,
            ConstVBat(4010),
            TrackUsbPower(&usb_state),
            CountWatchdog(&feeds),
            &data,
        );

        LocalExecutor::new(&env).run([pin!(async {
            select_biased! {
                () = charger.task().fuse() => unreachable!("charger task should not exit"),
                () = sleep(Duration::from_secs(70)).fuse() => {}
            }
        })]);

        // Watchdog fed at boot (0 s), during the failed I2C cycle (31 s), and on recovery (62 s).
        assert_eq!(feeds.get(), 3);
        assert_eq!(usb_state.get(), Some(true));
        assert!(data.sensor_data().charger_status.pg());
        assert_eq!(data.sensor_data().charger_status.chrg(), Chrg::FastCharging);
        assert_eq!(data.sensor_data().battery_millivolts, 4010);
    }
}
