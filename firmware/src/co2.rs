use core::fmt::Write;
use core::num::NonZero;

use embedded_hal::i2c::I2c;
use rtt_target::debug_rprintln;
use sensirion::scd4x::{Measurement, SCD4x};
use sensirion::sgp40::SGP40;
use sgp4x_gas_index_algorithm::{FixedVocAlgorithm, VocTuning};

use crate::error::Error;
use crate::station_data::StationData;
use crate::time::{Duration, MicrosDuration, now, sleep, sleep_at_least};
use crate::types::UsbSerial;

#[derive(Debug, Clone, Copy)]
struct PrintBuf<const N: usize> {
    buffer: [u8; N],
    offset: usize,
}

impl<const N: usize> PrintBuf<N> {
    fn new() -> Self {
        Self {
            buffer: [0; N],
            offset: 0,
        }
    }

    fn as_slice(&self) -> &[u8] {
        &self.buffer[..self.offset]
    }
}

impl<const N: usize> Write for PrintBuf<N> {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        for byte in s.as_bytes() {
            if self.offset >= N {
                break;
            }
            self.buffer[self.offset] = *byte;
            self.offset += 1;
        }

        Ok(())
    }
}

const CO2_SAMPLING_INTERVAL: Duration = Duration::from_secs(30);
const VOC_SAMPLING_INTERVAL: Duration = Duration::from_secs(10);
const POLL_RETRY_INTERVAL: Duration = Duration::from_secs(2);
const INIT_RETRY_INTERVAL: Duration = Duration::from_secs(5);
// Restart SCD4x periodic measurements if no reading arrives within two full sampling periods
// plus clock-drift margin (covers both I2C errors and silent power-cycles into Idle Mode).
const CO2_RESTART_TIMEOUT: Duration = Duration::from_secs(65);
// SCD4x `stop_periodic_measurement` max command execution time is 500 ms.
const CO2_STOP_DELAY: MicrosDuration = MicrosDuration::from_millis(500);

// Sensirion Low-Power Mode for SGP40 requires preheating the MOX hotplate for >= 170 ms before
// starting the 30 ms measurement, then turning the heater off (~200 ms active).
const VOC_PREHEAT_DELAY: MicrosDuration = MicrosDuration::from_millis(170);
const VOC_MEASURE_DELAY: MicrosDuration = MicrosDuration::from_millis(30);

// SGP40 datasheet Table 10 default compensation parameters (50% RH, 25 °C) used until the
// first SCD4x reading arrives.
const DEFAULT_RH_TICKS: u16 = 0x8000;
const DEFAULT_TEMP_TICKS: u16 = 0x6666;

pub async fn task<I2cBus, UsbSerialPort>(
    mut co2_sensor: SCD4x<I2cBus>,
    mut voc_sensor: SGP40<I2cBus>,
    serial: &UsbSerialPort,
    system_data: &StationData,
) -> Result<(), Error<I2cBus::Error>>
where
    I2cBus: I2c,
    UsbSerialPort: UsbSerial<Error: Into<Error<I2cBus::Error>>>,
{
    let mut voc_alg = FixedVocAlgorithm::try_with_config(
        core::time::Duration::from_secs(VOC_SAMPLING_INTERVAL.as_secs()),
        VocTuning::default(),
    )?;

    while let Err(err) = init_sensors(&mut co2_sensor, &mut voc_sensor).await {
        debug_rprintln!("air sensor init error: {:?}", err);
        sleep(INIT_RETRY_INTERVAL).await;
    }

    let start = now().await;
    let mut next_voc_poll = start;
    let mut next_co2_poll = start + CO2_SAMPLING_INTERVAL;
    let mut last_co2_ok = start;
    let mut co2_needs_restart = false;
    let mut comp_rh_ticks = DEFAULT_RH_TICKS;
    let mut comp_temp_ticks = DEFAULT_TEMP_TICKS;

    loop {
        let current = now().await;
        let next_deadline = next_voc_poll.min(next_co2_poll);
        if let Some(wait) = next_deadline.checked_duration_since(current)
            && wait.as_ticks() > 0
        {
            sleep(wait).await;
        }

        let current = now().await;
        let mut co2_measurement = None;

        if current >= next_co2_poll {
            if !co2_needs_restart {
                match poll_co2_once(&mut co2_sensor) {
                    Ok(Some(measurement)) => {
                        comp_rh_ticks = measurement.humidity_raw;
                        comp_temp_ticks = measurement.temp_raw;
                        system_data.set_co2_data(&measurement);
                        last_co2_ok = current;
                        next_co2_poll = current + CO2_SAMPLING_INTERVAL;
                        co2_measurement = Some(measurement);
                    }
                    result => {
                        if let Err(err) = result {
                            debug_rprintln!("CO2 sensor poll error: {:?}", err);
                        }
                        if current
                            .checked_duration_since(last_co2_ok)
                            .is_some_and(|elapsed| elapsed >= CO2_RESTART_TIMEOUT)
                        {
                            debug_rprintln!("CO2 sensor stalled, restarting periodic measurement");
                            co2_needs_restart = true;
                        } else {
                            // SCD4x runs on its own oscillator; retry shortly instead of waiting a
                            // full 30 s cycle when the MCU wakes slightly early.
                            next_co2_poll = current + POLL_RETRY_INTERVAL;
                        }
                    }
                }
            }

            if co2_needs_restart {
                match restart_co2_sensor(&mut co2_sensor).await {
                    Ok(()) => {
                        co2_needs_restart = false;
                        let restarted_at = now().await;
                        last_co2_ok = restarted_at;
                        next_co2_poll = restarted_at + CO2_SAMPLING_INTERVAL;
                    }
                    Err(err) => {
                        debug_rprintln!("CO2 sensor restart error: {:?}", err);
                        next_co2_poll = now().await + INIT_RETRY_INTERVAL;
                    }
                }
            }
        }

        if current >= next_voc_poll {
            match sample_voc_once(
                &mut voc_sensor,
                &mut voc_alg,
                comp_rh_ticks,
                comp_temp_ticks,
                system_data,
            )
            .await
            {
                Ok(()) => next_voc_poll = current + VOC_SAMPLING_INTERVAL,
                Err(err) => {
                    debug_rprintln!("VOC sensor poll error: {:?}", err);
                    next_voc_poll = now().await + POLL_RETRY_INTERVAL;
                }
            }
        }

        system_data.maybe_record_history(now().await);

        if let Some(measurement) = co2_measurement
            && let Err(err) =
                write_serial(serial, &measurement, system_data.sensor_data().voc_index)
        {
            debug_rprintln!("serial write error: {:?}", err);
        }
    }
}

async fn init_sensors<I2cBus: I2c>(
    co2_sensor: &mut SCD4x<I2cBus>,
    voc_sensor: &mut SGP40<I2cBus>,
) -> Result<(), Error<I2cBus::Error>> {
    // Reset sensor (SCD4x requires >= 1000 ms power-up and >= 500 ms stop_periodic_measurement).
    co2_sensor.stop_periodic_measurement()?;
    sleep_at_least(MicrosDuration::from_secs(1)).await;

    debug_rprintln!("SCD4x serial {}", co2_sensor.get_serial_number()?);
    debug_rprintln!("SCD4x type {}", co2_sensor.get_sensor_variant()?);
    debug_rprintln!("SGP40 serial {}", voc_sensor.get_serial_number()?);

    voc_sensor.start_self_test()?;
    co2_sensor.start_self_test()?;

    // SGP40 `measure_test` max execution time is 320 ms.
    sleep_at_least(MicrosDuration::from_millis(320)).await;
    let voc_self_test_result = voc_sensor.read_self_test_result();
    // SGP40 stays in self-test mode with the hotplate on until heater-off is sent.
    let voc_heater_off = voc_sensor.turn_heater_off();
    let voc_self_test_result = voc_self_test_result?;
    voc_heater_off?;
    debug_rprintln!(
        "SGP40 self test {}",
        if voc_self_test_result {
            "passed"
        } else {
            "failed"
        }
    );

    // SCD4x `perform_self_test` max execution time is 10 s.
    sleep_at_least(MicrosDuration::from_secs(10)).await;
    let co2_self_test_result = co2_sensor.read_self_test_result()?;
    debug_rprintln!(
        "SCD4x self test {}",
        if co2_self_test_result {
            "passed"
        } else {
            "failed"
        }
    );

    co2_sensor.start_low_power_periodic_measurement()?;
    Ok(())
}

async fn restart_co2_sensor<I2cBus: I2c>(
    co2_sensor: &mut SCD4x<I2cBus>,
) -> Result<(), Error<I2cBus::Error>> {
    co2_sensor.stop_periodic_measurement()?;
    sleep_at_least(CO2_STOP_DELAY).await;
    co2_sensor.start_low_power_periodic_measurement()?;
    Ok(())
}

fn poll_co2_once<I2cBus: I2c>(
    co2_sensor: &mut SCD4x<I2cBus>,
) -> Result<Option<Measurement>, Error<I2cBus::Error>> {
    if !co2_sensor.get_data_ready_status()? {
        return Ok(None);
    }

    let co2_measurement = co2_sensor.read_measurement()?;
    debug_rprintln!("{:?}", co2_measurement);
    Ok(Some(co2_measurement))
}

async fn sample_voc_once<I2cBus: I2c>(
    voc_sensor: &mut SGP40<I2cBus>,
    voc_alg: &mut FixedVocAlgorithm,
    rh_ticks: u16,
    temp_ticks: u16,
    system_data: &StationData,
) -> Result<(), Error<I2cBus::Error>> {
    // Turn on the hotplate with a warm-up command and wait >= 170 ms for thermal equilibrium.
    voc_sensor.start_measure_raw_signal_with_ticks(rh_ticks, temp_ticks)?;
    let measure_result = async {
        sleep_at_least(VOC_PREHEAT_DELAY).await;
        let _ = voc_sensor.read_measure_raw_signal_result()?;

        voc_sensor.start_measure_raw_signal_with_ticks(rh_ticks, temp_ticks)?;
        sleep_at_least(VOC_MEASURE_DELAY).await;
        voc_sensor.read_measure_raw_signal_result()
    }
    .await;

    // Always power down the hotplate once started, even if a read or CRC check failed.
    let heater_off_result = voc_sensor.turn_heater_off();
    let voc_measurement = measure_result?;
    let voc_index = voc_alg.process(voc_measurement);
    debug_rprintln!("VOC index: {:?}, raw {}", voc_index, voc_measurement);
    system_data.set_voc_index(voc_index);
    heater_off_result?;

    Ok(())
}

fn write_serial<I2cErr, UsbSerialPort>(
    serial: &UsbSerialPort,
    co2_measurement: &Measurement,
    voc_index: Option<NonZero<u16>>,
) -> Result<(), Error<I2cErr>>
where
    I2cErr: embedded_hal::i2c::Error,
    UsbSerialPort: UsbSerial<Error: Into<Error<I2cErr>>>,
{
    let mut buf = PrintBuf::<128>::new();
    match voc_index {
        Some(voc) => write!(buf, "{}, VOC {}\r\n", co2_measurement, voc)?,
        None => write!(buf, "{}, VOC n/a\r\n", co2_measurement)?,
    }
    serial.write(buf.as_slice()).map_err(Into::into)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use core::cell::{Cell, RefCell};
    use core::convert::Infallible;
    use core::pin::pin;

    use async_scheduler::executor::LocalExecutor;
    use embedded_hal::i2c::{Error as HalI2cError, ErrorKind, ErrorType, Operation};
    use embedded_hal_bus::i2c::RefCellDevice;
    use futures::{FutureExt, select_biased};
    use sensirion::scd4x::commands as scd4x_cmd;
    use sensirion::sgp40::commands as sgp40_cmd;

    use crate::time::tests::SimEnv;

    use super::*;

    const SCD4X_ADDR: u8 = 0x62;
    const SGP40_ADDR: u8 = 0x59;

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    struct MockBusError;

    impl HalI2cError for MockBusError {
        fn kind(&self) -> ErrorKind {
            ErrorKind::Bus
        }
    }

    fn crc8(word: [u8; 2]) -> u8 {
        let mut crc = 0xFF;
        for byte in word {
            crc ^= byte;
            for _ in 0..8 {
                if crc & 0x80 != 0 {
                    crc = (crc << 1) ^ 0x31;
                } else {
                    crc <<= 1;
                }
            }
        }
        crc
    }

    fn write_word(dst: &mut [u8], word: u16) {
        let bytes = word.to_be_bytes();
        dst[0] = bytes[0];
        dst[1] = bytes[1];
        dst[2] = crc8(bytes);
    }

    struct MockAirBus {
        last_scd4x_cmd: [u8; 2],
        stop_calls: usize,
        fail_first_stop: bool,
        start_periodic_calls: usize,
        scd4x_periodic_running: bool,
        power_loss_after_co2_read: Option<usize>,
        power_loss_polls_remaining: usize,
        power_loss_triggered: bool,
        data_ready_calls: usize,
        not_ready_on_poll: Option<usize>,
        read_measurement_calls: usize,
        corrupt_co2_crc_on_call: Option<usize>,
        voc_measure_calls: usize,
        fail_voc_on_call: Option<usize>,
        heater_on: bool,
        heater_off_calls: usize,
        first_voc_comp: Option<(u16, u16)>,
        last_voc_comp: Option<(u16, u16)>,
    }

    impl MockAirBus {
        fn new() -> Self {
            Self {
                last_scd4x_cmd: [0; 2],
                stop_calls: 0,
                fail_first_stop: false,
                start_periodic_calls: 0,
                scd4x_periodic_running: false,
                power_loss_after_co2_read: None,
                power_loss_polls_remaining: 0,
                power_loss_triggered: false,
                data_ready_calls: 0,
                not_ready_on_poll: None,
                read_measurement_calls: 0,
                corrupt_co2_crc_on_call: None,
                voc_measure_calls: 0,
                fail_voc_on_call: None,
                heater_on: false,
                heater_off_calls: 0,
                first_voc_comp: None,
                last_voc_comp: None,
            }
        }
    }

    impl ErrorType for MockAirBus {
        type Error = MockBusError;
    }

    impl I2c for MockAirBus {
        fn transaction(
            &mut self,
            address: u8,
            operations: &mut [Operation<'_>],
        ) -> Result<(), Self::Error> {
            if self.power_loss_triggered && self.power_loss_polls_remaining > 0 {
                self.power_loss_polls_remaining -= 1;
                return Err(MockBusError);
            }

            match address {
                SCD4X_ADDR => {
                    for op in operations {
                        match op {
                            Operation::Write(bytes) => {
                                self.last_scd4x_cmd.copy_from_slice(&bytes[..2]);
                                if self.last_scd4x_cmd == scd4x_cmd::STOP_PERIODIC_MEASUREMENTS {
                                    self.stop_calls += 1;
                                    self.scd4x_periodic_running = false;
                                    if self.fail_first_stop && self.stop_calls == 1 {
                                        return Err(MockBusError);
                                    }
                                } else if self.last_scd4x_cmd
                                    == scd4x_cmd::START_LOW_POWER_PERIODIC_MEASUREMENT
                                {
                                    self.start_periodic_calls += 1;
                                    self.scd4x_periodic_running = true;
                                }
                            }
                            Operation::Read(buf) => match self.last_scd4x_cmd {
                                scd4x_cmd::GET_SERIAL_NUMBER => {
                                    write_word(&mut buf[0..3], 0x0001);
                                    write_word(&mut buf[3..6], 0x0002);
                                    write_word(&mut buf[6..9], 0x0003);
                                }
                                scd4x_cmd::GET_SENSOR_VARIANT => {
                                    write_word(buf, 0x0440); // SCD40
                                }
                                scd4x_cmd::PERFORM_SELF_TEST => {
                                    write_word(buf, 0x0000);
                                }
                                scd4x_cmd::GET_DATA_READY_STATUS => {
                                    self.data_ready_calls += 1;
                                    let status = if !self.scd4x_periodic_running
                                        || self.not_ready_on_poll == Some(self.data_ready_calls)
                                    {
                                        0x8000
                                    } else {
                                        0x8001
                                    };
                                    write_word(buf, status);
                                }
                                scd4x_cmd::READ_MEASUREMENT => {
                                    self.read_measurement_calls += 1;
                                    let co2_ppm = match self.read_measurement_calls {
                                        1 => 500,
                                        2 => 620,
                                        _ => 745,
                                    };
                                    write_word(&mut buf[0..3], co2_ppm);
                                    write_word(&mut buf[3..6], 0x6700);
                                    write_word(&mut buf[6..9], 0x7900);
                                    if self.corrupt_co2_crc_on_call
                                        == Some(self.read_measurement_calls)
                                    {
                                        buf[2] ^= 0xFF;
                                    }
                                    if self.power_loss_after_co2_read
                                        == Some(self.read_measurement_calls)
                                    {
                                        self.power_loss_triggered = true;
                                        self.scd4x_periodic_running = false;
                                        self.heater_on = false;
                                    }
                                }
                                _ => {}
                            },
                        }
                    }
                }
                SGP40_ADDR => {
                    for op in operations {
                        match op {
                            Operation::Write(bytes) => {
                                let cmd = [bytes[0], bytes[1]];
                                if cmd == sgp40_cmd::EXECUTE_SELF_TEST {
                                    self.heater_on = true;
                                } else if cmd == sgp40_cmd::TURN_HEATER_OFF {
                                    self.heater_on = false;
                                    self.heater_off_calls += 1;
                                } else if cmd == sgp40_cmd::MEASURE_RAW_SIGNAL {
                                    self.voc_measure_calls += 1;
                                    if self.fail_voc_on_call == Some(self.voc_measure_calls) {
                                        return Err(MockBusError);
                                    }
                                    self.heater_on = true;
                                    let rh = u16::from_be_bytes([bytes[2], bytes[3]]);
                                    let temp = u16::from_be_bytes([bytes[5], bytes[6]]);
                                    self.first_voc_comp.get_or_insert((rh, temp));
                                    self.last_voc_comp = Some((rh, temp));
                                }
                            }
                            Operation::Read(buf) => {
                                if buf.len() == 9 {
                                    write_word(&mut buf[0..3], 0x0010);
                                    write_word(&mut buf[3..6], 0x0020);
                                    write_word(&mut buf[6..9], 0x0030);
                                } else if self.voc_measure_calls == 0 {
                                    write_word(buf, 0xD400); // Self-test passed
                                } else {
                                    write_word(buf, 30_000);
                                }
                            }
                        }
                    }
                }
                _ => unreachable!("unexpected I2C address {address:#x}"),
            }
            Ok(())
        }
    }

    struct CaptureSerial {
        lines: RefCell<[[u8; 64]; 4]>,
        lens: RefCell<[usize; 4]>,
        count: Cell<usize>,
    }

    impl CaptureSerial {
        fn new() -> Self {
            Self {
                lines: RefCell::new([[0; 64]; 4]),
                lens: RefCell::new([0; 4]),
                count: Cell::new(0),
            }
        }

        fn line_str(&self, idx: usize) -> [u8; 64] {
            self.lines.borrow()[idx]
        }

        fn line_len(&self, idx: usize) -> usize {
            self.lens.borrow()[idx]
        }
    }

    impl UsbSerial for CaptureSerial {
        type Error = Infallible;

        fn write(&self, buf: &[u8]) -> Result<usize, Self::Error> {
            let idx = self.count.get();
            if idx < 4 {
                let copy_len = buf.len().min(64);
                self.lines.borrow_mut()[idx][..copy_len].copy_from_slice(&buf[..copy_len]);
                self.lens.borrow_mut()[idx] = copy_len;
            }
            self.count.set(idx + 1);
            Ok(buf.len())
        }
    }

    #[test]
    fn task_recovers_from_transient_init_i2c_and_crc_errors() {
        let env = SimEnv::default();
        let data = StationData::new();
        let serial = CaptureSerial::new();
        let bus = RefCell::new(MockAirBus {
            fail_first_stop: true,
            corrupt_co2_crc_on_call: Some(2),
            // Fail the second MEASURE_RAW_SIGNAL of the first VOC cycle (after preheat turned the
            // hotplate on) to verify turn_heater_off() still runs on error.
            fail_voc_on_call: Some(2),
            ..MockAirBus::new()
        });

        let co2 = SCD4x::new(RefCellDevice::new(&bus));
        let voc = SGP40::new(RefCellDevice::new(&bus));

        LocalExecutor::new(&env).run([pin!(async {
            select_biased! {
                res = task(co2, voc, &serial, &data).fuse() => {
                    panic!("co2::task unexpectedly exited: {res:?}");
                }
                () = sleep(Duration::from_secs(90)).fuse() => {}
            }
        })]);

        assert_eq!(bus.borrow().stop_calls, 2);
        // Call 1 at +30 s (500 ppm), call 2 at +60 s (CRC error), call 3 at +62 s (2 s retry -> 745 ppm).
        assert_eq!(bus.borrow().read_measurement_calls, 3);
        // Failed VOC cycle at +0 s (2 measure calls) retries after 2 s (+2.2 s), followed by 7
        // regular 10 s cycles (+12.2..+72.2 s) = 2 + 8 * 2 = 18 measure_raw commands.
        assert_eq!(bus.borrow().voc_measure_calls, 18);
        assert_eq!(serial.count.get(), 2);
        assert_eq!(data.sensor_data().co2_ppm, 745);
        assert!(data.sensor_data().voc_index.is_some());
        assert!(!bus.borrow().heater_on);
    }

    #[test]
    fn duty_cycles_sgp40_at_10s_retries_scd4x_after_2s_and_formats_voc_serial() {
        let env = SimEnv::default();
        let data = StationData::new();
        let serial = CaptureSerial::new();
        let bus = RefCell::new(MockAirBus {
            // Simulate SCD4x not ready yet on the first 30 s wakeup so the 2 s retry fires.
            not_ready_on_poll: Some(1),
            ..MockAirBus::new()
        });

        let co2 = SCD4x::new(RefCellDevice::new(&bus));
        let voc = SGP40::new(RefCellDevice::new(&bus));

        // Init takes ~11.4 s; running to 80 s covers post-init +0..+68 s (7 VOC samples and
        // SCD4x samples at +32 s and +62 s).
        LocalExecutor::new(&env).run([pin!(async {
            select_biased! {
                res = task(co2, voc, &serial, &data).fuse() => {
                    panic!("co2::task unexpectedly exited: {res:?}");
                }
                () = sleep(Duration::from_secs(80)).fuse() => {}
            }
        })]);

        let bus_ref = bus.borrow();
        assert!(!bus_ref.heater_on);
        // 1 heater_off after self-test + 7 VOC cycles (at +0, +10, +20, +30, +40, +50, +60 s).
        assert_eq!(bus_ref.heater_off_calls, 8);
        assert_eq!(bus_ref.voc_measure_calls, 14);
        assert_eq!(
            bus_ref.first_voc_comp,
            Some((DEFAULT_RH_TICKS, DEFAULT_TEMP_TICKS))
        );
        assert_eq!(bus_ref.last_voc_comp, Some((0x7900, 0x6700)));

        // Poll 1 at +30 s returned not-ready; poll 2 at +32 s read 500 ppm; poll 3 at +62 s read 620 ppm.
        assert_eq!(bus_ref.data_ready_calls, 3);
        assert_eq!(bus_ref.read_measurement_calls, 2);
        assert_eq!(serial.count.get(), 2);

        let first_buf = serial.line_str(0);
        let first_line = core::str::from_utf8(&first_buf[..serial.line_len(0)]).unwrap();
        assert!(
            first_line.starts_with("500 ppm CO2, ") && first_line.ends_with(", VOC n/a\r\n"),
            "unexpected first serial line: {first_line:?}",
        );

        let second_buf = serial.line_str(1);
        let second_line = core::str::from_utf8(&second_buf[..serial.line_len(1)]).unwrap();
        let voc = data
            .sensor_data()
            .voc_index
            .expect("VOC index should exit 45 s blackout by +62 s");
        assert!(
            second_line.starts_with("620 ppm CO2, ")
                && second_line.ends_with("\r\n")
                && second_line.contains(", VOC ")
                && !second_line.contains("VOC n/a"),
            "unexpected second serial line (voc={voc}): {second_line:?}",
        );
    }

    #[test]
    fn task_restarts_scd4x_after_power_loss_and_recovers_sgp40() {
        let env = SimEnv::default();
        let data = StationData::new();
        let serial = CaptureSerial::new();
        let bus = RefCell::new(MockAirBus {
            // Simulate temporary power loss after the first CO2 reading: several transactions
            // fail and SCD4x boots back into Idle Mode (periodic measurements stopped).
            power_loss_after_co2_read: Some(1),
            power_loss_polls_remaining: 4,
            ..MockAirBus::new()
        });

        let co2 = SCD4x::new(RefCellDevice::new(&bus));
        let voc = SGP40::new(RefCellDevice::new(&bus));

        LocalExecutor::new(&env).run([pin!(async {
            select_biased! {
                res = task(co2, voc, &serial, &data).fuse() => {
                    panic!("co2::task unexpectedly exited: {res:?}");
                }
                () = sleep(Duration::from_secs(180)).fuse() => {}
            }
        })]);

        let bus_ref = bus.borrow();
        assert_eq!(bus_ref.stop_calls, 2);
        assert_eq!(bus_ref.start_periodic_calls, 2);
        assert!(bus_ref.scd4x_periodic_running);
        assert!(bus_ref.read_measurement_calls >= 2);
        assert!(data.sensor_data().co2_ppm >= 620);
        assert!(data.sensor_data().voc_index.is_some());
        assert!(!bus_ref.heater_on);
    }
}
