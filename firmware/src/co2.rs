use core::fmt::Write;
use embedded_hal::i2c::I2c;
use rtt_target::debug_rprintln;
use sensirion::scd4x::SCD4x;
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

const SAMPLING_INTERVAL: Duration = Duration::from_secs(30);
const INIT_RETRY_INTERVAL: Duration = Duration::from_secs(5);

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
        core::time::Duration::from_secs(SAMPLING_INTERVAL.as_secs()),
        VocTuning::default(),
    )?;

    while let Err(err) = init_sensors(&mut co2_sensor, &mut voc_sensor).await {
        debug_rprintln!("air sensor init error: {:?}", err);
        sleep(INIT_RETRY_INTERVAL).await;
    }

    loop {
        sleep(SAMPLING_INTERVAL).await;
        if let Err(err) = poll_sensors_once(
            &mut co2_sensor,
            &mut voc_sensor,
            &mut voc_alg,
            serial,
            system_data,
        )
        .await
        {
            debug_rprintln!("air sensor poll error: {:?}", err);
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
    let voc_self_test_result = voc_sensor.read_self_test_result()?;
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

async fn poll_sensors_once<I2cBus, UsbSerialPort>(
    co2_sensor: &mut SCD4x<I2cBus>,
    voc_sensor: &mut SGP40<I2cBus>,
    voc_alg: &mut FixedVocAlgorithm,
    serial: &UsbSerialPort,
    system_data: &StationData,
) -> Result<(), Error<I2cBus::Error>>
where
    I2cBus: I2c,
    UsbSerialPort: UsbSerial<Error: Into<Error<I2cBus::Error>>>,
{
    if co2_sensor.get_data_ready_status()? {
        let co2_measurement = co2_sensor.read_measurement()?;
        debug_rprintln!("{:?}", co2_measurement);

        voc_sensor.start_measure_raw_signal_with_ticks(
            co2_measurement.humidity_raw,
            co2_measurement.temp_raw,
        )?;
        // SGP40 `measure_raw` max execution time is 30 ms.
        sleep_at_least(MicrosDuration::from_millis(30)).await;
        let voc_measurement = voc_sensor.read_measure_raw_signal_result()?;
        let voc_index = voc_alg.process(voc_measurement);
        debug_rprintln!("VOC index: {:?}, raw {}", voc_index, voc_measurement);

        system_data.set_sgp4x_data(&co2_measurement, voc_index);

        system_data.maybe_record_history(now().await);

        // Send data to USB serial port
        let mut buf = PrintBuf::<128>::new();
        write!(buf, "{}\r\n", co2_measurement)?;
        serial.write(buf.as_slice()).map_err(Into::into)?;
    }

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
        read_measurement_calls: usize,
        voc_measure_calls: usize,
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
            match address {
                SCD4X_ADDR => {
                    for op in operations {
                        match op {
                            Operation::Write(bytes) => {
                                self.last_scd4x_cmd.copy_from_slice(&bytes[..2]);
                                if self.last_scd4x_cmd == scd4x_cmd::STOP_PERIODIC_MEASUREMENTS {
                                    self.stop_calls += 1;
                                    // Fail the very first init attempt to test init retry.
                                    if self.stop_calls == 1 {
                                        return Err(MockBusError);
                                    }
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
                                    write_word(buf, 0x8001);
                                }
                                scd4x_cmd::READ_MEASUREMENT => {
                                    self.read_measurement_calls += 1;
                                    let co2_ppm = match self.read_measurement_calls {
                                        1 => 610,
                                        2 => 999, // Corrupted by bad CRC below
                                        3 => 888, // Aborted by SGP40 bus error below
                                        _ => 745,
                                    };
                                    write_word(&mut buf[0..3], co2_ppm);
                                    write_word(&mut buf[3..6], 26_214); // ~25 C
                                    write_word(&mut buf[6..9], 32_768); // ~50% RH
                                    if self.read_measurement_calls == 2 {
                                        buf[2] ^= 0xFF; // Trigger Sensirion InvalidCrc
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
                                if bytes[..2] == sgp40_cmd::MEASURE_RAW_SIGNAL {
                                    self.voc_measure_calls += 1;
                                    if self.voc_measure_calls == 2 {
                                        return Err(MockBusError);
                                    }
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

    struct CountSerial(Cell<usize>);

    impl UsbSerial for CountSerial {
        type Error = Infallible;

        fn write(&self, buf: &[u8]) -> Result<usize, Self::Error> {
            self.0.set(self.0.get() + 1);
            Ok(buf.len())
        }
    }

    #[test]
    fn task_recovers_from_transient_init_i2c_and_crc_errors() {
        let env = SimEnv::default();
        let data = StationData::new();
        let serial = CountSerial(Cell::new(0));
        let bus = RefCell::new(MockAirBus {
            last_scd4x_cmd: [0; 2],
            stop_calls: 0,
            read_measurement_calls: 0,
            voc_measure_calls: 0,
        });

        let co2 = SCD4x::new(RefCellDevice::new(&bus));
        let voc = SGP40::new(RefCellDevice::new(&bus));

        LocalExecutor::new(&env).run([pin!(async {
            select_biased! {
                res = task(co2, voc, &serial, &data).fuse() => {
                    panic!("co2::task unexpectedly exited: {res:?}");
                }
                () = sleep(Duration::from_secs(145)).fuse() => {}
            }
        })]);

        assert_eq!(bus.borrow().stop_calls, 2);
        assert_eq!(bus.borrow().read_measurement_calls, 4);
        // Only samples 1 (610 ppm) and 4 (745 ppm) completed without CRC or bus errors.
        assert_eq!(serial.0.get(), 2);
        assert_eq!(data.sensor_data().co2_ppm, 745);
    }
}
