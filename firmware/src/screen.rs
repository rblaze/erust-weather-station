use embedded_hal::i2c::I2c;
use lcd::hd44780::*;
use lcd::screen::Screen;
use lcd::st7036::*;

use crate::error::{Error, I2cError};
use crate::time::{Duration, sleep};

enum TransactionMode {
    Command = 0b0000_0000,
    Data = 0b0100_0000,
}

const I2C_ADDR: u8 = 0x3C;
const WIDTH: usize = 20;
const HEIGHT: usize = 2;

struct LineBuffer {
    buf: [u8; WIDTH],
    pos: usize,
}

impl LineBuffer {
    const fn new() -> Self {
        Self {
            buf: [b' '; WIDTH],
            pos: 0,
        }
    }
}

impl core::fmt::Write for LineBuffer {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        // ST7036 DDRAM uses single-byte ROM character codes (e.g. 0xDF for '°', 0x17 for the
        // power glyph). Map codepoints below U+0100 directly and replace wider characters.
        for c in s.chars() {
            if self.pos >= WIDTH {
                break;
            }
            self.buf[self.pos] = if (c as u32) < 256 { c as u8 } else { b'?' };
            self.pos += 1;
        }
        Ok(())
    }
}

pub struct Lcd<I2cBus> {
    i2c: I2cBus,
}

impl<I2cBus: I2c> Lcd<I2cBus> {
    pub fn new(i2c: I2cBus) -> Self {
        Self { i2c }
    }

    pub async fn reset(&mut self) -> Result<(), Error<I2cBus::Error>> {
        self.send_commands(INIT_SEQUENCE[0])?;
        sleep(Duration::from_ticks(1)).await;
        self.send_commands(INIT_SEQUENCE[1])?;
        sleep(Duration::from_ticks(1)).await;
        self.send_commands(INIT_SEQUENCE[2])?;
        Ok(())
    }

    pub fn set_output_line(&mut self, line: usize) -> Result<(), Error<I2cBus::Error>> {
        if line >= HEIGHT {
            return Err(Error::InvalidLcdLine);
        }
        self.send_command(set_ddram_address(line as u8 * 0x40))?;
        Ok(())
    }

    /// Formats `args` into a `WIDTH`-column buffer padded with spaces, truncates any overflow
    /// past `WIDTH`, and writes the full row to `line` in a single I2C data transfer.
    ///
    /// Overwriting all `WIDTH` columns in place avoids calling `cls()`, which prevents display
    /// flicker on periodic refreshes. Returns `Error::InvalidLcdLine` if `line >= 2`.
    pub fn write_line(
        &mut self,
        line: usize,
        args: core::fmt::Arguments<'_>,
    ) -> Result<(), Error<I2cBus::Error>> {
        let mut row = LineBuffer::new();
        core::fmt::write(&mut row, args)?;
        self.set_output_line(line)?;
        self.send_data_bytes(&row.buf)?;
        Ok(())
    }

    /// Overwrites all `WIDTH` columns of `line` with spaces.
    ///
    /// Returns `Error::InvalidLcdLine` if `line >= 2`.
    pub fn clear_line(&mut self, line: usize) -> Result<(), Error<I2cBus::Error>> {
        self.set_output_line(line)?;
        self.send_data_bytes(&[b' '; WIDTH])?;
        Ok(())
    }
}

impl<I2cBus: I2c> Screen<WIDTH, HEIGHT, I2cError<I2cBus::Error>> for Lcd<I2cBus> {
    fn send_command(&mut self, command: u8) -> Result<(), I2cError<I2cBus::Error>> {
        self.i2c
            .write(I2C_ADDR, &[TransactionMode::Command as u8, command])?;
        Ok(())
    }

    fn send_data(&mut self, data: u8) -> Result<(), I2cError<I2cBus::Error>> {
        self.i2c
            .write(I2C_ADDR, &[TransactionMode::Data as u8, data])?;
        Ok(())
    }

    fn send_data_bytes(&mut self, data: &[u8]) -> Result<(), I2cError<I2cBus::Error>> {
        for chunk in data.chunks(WIDTH) {
            let mut buf = [0; WIDTH + 1];
            buf[0] = TransactionMode::Data as u8;
            buf[1..chunk.len() + 1].copy_from_slice(chunk);
            self.i2c.write(I2C_ADDR, &buf[..chunk.len() + 1])?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use core::convert::Infallible;
    use embedded_hal::i2c::{ErrorType, Operation};

    use super::*;

    struct MockI2c {
        writes: [[u8; WIDTH + 1]; 4],
        lens: [usize; 4],
        addrs: [u8; 4],
        count: usize,
    }

    impl MockI2c {
        fn new() -> Self {
            Self {
                writes: [[0; WIDTH + 1]; 4],
                lens: [0; 4],
                addrs: [0; 4],
                count: 0,
            }
        }

        fn transaction_bytes(&self, index: usize) -> &[u8] {
            &self.writes[index][..self.lens[index]]
        }
    }

    impl ErrorType for MockI2c {
        type Error = Infallible;
    }

    impl I2c for MockI2c {
        fn transaction(
            &mut self,
            address: u8,
            operations: &mut [Operation<'_>],
        ) -> Result<(), Self::Error> {
            for op in operations {
                if let Operation::Write(bytes) = op {
                    self.addrs[self.count] = address;
                    self.lens[self.count] = bytes.len();
                    self.writes[self.count][..bytes.len()].copy_from_slice(bytes);
                    self.count += 1;
                }
            }
            Ok(())
        }
    }

    #[test]
    fn write_line_pads_short_text_in_single_data_transfer() {
        let mut lcd = Lcd::new(MockI2c::new());
        lcd.write_line(0, format_args!("VOC {} up {}", 95, 12))
            .unwrap();

        assert_eq!(lcd.i2c.count, 2);
        assert_eq!(lcd.i2c.addrs[..2], [I2C_ADDR, I2C_ADDR]);
        assert_eq!(lcd.i2c.transaction_bytes(0), &[0x00, 0x80]);
        assert_eq!(lcd.i2c.transaction_bytes(1), b"\x40VOC 95 up 12        ");
    }

    #[test]
    fn write_line_truncates_at_width_and_maps_rom_glyphs() {
        let mut lcd = Lcd::new(MockI2c::new());
        lcd.write_line(
            1,
            format_args!("{} ppm {:.0}\u{df}C {:.0}% RH extra", 1234, 23.4, 56.7),
        )
        .unwrap();

        assert_eq!(lcd.i2c.count, 2);
        assert_eq!(lcd.i2c.transaction_bytes(0), &[0x00, 0xC0]);
        assert_eq!(lcd.i2c.transaction_bytes(1), b"\x401234 ppm 23\xdfC 57% RH");
    }

    #[test]
    fn write_line_replaces_chars_above_u00ff_and_validates_line() {
        let mut lcd = Lcd::new(MockI2c::new());
        assert_eq!(
            lcd.write_line(2, format_args!("invalid")),
            Err(Error::InvalidLcdLine)
        );
        assert_eq!(lcd.i2c.count, 0);

        lcd.write_line(0, format_args!("a\u{17}b\u{2603}c"))
            .unwrap();
        assert_eq!(lcd.i2c.transaction_bytes(1), b"\x40a\x17b?c               ");

        lcd.clear_line(1).unwrap();
        assert_eq!(lcd.i2c.transaction_bytes(2), &[0x00, 0xC0]);
        assert_eq!(lcd.i2c.transaction_bytes(3), b"\x40                    ");
    }
}
