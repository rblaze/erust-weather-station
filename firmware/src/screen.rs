use embedded_hal::i2c::I2c;
use lcd::hd44780::{
    BlinkState, BusWidth, CursorState, DisplayHeight, DisplayState, FontHeight, ShiftMode,
    TextDirection, clear_screen, display_on_off, entry_mode_set, set_ddram_address,
};
use lcd::screen::Screen;
use lcd::st7036::{
    Bias, BiasFixedBit, BoosterState, DEFAULT_CONTRAST, DEFAULT_V0_AMPLIFIED_RATIO, FollowerState,
    IconState, bias_set, contrast_set, follower_control, function_set, power_icon_contrast_set,
};

use crate::error::{Error, I2cError};
use crate::time::{MicrosDuration, sleep_at_least};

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

const INIT_DELAY: MicrosDuration = MicrosDuration::from_millis(2);
const FOLLOWER_STABILIZE_DELAY: MicrosDuration = MicrosDuration::from_millis(200);

pub struct Lcd<I2cBus> {
    i2c: I2cBus,
}

impl<I2cBus: I2c> Lcd<I2cBus> {
    pub fn new(i2c: I2cBus) -> Self {
        Self { i2c }
    }

    pub async fn reset(&mut self) -> Result<(), Error<I2cBus::Error>> {
        self.send_command(function_set(
            BusWidth::EightBits,
            DisplayHeight::TwoLines,
            FontHeight::Normal,
            0,
        ))?;
        sleep_at_least(INIT_DELAY).await;

        self.send_command(function_set(
            BusWidth::EightBits,
            DisplayHeight::TwoLines,
            FontHeight::Normal,
            1,
        ))?;
        sleep_at_least(INIT_DELAY).await;

        self.send_commands(&[
            bias_set(Bias::Set1_5, BiasFixedBit::OtherDisplay),
            contrast_set(DEFAULT_CONTRAST),
            power_icon_contrast_set(IconState::On, BoosterState::On, DEFAULT_CONTRAST),
            follower_control(FollowerState::On, DEFAULT_V0_AMPLIFIED_RATIO),
        ])?;
        // ST7036 requires >= 200 ms after enabling the charge pump and V0 follower before
        // turning the display on.
        sleep_at_least(FOLLOWER_STABILIZE_DELAY).await;

        self.send_commands(&[
            display_on_off(DisplayState::On, CursorState::Off, BlinkState::Off),
            clear_screen(),
        ])?;
        // ST7036 Clear Display takes up to 1.08-1.52 ms; wait before sending Entry Mode Set.
        sleep_at_least(INIT_DELAY).await;

        self.send_command(entry_mode_set(
            TextDirection::LeftToRight,
            ShiftMode::CursorShift,
        ))?;
        sleep_at_least(INIT_DELAY).await;
        Ok(())
    }

    /// Powers down the ST7036 analog rails over I2C while LCD VDD remains energized.
    ///
    /// Selects instruction table 1, blanks segment drivers, and disables the internal V0
    /// follower and voltage booster so the shared I2C pull-ups cannot back-power the chip.
    pub async fn power_down(&mut self) -> Result<(), Error<I2cBus::Error>> {
        self.send_command(function_set(
            BusWidth::EightBits,
            DisplayHeight::TwoLines,
            FontHeight::Normal,
            1,
        ))?;
        sleep_at_least(INIT_DELAY).await;

        self.send_commands(&[
            display_on_off(DisplayState::Off, CursorState::Off, BlinkState::Off),
            follower_control(FollowerState::Off, 0),
            power_icon_contrast_set(IconState::Off, BoosterState::Off, DEFAULT_CONTRAST),
        ])?;
        sleep_at_least(INIT_DELAY).await;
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
    use core::pin::pin;

    use async_scheduler::executor::{Environment, LocalExecutor};
    use embedded_hal::i2c::{ErrorType, Operation};
    use lcd::st7036::INIT_SEQUENCE;

    use crate::time::min_delay;
    use crate::time::tests::SimEnv;

    use super::*;

    const MAX_MOCK_WRITES: usize = 12;

    struct MockI2c<'a> {
        writes: [[u8; WIDTH + 1]; MAX_MOCK_WRITES],
        lens: [usize; MAX_MOCK_WRITES],
        addrs: [u8; MAX_MOCK_WRITES],
        timestamps: [i64; MAX_MOCK_WRITES],
        count: usize,
        env: Option<&'a SimEnv>,
    }

    impl<'a> MockI2c<'a> {
        fn new() -> Self {
            Self {
                writes: [[0; WIDTH + 1]; MAX_MOCK_WRITES],
                lens: [0; MAX_MOCK_WRITES],
                addrs: [0; MAX_MOCK_WRITES],
                timestamps: [0; MAX_MOCK_WRITES],
                count: 0,
                env: None,
            }
        }

        fn with_env(env: &'a SimEnv) -> Self {
            Self {
                env: Some(env),
                ..Self::new()
            }
        }

        fn transaction_bytes(&self, index: usize) -> &[u8] {
            &self.writes[index][..self.lens[index]]
        }
    }

    impl ErrorType for MockI2c<'_> {
        type Error = Infallible;
    }

    impl I2c for MockI2c<'_> {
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
                    self.timestamps[self.count] = self.env.map_or(0, |e| e.ticks().ticks());
                    self.count += 1;
                }
            }
            Ok(())
        }
    }

    #[test]
    fn reset_emits_st7036_init_commands_with_guaranteed_delays() {
        let env = SimEnv::default();
        let mut lcd = Lcd::new(MockI2c::with_env(&env));
        let mut res = Ok(());
        LocalExecutor::new(&env).run([pin!(async {
            res = lcd.reset().await;
        })]);
        res.unwrap();

        let expected_cmds = [
            INIT_SEQUENCE[0][0],
            INIT_SEQUENCE[1][0],
            INIT_SEQUENCE[2][0],
            INIT_SEQUENCE[2][1],
            INIT_SEQUENCE[2][2],
            INIT_SEQUENCE[2][3],
            INIT_SEQUENCE[2][4],
            INIT_SEQUENCE[2][5],
            INIT_SEQUENCE[2][6],
        ];
        assert_eq!(lcd.i2c.count, expected_cmds.len());
        for (i, &cmd) in expected_cmds.iter().enumerate() {
            assert_eq!(lcd.i2c.addrs[i], I2C_ADDR);
            assert_eq!(lcd.i2c.transaction_bytes(i), &[0x00, cmd]);
        }

        let step = min_delay(INIT_DELAY).as_ticks() as i64;
        let stabilize = min_delay(FOLLOWER_STABILIZE_DELAY).as_ticks() as i64;
        assert_eq!(step, 2);
        assert_eq!(stabilize, 56);
        // Delays follow function_set(0), function_set(1), follower_control(On), clear_screen(),
        // and entry_mode_set().
        assert_eq!(
            lcd.i2c.timestamps[..9],
            [
                0,
                step,
                2 * step,
                2 * step,
                2 * step,
                2 * step,
                2 * step + stabilize,
                2 * step + stabilize,
                3 * step + stabilize,
            ],
        );
        assert_eq!(env.ticks().ticks(), 4 * step + stabilize);
    }

    #[test]
    fn power_down_disables_display_follower_and_booster() {
        let env = SimEnv::default();
        let mut lcd = Lcd::new(MockI2c::with_env(&env));
        let mut res = Ok(());
        LocalExecutor::new(&env).run([pin!(async {
            res = lcd.power_down().await;
        })]);
        res.unwrap();

        let expected_cmds = [
            function_set(
                BusWidth::EightBits,
                DisplayHeight::TwoLines,
                FontHeight::Normal,
                1,
            ),
            display_on_off(DisplayState::Off, CursorState::Off, BlinkState::Off),
            follower_control(FollowerState::Off, 0),
            power_icon_contrast_set(IconState::Off, BoosterState::Off, DEFAULT_CONTRAST),
        ];
        assert_eq!(lcd.i2c.count, expected_cmds.len());
        for (i, &cmd) in expected_cmds.iter().enumerate() {
            assert_eq!(lcd.i2c.addrs[i], I2C_ADDR);
            assert_eq!(lcd.i2c.transaction_bytes(i), &[0x00, cmd]);
        }

        let step = min_delay(INIT_DELAY).as_ticks() as i64;
        assert_eq!(lcd.i2c.timestamps[..4], [0, step, step, step]);
        assert_eq!(env.ticks().ticks(), 2 * step);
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
