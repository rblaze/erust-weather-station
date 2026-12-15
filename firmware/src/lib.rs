#![no_std]
#![deny(unsafe_code)]

pub mod buttons;
pub mod charger;
pub mod co2;
pub mod error;
pub mod screen;
pub mod station_data;
pub mod time;
pub mod types;
pub mod ui;

use core::cell::RefCell;
use core::future::Future;
use core::pin::pin;

use async_scheduler::executor::{Environment, LocalExecutor};
use bq24259::BQ24259;
use embedded_hal_bus::i2c::RefCellDevice;
use sensirion::scd4x::SCD4x;
use sensirion::sgp40::SGP40;

use crate::charger::Charger;
use crate::screen::Lcd;
use crate::station_data::StationData;
use crate::types::Board;
use crate::ui::{DisplayData, Power, View};

async fn panic_if_exited<F: Future<Output: core::fmt::Debug>>(f: F) {
    panic!("future exited with {:?}", f.await)
}

/// Initializes drivers from `board` and runs all firmware tasks forever.
pub fn run<E: Environment, B: Board>(env: &E, board: B) -> ! {
    let parts = board.split();
    let i2c = RefCell::new(parts.i2c);

    let station_data = StationData::new();
    let screen_state = DisplayData::new();

    screen_state.set_display_power(Power::On);

    let lcd = Lcd::new(RefCellDevice::new(&i2c));
    let mut lcd_view = View::new(
        lcd,
        parts.backlight,
        parts.display_power,
        &screen_state,
        &station_data,
    );

    let charger_device = BQ24259::new(RefCellDevice::new(&i2c));
    let mut charger = Charger::new(
        charger_device,
        parts.charger_event,
        parts.vbat,
        parts.usb_power,
        parts.watchdog,
        &station_data,
    );

    let voc_sensor = SGP40::new(RefCellDevice::new(&i2c));
    let co2_sensor = SCD4x::new(RefCellDevice::new(&i2c));
    let usb_serial = parts.usb_serial;

    LocalExecutor::new(env).run([
        pin!(panic_if_exited(lcd_view.task())),
        pin!(panic_if_exited(charger.task())),
        pin!(panic_if_exited(co2::task(
            co2_sensor,
            voc_sensor,
            &usb_serial,
            &station_data,
        ))),
        pin!(panic_if_exited(buttons::task(
            parts.joystick,
            &screen_state,
        ))),
    ]);

    unreachable!();
}
