#![no_std]
#![no_main]
#![deny(unsafe_code)]

mod board;
mod env;
mod system_time;
mod usb;

use core::panic::PanicInfo;

use cortex_m_rt::entry;
use rtt_target::debug_rprintln;
#[cfg(debug_assertions)]
use rtt_target::rtt_init_print;

#[panic_handler]
fn panic(info: &PanicInfo) -> ! {
    debug_rprintln!("{}", info);

    #[cfg(debug_assertions)]
    {
        cortex_m::asm::bkpt();
        cortex_m::asm::udf();
    }

    #[cfg(not(debug_assertions))]
    cortex_m::peripheral::SCB::sys_reset();
}

#[entry]
fn main() -> ! {
    #[cfg(debug_assertions)]
    rtt_init_print!(rtt_target::ChannelMode::NoBlockSkip, 4096);

    debug_rprintln!("starting");

    let (env, board) = board::init().expect("error initializing board");

    firmware::run(&env, board)
}
