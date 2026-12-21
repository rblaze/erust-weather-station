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
#[cfg(all(debug_assertions, not(feature = "debug-stop")))]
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
    #[cfg(all(debug_assertions, not(feature = "debug-stop")))]
    rtt_init_print!(rtt_target::ChannelMode::NoBlockSkip, 4096);

    debug_rprintln!("starting");

    let (env, board) = board::init().expect("error initializing board");

    // STM32G0 gates DMA1 and the AHB bus matrix in Stop modes even when DBG_STOP = 1,
    // causing background AHB-AP SRAM reads for RTT to return 0x0 (RM0444 Table 27 &
    // §40.9.1). Hold a deep-sleep lock while RTT is active so idle WFI uses Sleep mode.
    #[cfg(all(debug_assertions, not(feature = "debug-stop")))]
    let _rtt_deep_sleep_lock = env::lock_deep_sleep();

    firmware::run(&env, board)
}
