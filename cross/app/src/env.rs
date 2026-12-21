use core::cell::{Cell, RefCell};
use core::sync::atomic::AtomicBool;
use core::sync::atomic::Ordering;

use async_scheduler::executor::Environment;
use cortex_m::peripheral::{SCB, scb::VectActive};
use critical_section::{CriticalSection, Mutex};
use rtt_target::debug_rprintln;

use firmware::time::Instant;
use firmware::types::DeepSleepControl;

use crate::system_time::Ticker;

static DEEP_SLEEP_LOCKS: Mutex<Cell<usize>> = Mutex::new(Cell::new(0));

/// RAII guard that inhibits `Stop` mode while alive.
#[derive(Debug)]
pub struct DeepSleepLock(());

impl Drop for DeepSleepLock {
    fn drop(&mut self) {
        critical_section::with(|cs| {
            let locks = DEEP_SLEEP_LOCKS.borrow(cs);
            locks.set(
                locks
                    .get()
                    .checked_sub(1)
                    .expect("deep sleep lock count underflow"),
            );
        });
    }
}

pub(crate) fn lock_deep_sleep() -> DeepSleepLock {
    critical_section::with(|cs| {
        let locks = DEEP_SLEEP_LOCKS.borrow(cs);
        locks.set(
            locks
                .get()
                .checked_add(1)
                .expect("deep sleep lock count overflow"),
        );
    });
    DeepSleepLock(())
}

fn in_thread_mode() -> bool {
    match SCB::vect_active() {
        VectActive::ThreadMode => true,
        VectActive::Exception(_) => false,
        VectActive::Interrupt { .. } => false,
    }
}

pub struct Env {
    ticker: Ticker,
    scb: Mutex<RefCell<SCB>>,
}

impl core::fmt::Debug for Env {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Env")
            .field("ticker", &self.ticker)
            .finish_non_exhaustive()
    }
}

impl Env {
    pub const fn new(ticker: Ticker, scb: SCB) -> Self {
        Self {
            ticker,
            scb: Mutex::new(RefCell::new(scb)),
        }
    }

    fn sleep(&self, cs: CriticalSection<'_>) {
        let mut scb = self.scb.borrow_ref_mut(cs);
        if DEEP_SLEEP_LOCKS.borrow(cs).get() == 0 {
            crate::board::prepare_for_deep_sleep(cs);

            scb.set_sleepdeep();
            cortex_m::asm::dsb();
            cortex_m::asm::wfi();
            scb.clear_sleepdeep();

            crate::board::restore_from_deep_sleep(cs);
        } else {
            scb.clear_sleepdeep();
            cortex_m::asm::dsb();
            cortex_m::asm::wfi();
        }
    }
}

impl DeepSleepControl for Env {
    type DeepSleepLock<'a> = DeepSleepLock;

    fn lock_deep_sleep(&self) -> Self::DeepSleepLock<'_> {
        lock_deep_sleep()
    }
}

impl Environment for Env {
    fn wait_for_event_with_deadline(
        &self,
        event: &AtomicBool,
        tick: Option<async_scheduler::time::Instant>,
    ) {
        debug_rprintln!("waiting for event, deadline {:?}", tick);
        debug_assert!(
            in_thread_mode(),
            "calling wait_for_event_with_timeout() in interrupt handler"
        );

        critical_section::with(|cs| {
            // Critical section prevents interrupt handlers from updating `event` here.
            // Any pending interrupt wakes the CPU and exits the critical section.
            if !event.load(Ordering::Acquire)
                && self.ticker.prepare_sleep(
                    cs,
                    tick.map(|t| Instant::from_ticks(t.ticks().clamp(0, i64::MAX) as u64)),
                )
            {
                self.sleep(cs);
            }
        });
    }

    fn ticks(&self) -> async_scheduler::time::Instant {
        // It is highly unlikely tick count will reach 2^63.
        async_scheduler::time::Instant::new(self.ticker.ticks_now() as i64)
    }
}
