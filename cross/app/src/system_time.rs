use core::cell::RefCell;

use critical_section::{CriticalSection, Mutex};
use rtt_target::debug_rprintln;

use stm32g0_hal::pac::{LPTIM2, interrupt};
use stm32g0_hal::rcc::Rcc;
use stm32g0_hal::rcc::lptim::LptimClock;
use stm32g0_hal::timer::{Enabled, LowPowerTimer, LptimCounter, LptimEvent, LptimPrescaler};

use firmware::time::{Instant, TimerTicks};

#[derive(Debug)]
pub struct Ticker(());

const _: () = assert!(
    (stm32g0_hal::rcc::LSI_FREQ.to_Hz() as u64) / (1 << (Ticker::PRESCALER as u32))
        == firmware::time::TIMER_FREQ,
);

impl Ticker {
    const PRESCALER: LptimPrescaler = LptimPrescaler::Div128;
    const MAX_COUNTER: u16 = u16::MAX;
    // With ArrMatch enabled at 0xFFFF, parking CMP at 0x8000 forces an interrupt at least once
    // every 32,769 ticks (~131 s). That bound keeps 16-bit CNT deltas unambiguous across wraps.
    const IDLE_CMP: u16 = 0x8000;
    const MAX_SLEEP_TICKS: TimerTicks = 0x7FFF;

    /// Initializes and starts `LPTIM2` as a free-running ~250 Hz monotonic timebase.
    ///
    /// # Panics
    ///
    /// Panics if called more than once.
    pub fn new(timer: LowPowerTimer<LPTIM2>, rcc: &mut Rcc) -> Self {
        // LSI (~32 kHz) divided by 128 yields ~250 ticks/s (4 ms/tick) and a ~262 s full period.
        let mut counter = timer.upcounter(LptimClock::Lsi, Self::PRESCALER, Self::MAX_COUNTER, rcc);

        // RM0444 §26.7.3 requires modifying LPTIM_IER while LPTIM is disabled.
        // Enabling both events ensures the ISR never clears a disabled flag, which avoids the
        // LPTIM interrupt latchup in ES0548.
        counter.listen(LptimEvent::CmpMatch);
        counter.listen(LptimEvent::ArrMatch);

        let mut timer = counter.enable();
        timer.set_cmp(Self::IDLE_CMP);
        timer.start();

        critical_section::with(|cs| {
            let mut slot = TIMER.borrow_ref_mut(cs);
            assert!(slot.is_none(), "Ticker::new called more than once");
            *slot = Some(ActiveTimer {
                timer,
                ticks: TickerState {
                    total_ticks: 0,
                    last_cnt: 0,
                },
            });
        });

        Ticker(())
    }

    /// Returns the monotonic tick count in `LPTIM2` ticks.
    pub fn ticks_now(&self) -> TimerTicks {
        critical_section::with(|cs| {
            TIMER
                .borrow_ref_mut(cs)
                .as_mut()
                .expect("Ticker not initialized")
                .advance_ticks()
                .0
        })
    }

    /// Sleeps until `tick` is reached or another enabled interrupt wakes the core.
    ///
    /// Returns immediately if `tick` has already passed. Long sleeps advance in steps of at
    /// most `MAX_SLEEP_TICKS` so `ticks` updates well before the 16-bit counter wraps.
    pub fn sleep_until(&self, cs: CriticalSection, tick: Option<Instant>) {
        {
            let mut slot = TIMER.borrow_ref_mut(cs);
            let active = slot.as_mut().expect("Ticker not initialized");
            let (now, cnt) = active.advance_ticks();

            let (desired_cmp, step_deadline) = if let Some(deadline) = tick {
                let target_tick = deadline.as_ticks();
                if target_tick <= now {
                    debug_rprintln!("Wakeup time already passed");
                    return;
                }

                let sleep_ticks = (target_tick - now).min(Self::MAX_SLEEP_TICKS) as u16;
                let target_cnt = cnt.wrapping_add(sleep_ticks);
                // RM0444 §26.7.7 requires CMP < ARR (0xFFFF). ArrMatch already fires at 0xFFFF,
                // so park CMP at IDLE_CMP when target_cnt lands on 0xFFFF.
                let cmp = if target_cnt == Self::MAX_COUNTER {
                    Self::IDLE_CMP
                } else {
                    target_cnt
                };
                (cmp, Some(now + TimerTicks::from(sleep_ticks)))
            } else {
                (Self::IDLE_CMP, None)
            };

            if active.timer.cmp() != desired_cmp {
                active.timer.set_cmp(desired_cmp);

                // set_cmp() waits ~3–6 LSI cycles (~100–200 µs) to synchronize with the LPTIM
                // clock. Re-check the counter once CMPOK confirms the comparator is active.
                // Skip WFI if CNT already passed the step deadline.
                if let Some(deadline) = step_deadline
                    && active.advance_ticks().0 >= deadline
                {
                    return;
                }
            }
        }

        cortex_m::asm::wfi();
    }
}

#[derive(Clone, Copy, Debug)]
struct TickerState {
    total_ticks: TimerTicks,
    last_cnt: u16,
}

impl TickerState {
    fn advance(&mut self, cnt: u16) {
        let elapsed = cnt.wrapping_sub(self.last_cnt);
        self.total_ticks += TimerTicks::from(elapsed);
        self.last_cnt = cnt;
    }
}

#[derive(Debug)]
struct ActiveTimer {
    timer: LptimCounter<LPTIM2, Enabled>,
    ticks: TickerState,
}

impl ActiveTimer {
    fn advance_ticks(&mut self) -> (TimerTicks, u16) {
        let cnt = self.timer.counter();
        self.ticks.advance(cnt);
        (self.ticks.total_ticks, cnt)
    }
}

static TIMER: Mutex<RefCell<Option<ActiveTimer>>> = Mutex::new(RefCell::new(None));

#[interrupt]
fn TIM7_LPTIM2() {
    critical_section::with(|cs| {
        let mut slot = TIMER.borrow_ref_mut(cs);
        let active = slot.as_mut().expect("Interrupt from uninitialized timer");

        let arrm = active.timer.is_pending(LptimEvent::ArrMatch);
        let cmpm = active.timer.is_pending(LptimEvent::CmpMatch);

        if !arrm && !cmpm {
            debug_rprintln!("LPTIM interrupt without match event");
            return;
        }

        if arrm {
            active.timer.unpend(LptimEvent::ArrMatch);
        }
        if cmpm {
            active.timer.unpend(LptimEvent::CmpMatch);
        }

        active.advance_ticks();

        // Clearing flags via LPTIM_ICR takes ~2–3 LSI cycles (~62–94 µs) to propagate to
        // LPTIM_ISR. Wait for the status bits to drop so the NVIC does not re-enter this ISR.
        while (arrm && active.timer.is_pending(LptimEvent::ArrMatch))
            || (cmpm && active.timer.is_pending(LptimEvent::CmpMatch))
        {}
    });
}
