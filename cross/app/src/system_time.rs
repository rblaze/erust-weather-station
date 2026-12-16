#![allow(unsafe_code)]
use core::cell::Cell;

use critical_section::{CriticalSection, Mutex};
use once_cell::sync::OnceCell;
use rtt_target::debug_rprintln;

use stm32g0_hal::pac::{LPTIM2, interrupt};
use stm32g0_hal::rcc::Rcc;
use stm32g0_hal::rcc::lptim::LptimClock;
use stm32g0_hal::timer::{Enabled, LowPowerTimer, LptimCounter, LptimEvent, LptimPrescaler};

use firmware::time::{Instant, TimerTicks};

#[derive(Debug)]
pub struct Ticker {
    timer: &'static SystemTimer,
}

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
    /// Panics in debug builds if called more than once.
    pub fn new(timer: LowPowerTimer<LPTIM2>, rcc: &mut Rcc) -> Self {
        debug_assert!(TIMER.get().is_none());

        // LSI (~32 kHz) divided by 128 yields ~250 ticks/s (4 ms/tick) and a ~262 s full period.
        let counter = timer
            .upcounter(LptimClock::Lsi, Self::PRESCALER, Self::MAX_COUNTER, rcc)
            .disable();

        // RM0444 §26.7.3 requires modifying LPTIM_IER while LPTIM is disabled.
        // Enabling both events ensures the ISR never clears a disabled flag, which avoids the
        // LPTIM interrupt latchup in ES0548.
        counter.listen(LptimEvent::CmpMatch);
        counter.listen(LptimEvent::ArrMatch);

        let timer = counter.enable();
        timer.set_cmp(Self::IDLE_CMP);

        let systimer = TIMER.get_or_init(|| SystemTimer { timer });

        systimer.timer.start();

        Ticker { timer: systimer }
    }

    /// Returns the monotonic tick count in `LPTIM2` ticks.
    pub fn ticks_now(&self) -> TimerTicks {
        critical_section::with(|cs| advance_ticks(&self.timer.timer, cs).0)
    }

    /// Sleeps until `tick` is reached or another enabled interrupt wakes the core.
    ///
    /// Returns immediately if `tick` has already passed. Long sleeps advance in steps of at
    /// most `MAX_SLEEP_TICKS` so `TICKS` updates well before the 16-bit counter wraps.
    pub fn sleep_until(&self, cs: CriticalSection, tick: Option<Instant>) {
        let timer = &self.timer.timer;
        let (now, cnt) = advance_ticks(timer, cs);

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

        if timer.cmp() != desired_cmp {
            timer.set_cmp(desired_cmp);

            // set_cmp() waits ~3–6 LSI cycles (~100–200 µs) to synchronize with the LPTIM clock.
            // Re-check the counter once CMPOK confirms the comparator is active. Skip WFI if CNT
            // already passed the step deadline.
            if let Some(deadline) = step_deadline
                && advance_ticks(timer, cs).0 >= deadline
            {
                return;
            }
        }

        cortex_m::asm::wfi();
    }
}

fn reliable_counter(timer: &LptimCounter<LPTIM2, Enabled>) -> u16 {
    // RM0444 §26.7.8 requires two consecutive equal reads when LPTIM runs on an
    // asynchronous clock such as LSI.
    let mut prev = timer.counter();
    loop {
        let curr = timer.counter();
        if curr == prev {
            return curr;
        }
        prev = curr;
    }
}

fn advance_ticks(timer: &LptimCounter<LPTIM2, Enabled>, cs: CriticalSection) -> (TimerTicks, u16) {
    let cnt = reliable_counter(timer);
    let cell = TICKS.borrow(cs);
    let mut state = cell.get();
    state.advance(cnt);
    cell.set(state);
    (state.total_ticks, cnt)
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

static TICKS: Mutex<Cell<TickerState>> = Mutex::new(Cell::new(TickerState {
    total_ticks: 0,
    last_cnt: 0,
}));

#[derive(Debug)]
struct SystemTimer {
    timer: LptimCounter<LPTIM2, Enabled>,
}
// SAFETY: LPTIM_CNT and LPTIM_ISR are read-only status registers. LPTIM_CMP is only accessed
// during initialization or inside sleep_until() under a CriticalSection. LPTIM_ICR is a stateless
// write-1-to-clear register; set_cmp() clears CMPOK under a CriticalSection, and TIM7_LPTIM2()
// clears ARRM and CMPM.
unsafe impl Sync for SystemTimer {}

static TIMER: OnceCell<SystemTimer> = OnceCell::new();

#[interrupt]
fn TIM7_LPTIM2() {
    let timer = &TIMER
        .get()
        .expect("Interrupt from uninitialized timer")
        .timer;

    let arrm = timer.is_pending(LptimEvent::ArrMatch);
    let cmpm = timer.is_pending(LptimEvent::CmpMatch);

    if !arrm && !cmpm {
        debug_rprintln!("LPTIM interrupt without match event");
        return;
    }

    if arrm {
        timer.unpend(LptimEvent::ArrMatch);
    }
    if cmpm {
        timer.unpend(LptimEvent::CmpMatch);
    }

    critical_section::with(|cs| {
        advance_ticks(timer, cs);
    });

    // Clearing flags via LPTIM_ICR takes ~2–3 LSI cycles (~62–94 µs) to propagate to
    // LPTIM_ISR. Wait for the status bits to drop so the NVIC does not re-enter this ISR.
    while (arrm && timer.is_pending(LptimEvent::ArrMatch))
        || (cmpm && timer.is_pending(LptimEvent::CmpMatch))
    {}
}
