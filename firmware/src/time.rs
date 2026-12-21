use fugit::{MonotonicInstant, TimerDuration};
use futures::{Future, FutureExt, select_biased};

pub const TIMER_FREQ: u64 = 250;

/// Maximum positive frequency tolerance (in percent) assumed for the hardware clock.
///
/// STM32G0 LSI can run up to 34 kHz versus 32 kHz nominal (+6.25% in DS13560 Table 46).
/// Using 10% provides margin above the characterization limit.
pub const TIMER_MAX_FAST_PCT: u64 = 10;

pub type TimerTicks = u64;
pub type Instant = MonotonicInstant<TimerTicks, 1, TIMER_FREQ>;
pub type Duration = TimerDuration<TimerTicks, TIMER_FREQ>;
pub type MicrosDuration = fugit::MicrosDuration<TimerTicks>;

/// Converts a minimum wall-clock delay into timer ticks that will not elapse early.
///
/// Scales `duration` for a clock running `+TIMER_MAX_FAST_PCT`% fast, rounds up to whole
/// ticks, and adds one tick because the current tick may almost be over when waiting starts.
/// Zero maps to `Duration::ZERO`, and extreme values saturate at `Duration::MAX`.
pub const fn min_delay(duration: MicrosDuration) -> Duration {
    const MICROS_PER_SEC: u64 = 1_000_000;
    const DENOM: u64 = 100 * MICROS_PER_SEC;
    const SCALED_FREQ: u64 = TIMER_FREQ * (100 + TIMER_MAX_FAST_PCT);
    const {
        assert!(99 * MICROS_PER_SEC <= u64::MAX - (MICROS_PER_SEC - 1) * SCALED_FREQ);
    }

    let micros = duration.as_ticks();
    if micros == 0 {
        return Duration::ZERO;
    }

    let secs = micros / MICROS_PER_SEC;
    let subsec_micros = micros % MICROS_PER_SEC;
    let Some(scaled_secs) = secs.checked_mul(SCALED_FREQ) else {
        return Duration::MAX;
    };
    let whole_ticks = scaled_secs / 100;
    let rem_ticks_num = (scaled_secs % 100) * MICROS_PER_SEC + subsec_micros * SCALED_FREQ;
    let rem_ticks = rem_ticks_num.div_ceil(DENOM);

    let Some(full_ticks) = whole_ticks.checked_add(rem_ticks) else {
        return Duration::MAX;
    };
    Duration::from_ticks(full_ticks.saturating_add(1))
}

/// Sleeps for at least `duration` of real wall-clock time.
///
/// Accounts for tick quantization, free-running tick phase, and `+TIMER_MAX_FAST_PCT`%
/// positive clock tolerance. Use [`sleep`] instead for nominal periodic intervals.
pub async fn sleep_at_least(duration: MicrosDuration) {
    sleep(min_delay(duration)).await;
}

/// Runs provided future with timeout.
/// Returns `Some(x)` if future completes, None if timeout occurs.
pub async fn timeout<T, E, F>(duration: Duration, f: F) -> Result<Option<T>, E>
where
    F: Future<Output = Result<T, E>>,
{
    select_biased! {
        ret = f.fuse() => ret.map(|v| Some(v)),
        _ = sleep(duration).fuse() => Ok(None),
    }
}

/// Sleeps for the specified duration.
/// Clamps at Duration::MAX for u64->i64 conversion.
pub async fn sleep(duration: Duration) {
    async_scheduler::sleep(duration.as_ticks().try_into().map_or(
        async_scheduler::time::Duration::MAX,
        async_scheduler::time::Duration::new,
    ))
    .await;
}

/// Returns current time.
pub async fn now() -> Instant {
    Instant::from_ticks(async_scheduler::now().await.ticks().clamp(0, i64::MAX) as u64)
}

#[cfg(test)]
pub(crate) mod tests {
    use core::pin::pin;
    use core::sync::atomic::{AtomicBool, AtomicI64, AtomicUsize, Ordering};

    use async_scheduler::executor::{Environment, LocalExecutor};

    use crate::types::DeepSleepControl;

    use super::*;

    #[derive(Debug, Default)]
    pub(crate) struct SimEnv {
        ticks: AtomicI64,
        deep_sleep_locks: AtomicUsize,
    }

    #[derive(Debug)]
    pub(crate) struct SimDeepSleepLock<'a>(&'a SimEnv);

    impl Drop for SimDeepSleepLock<'_> {
        fn drop(&mut self) {
            let prev = self.0.deep_sleep_locks.fetch_sub(1, Ordering::Relaxed);
            assert!(prev > 0, "simulated deep sleep lock underflow");
        }
    }

    impl SimEnv {
        pub(crate) fn deep_sleep_lock_count(&self) -> usize {
            self.deep_sleep_locks.load(Ordering::Relaxed)
        }
    }

    impl DeepSleepControl for SimEnv {
        type DeepSleepLock<'a> = SimDeepSleepLock<'a>;

        fn lock_deep_sleep(&self) -> Self::DeepSleepLock<'_> {
            let prev = self.deep_sleep_locks.fetch_add(1, Ordering::Relaxed);
            assert!(prev < usize::MAX, "simulated deep sleep lock overflow");
            SimDeepSleepLock(self)
        }
    }

    impl Environment for SimEnv {
        fn wait_for_event_with_deadline(
            &self,
            event: &AtomicBool,
            tick: Option<async_scheduler::time::Instant>,
        ) {
            if !event.load(Ordering::Acquire)
                && let Some(deadline) = tick
            {
                self.ticks.fetch_max(deadline.ticks(), Ordering::Relaxed);
            }
        }

        fn ticks(&self) -> async_scheduler::time::Instant {
            async_scheduler::time::Instant::new(self.ticks.load(Ordering::Relaxed))
        }
    }

    fn min_real_micros_at_max_fast_clock(ticks: u64) -> u128 {
        // Advancing `ticks` on a free-running counter guarantees at least `ticks - 1` full
        // tick periods even when waiting begins immediately before a tick edge.
        let guaranteed_periods = ticks.saturating_sub(1) as u128;
        let max_freq_centi_hz = (TIMER_FREQ as u128) * (100 + TIMER_MAX_FAST_PCT as u128);
        (guaranteed_periods * 100 * 1_000_000) / max_freq_centi_hz
    }

    #[test]
    fn min_delay_covers_quantization_phase_and_fast_clock() {
        assert_eq!(min_delay(MicrosDuration::ZERO), Duration::ZERO);

        let cases = [
            (MicrosDuration::from_micros(1), 2),
            (MicrosDuration::from_millis(2), 2),
            (MicrosDuration::from_millis(4), 3),
            (MicrosDuration::from_millis(30), 10),
            (MicrosDuration::from_millis(200), 56),
            (MicrosDuration::from_millis(320), 89),
            (MicrosDuration::from_millis(500), 139),
            (MicrosDuration::from_secs(1), 276),
            (MicrosDuration::from_secs(10), 2751),
        ];

        for (requested, expected_ticks) in cases {
            let ticks = min_delay(requested).as_ticks();
            assert_eq!(ticks, expected_ticks, "unexpected ticks for {requested:?}");
            assert!(
                min_real_micros_at_max_fast_clock(ticks) >= requested.as_micros() as u128,
                "real minimum elapsed time for {requested:?} ({ticks} ticks) fell short",
            );
            assert!(
                min_real_micros_at_max_fast_clock(ticks - 1) < requested.as_micros() as u128,
                "tick count {ticks} for {requested:?} was more than 1 tick larger than needed",
            );
        }

        assert!(min_delay(MicrosDuration::MAX).as_ticks() > 0);
    }

    #[test]
    fn sleep_at_least_advances_simulated_clock_by_min_delay() {
        let env = SimEnv::default();
        LocalExecutor::new(&env).run([pin!(async {
            sleep_at_least(MicrosDuration::from_millis(30)).await;
        })]);
        assert_eq!(env.ticks().ticks(), 10);
    }
}
