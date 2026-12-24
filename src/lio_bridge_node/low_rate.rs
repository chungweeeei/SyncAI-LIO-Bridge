//! Which ticks go out on `odom_low_rate`.
//!
//! Pure: the caller passes the time in. Steady time, like the timer's, not the stamps' clock.

use std::time::{Duration, Instant};

/// The `odom_low_rate` period. The backend deserialises every message it is subscribed to in
/// Python, and its console shows the pose at 20 Hz: at the launch's 50 Hz, `odom` cost it ~9 % of
/// a core for samples it dropped.
pub const ODOM_LOW_RATE_PERIOD: Duration = Duration::from_millis(50);

/// When the next `odom_low_rate` message is due. The deadline steps by whole periods, not from the
/// moment of sending, so the 50 Hz ticks average out to the period (40 / 60 ms) instead of every
/// period stretching to the tick after it; after a gap longer than a period (no LIO) it restarts
/// from now rather than bursting to catch up.
pub struct LowRate {
    period: Duration,
    /// A tick this much early still counts as on time: half the timer's period, so at a timer rate
    /// at or below 20 Hz every tick goes out despite timer jitter.
    slack: Duration,
    due: Option<Instant>,
}

impl LowRate {
    #[must_use]
    pub fn new(period: Duration, timer_period: Duration) -> Self {
        Self {
            period,
            slack: timer_period / 2,
            due: None,
        }
    }

    /// Whether the tick at `now` goes out; one that does moves the deadline on.
    pub fn is_due(&mut self, now: Instant) -> bool {
        let next = match self.due {
            Some(due) if now + self.slack < due => return false,
            Some(due) if now.saturating_duration_since(due) < self.period => due,
            _ => now,
        };
        self.due = Some(next + self.period);
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Which of `ticks` (ms after the first) go out.
    fn sent(timer_period: Duration, ticks: &[u64]) -> Vec<u64> {
        let start = Instant::now();
        let mut low_rate = LowRate::new(ODOM_LOW_RATE_PERIOD, timer_period);
        ticks
            .iter()
            .copied()
            .filter(|&t| low_rate.is_due(start + Duration::from_millis(t)))
            .collect()
    }

    #[test]
    fn the_launchs_50_hz_goes_out_at_20_hz_on_average() {
        let ticks: Vec<u64> = (0..=10).map(|i| i * 20).collect();
        assert_eq!(
            sent(Duration::from_millis(20), &ticks),
            [0, 40, 100, 140, 200]
        );
    }

    #[test]
    fn at_20_hz_an_early_tick_still_goes_out() {
        assert_eq!(
            sent(Duration::from_millis(50), &[0, 49, 101, 148]),
            [0, 49, 101, 148]
        );
    }

    #[test]
    fn after_a_gap_it_restarts_rather_than_bursting() {
        assert_eq!(
            sent(Duration::from_millis(20), &[0, 500, 520, 540, 560]),
            [0, 500, 540]
        );
    }
}
