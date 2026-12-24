//! Light sleep between packets for a repeater with `powersaving on`, as upstream's
//! `ESP32Board::sleep`: the radio keeps receiving, and its IRQ line, the PRG button or the next
//! timer wakes the chip. esp-hal moves its clock on by the time slept, so timers stay right.
//!
//! The caller decides when sleeping is safe (no Wi-Fi or BLE, nothing queued to send); this
//! module only adds the one condition the hardware can tell: a USB host on the port means the
//! console is in use, and a sleeping chip drops off the bus.

use embassy_time::Timer;
use esp_hal::gpio::{Event, Input, WakeupConfig};
use esp_hal::peripherals::{LPWR, USB_DEVICE};
use esp_hal::rtc_cntl::sleep::{LowPower, RtcSleepConfig};
use esp_hal::rtc_cntl::{WakeupSource, wakeup_cause};
use esp_hal::time::{Duration, Instant};

/// A host sends a USB start-of-frame every millisecond; this long without one means no host.
const USB_HOST_GONE: Duration = Duration::from_secs(3);
/// Right after a boot a host first has to enumerate the port.
const USB_HOST_WAIT_MS: u64 = 2000;

/// This boot is the timer's end of a [`Sleeper::power_off_for`], not the button's or a cold start.
/// Ask before the first light sleep.
pub fn woke_by_timer() -> bool {
    wakeup_cause().contains(WakeupSource::Timer)
}

pub struct Sleeper<'d> {
    lp: LowPower<'d>,
    last_sof: u16,
    sof_seen: Instant,
    started: Instant,
    asleep: Duration,
    wakes: u32,
}

impl<'d> Sleeper<'d> {
    pub fn new(lpwr: LPWR<'d>) -> Self {
        let now = Instant::now();
        Self { lp: LowPower::new(lpwr), last_sof: 0, sof_seen: now, started: now, asleep: Duration::ZERO, wakes: 0 }
    }

    /// Whether a USB host has polled the port lately (call it every loop pass).
    pub fn usb_host_active(&mut self) -> bool {
        let sof = USB_DEVICE::regs().fram_num().read().sof_frame_index().bits();
        if sof != self.last_sof {
            self.last_sof = sof;
            self.sof_seen = Instant::now();
        }
        self.sof_seen.elapsed() < USB_HOST_GONE
    }

    /// The same right after a boot, when nothing is known of the port yet: wait for a host to show.
    pub async fn usb_host_appears(&mut self) -> bool {
        let sof = || USB_DEVICE::regs().fram_num().read().sof_frame_index().bits();
        let first = sof();
        for _ in 0..USB_HOST_WAIT_MS / 50 {
            Timer::after_millis(50).await;
            if sof() != first {
                return true;
            }
        }
        false
    }

    /// Sleep for at most `max` (less if a wakeup source fires: arm the radio IRQ first). Feeds the
    /// watchdog around the sleep, so `max` must stay below its timeout.
    pub fn light_sleep(&mut self, max: Duration) {
        crate::reset::feed();
        let start = Instant::now();
        self.lp.set_wakeup_deadline(start + max);
        self.lp.sleep_light(RtcSleepConfig::default());
        self.lp.clear_wakeup_deadline();
        crate::reset::feed();
        self.asleep += start.elapsed();
        self.wakes += 1;
    }

    /// Off, as upstream's `ESP32Board::powerOff`: deep sleep with the watchdog stopped. A low
    /// level on `wake` (a low-power pad: the button, pulled up) turns the board on again, as a
    /// reset does; it must be up by now, or the sleep ends at once. Hold the pads that must keep
    /// their level first.
    pub fn power_off(&mut self, wake: &mut Input<'_>) -> ! {
        self.sleep_deep(wake, RtcSleepConfig::deep())
    }

    /// As [`Self::power_off`], but the timer turns the board on too, after `secs`
    /// ([`woke_by_timer`]). The clock in RTC RAM (`crate::clock_cell`) outlives this sleep.
    #[cfg(feature = "esp32s3")]
    pub fn power_off_for(&mut self, wake: &mut Input<'_>, secs: u32) -> ! {
        self.lp.set_wakeup_deadline(Instant::now() + Duration::from_secs(secs as u64));
        let mut config = RtcSleepConfig::deep();
        config.set_rtc_fastmem_pd_en(false);
        self.sleep_deep(wake, config)
    }

    fn sleep_deep(&mut self, wake: &mut Input<'_>, config: RtcSleepConfig) -> ! {
        let _ = wake.apply_wakeup_config(&WakeupConfig::default().with_low_power_path(true));
        wake.listen(Event::LowLevel);
        crate::reset::disarm();
        self.lp.sleep_deep(config)
    }

    /// The share of the uptime spent asleep, in percent.
    pub fn asleep_pct(&self) -> u8 {
        (self.asleep.as_secs() * 100 / self.started.elapsed().as_secs().max(1)).min(100) as u8
    }

    /// For `powersaving stats`.
    pub fn summary(&self) -> alloc::string::String {
        let up = self.started.elapsed().as_secs().max(1);
        let slept = self.asleep.as_secs();
        alloc::format!("asleep {}% of {} min ({} sleeps)", slept * 100 / up, up / 60, self.wakes)
    }
}
