//! Low-battery cutoff (`batt.cutoff`, `batt.resume`, `batt.sleep`), ported from ommesh-fw: the node
//! goes off below one voltage, looks at the battery every so often and starts again above another.
//! Off until a cutoff is set. The firmware measures and sleeps; the rules and the CLI are here, the
//! same for the repeater and the companion.

use alloc::format;
use alloc::string::String;
use core::fmt::Write;

use crate::util::{Fixed, atof, atoi, f64_mul_10n_u64};

const CUTOFF_MIN_MV: u16 = 2700;
const CUTOFF_MAX_MV: u16 = 3400;
const RESUME_MIN_MV: u16 = 2800;
const RESUME_MAX_MV: u16 = 4100;
/// The resume voltage is at least this far above the cutoff.
const HYSTERESIS_MV: u16 = 100;
const SLEEP_MIN_MINS: u16 = 5;
const SLEEP_MAX_MINS: u16 = 120;
/// A reading below this is no battery at all (a node fed over USB), not an empty one.
const VALID_MV: u16 = 1000;
/// This many readings in a row below the cutoff turn the node off: one may be a transmission's sag.
const STRIKES: u8 = 3;

/// The stored settings, part of both roles' prefs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CutoffPrefs {
    /// The node goes off below this; 0 = never, the default.
    pub cutoff_mv: u16,
    /// Switched off by the cutoff, it starts again from this voltage; 0 = only by the button.
    pub resume_mv: u16,
    /// Minutes of sleep between two looks at the battery.
    pub sleep_mins: u16,
}

impl Default for CutoffPrefs {
    fn default() -> Self {
        Self { cutoff_mv: 0, resume_mv: 3600, sleep_mins: 30 }
    }
}

impl CutoffPrefs {
    pub fn sleep_secs(&self) -> u32 {
        self.sleep_mins as u32 * 60
    }

    /// Woken by the timer of a low-battery sleep: whether to go back to sleep.
    pub fn stay_asleep(&self, batt_mv: u16, usb_host: bool) -> bool {
        self.cutoff_mv != 0 && self.resume_mv != 0 && !usb_host && (VALID_MV..self.resume_mv).contains(&batt_mv)
    }

    /// The `key=value` lines of the stored prefs.
    pub(crate) fn serialize(&self, s: &mut String) {
        let _ = writeln!(s, "batt_cutoff={}", self.cutoff_mv);
        let _ = writeln!(s, "batt_resume={}", self.resume_mv);
        let _ = writeln!(s, "batt_sleep={}", self.sleep_mins);
    }

    /// One stored line; a key of someone else's or a value out of range changes nothing.
    pub(crate) fn load(&mut self, key: &str, value: &str) {
        let v = atoi(value).min(u16::MAX as u32) as u16;
        match key {
            "batt_cutoff" if v == 0 || (CUTOFF_MIN_MV..=CUTOFF_MAX_MV).contains(&v) => self.cutoff_mv = v,
            "batt_resume" if v == 0 || (RESUME_MIN_MV..=RESUME_MAX_MV).contains(&v) => self.resume_mv = v,
            "batt_sleep" if (SLEEP_MIN_MINS..=SLEEP_MAX_MINS).contains(&v) => self.sleep_mins = v,
            _ => {}
        }
    }

    /// `get`/`set` of `batt.cutoff`, `batt.resume` and `batt.sleep`: the reply, and whether the
    /// settings changed. `None` when `cmd` is none of them.
    pub(crate) fn command(&mut self, cmd: &str, supported: bool, batt_mv: u16) -> Option<(String, bool)> {
        let (set, rest) = match cmd.strip_prefix("set batt.") {
            Some(rest) => (true, rest),
            None => (false, cmd.strip_prefix("get batt.")?),
        };
        let (name, value) = rest.split_once(' ').unwrap_or((rest, ""));
        if !matches!(name, "cutoff" | "resume" | "sleep") {
            return None;
        }
        if !supported {
            return Some(("Error: unsupported".into(), false));
        }
        if !set {
            return Some((format!("> {}", self.show(name)), false));
        }
        Some(match self.set(name, value, batt_mv) {
            Ok(()) => (format!("OK - batt {name} {}", self.show(name)), true),
            Err(e) => (e, false),
        })
    }

    fn show(&self, name: &str) -> String {
        match name {
            "cutoff" => show_mv(self.cutoff_mv),
            "resume" => show_mv(self.resume_mv),
            _ => format!("{} min", self.sleep_mins),
        }
    }

    fn set(&mut self, name: &str, value: &str, batt_mv: u16) -> Result<(), String> {
        match name {
            "cutoff" => {
                let mv = parse_mv(value, CUTOFF_MIN_MV, CUTOFF_MAX_MV)
                    .ok_or("Error: range is 2.7-3.4V (2700-3400mV) or off")?;
                if mv != 0 && batt_mv >= VALID_MV && mv > batt_mv {
                    return Err(format!("Error: cannot exceed current battery ({})", show_mv(batt_mv)));
                }
                if mv != 0 && self.resume_mv != 0 && mv + HYSTERESIS_MV > self.resume_mv {
                    return Err(format!("Error: must be at least 0.10V below batt.resume ({})", show_mv(self.resume_mv)));
                }
                self.cutoff_mv = mv;
            }
            "resume" => {
                let mv = parse_mv(value, RESUME_MIN_MV, RESUME_MAX_MV)
                    .ok_or("Error: range is 2.8-4.1V (2800-4100mV) or off")?;
                if mv != 0 && self.cutoff_mv != 0 && mv < self.cutoff_mv + HYSTERESIS_MV {
                    return Err(format!("Error: must be at least 0.10V above batt.cutoff ({})", show_mv(self.cutoff_mv)));
                }
                self.resume_mv = mv;
            }
            _ => {
                let mins = value.trim();
                let mins = mins.strip_suffix("min").or_else(|| mins.strip_suffix('m')).unwrap_or(mins).trim_end();
                self.sleep_mins = mins
                    .parse()
                    .ok()
                    .filter(|m| (SLEEP_MIN_MINS..=SLEEP_MAX_MINS).contains(m))
                    .ok_or("Error: range is 5-120 minutes")?;
            }
        }
        Ok(())
    }
}

fn show_mv(mv: u16) -> String {
    if mv == 0 { "off".into() } else { format!("{}V", Fixed(mv as f64 / 1000.0, 2)) }
}

/// `off`, `3.1`, `3.1V`, `3100` or `3100mV`, in millivolts (0 = off); `None` if it is anything
/// else or out of range.
fn parse_mv(value: &str, min: u16, max: u16) -> Option<u16> {
    let v = value.trim().to_ascii_lowercase();
    if v == "off" || v == "0" {
        return Some(0);
    }
    let (number, volts) = if let Some(n) = v.strip_suffix("mv") {
        (n.trim_end(), false)
    } else if let Some(n) = v.strip_suffix('v') {
        (n.trim_end(), true)
    } else {
        // without a unit, a point or a single digit means volts
        (v.as_str(), v.contains('.') || v.len() == 1)
    };
    let mv = if volts {
        let (whole, fraction) = number.split_once('.').unwrap_or((number, "0"));
        let digits = |s: &str| (1..=4).contains(&s.len()) && s.bytes().all(|b| b.is_ascii_digit());
        if !digits(whole) || !digits(fraction) {
            return None;
        }
        u16::try_from(f64_mul_10n_u64(atof(number), 3)).ok()?
    } else {
        number.parse().ok()?
    };
    (min..=max).contains(&mv).then_some(mv)
}

/// What the cutoff asks of the firmware: off, until the button or for so long.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CutoffAction {
    /// `batt.resume off`: only the button turns the node on again.
    PowerOff,
    /// Sleep this many seconds, then look at the battery ([`CutoffPrefs::stay_asleep`]).
    SleepSecs(u32),
}

/// Counts the readings below the cutoff.
#[derive(Default)]
pub struct CutoffMonitor {
    strikes: u8,
}

impl CutoffMonitor {
    /// Hand every battery reading (one a minute) to this. A USB host on the port means the node is
    /// fed and in use.
    pub fn on_reading(&mut self, prefs: &CutoffPrefs, batt_mv: u16, usb_host: bool) -> Option<CutoffAction> {
        if usb_host || !(VALID_MV..prefs.cutoff_mv).contains(&batt_mv) {
            self.strikes = 0;
            return None;
        }
        self.strikes += 1;
        if self.strikes < STRIKES {
            return None;
        }
        self.strikes = 0;
        Some(match prefs.resume_mv {
            0 => CutoffAction::PowerOff,
            _ => CutoffAction::SleepSecs(prefs.sleep_secs()),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn set(p: &mut CutoffPrefs, cmd: &str) -> String {
        p.command(cmd, true, 3900).unwrap().0
    }

    #[test]
    fn everything_is_off_by_default() {
        let p = CutoffPrefs::default();
        let mut m = CutoffMonitor::default();
        for _ in 0..10 {
            assert_eq!(m.on_reading(&p, 2500, false), None);
        }
        assert!(!p.stay_asleep(2500, false));
    }

    #[test]
    fn three_low_readings_in_a_row_turn_the_node_off() {
        let p = CutoffPrefs { cutoff_mv: 3000, ..Default::default() };
        let mut m = CutoffMonitor::default();
        assert_eq!(m.on_reading(&p, 2999, false), None);
        assert_eq!(m.on_reading(&p, 2999, false), None);
        assert_eq!(m.on_reading(&p, 3000, false), None, "at the cutoff: the count starts over");
        assert_eq!(m.on_reading(&p, 2999, false), None);
        assert_eq!(m.on_reading(&p, 2999, false), None);
        assert_eq!(m.on_reading(&p, 2999, false), Some(CutoffAction::SleepSecs(1800)));

        let p = CutoffPrefs { resume_mv: 0, ..p };
        let actions: alloc::vec::Vec<_> = (0..3).map(|_| m.on_reading(&p, 2999, false)).collect();
        assert_eq!(actions, [None, None, Some(CutoffAction::PowerOff)]);
    }

    #[test]
    fn usb_host_or_no_battery_never_turns_the_node_off() {
        let p = CutoffPrefs { cutoff_mv: 3000, ..Default::default() };
        let mut m = CutoffMonitor::default();
        for _ in 0..10 {
            assert_eq!(m.on_reading(&p, 2900, true), None);
            assert_eq!(m.on_reading(&p, 999, false), None);
        }
    }

    #[test]
    fn sleeps_on_until_the_resume_voltage() {
        let p = CutoffPrefs { cutoff_mv: 3000, ..Default::default() };
        assert!(p.stay_asleep(3100, false), "above the cutoff is not enough");
        assert!(p.stay_asleep(3599, false));
        assert!(!p.stay_asleep(3600, false));
        assert!(!p.stay_asleep(3100, true));
        assert!(!p.stay_asleep(0, false));
        assert!(!CutoffPrefs { resume_mv: 0, ..p }.stay_asleep(3100, false));
    }

    #[test]
    fn commands() {
        let mut p = CutoffPrefs::default();
        assert_eq!(set(&mut p, "get batt.cutoff"), "> off");
        assert_eq!(set(&mut p, "get batt.resume"), "> 3.60V");
        assert_eq!(set(&mut p, "get batt.sleep"), "> 30 min");
        for v in ["3.1", "3.1V", "3.10 v", "3100", "3100mV"] {
            p.cutoff_mv = 0;
            assert_eq!(p.command(&format!("set batt.cutoff {v}"), true, 3900), Some(("OK - batt cutoff 3.10V".into(), true)), "{v}");
            assert_eq!(p.cutoff_mv, 3100);
        }
        assert_eq!(set(&mut p, "set batt.cutoff 3"), "OK - batt cutoff 3.00V");
        for v in ["", "2.69", "3.41", "3.0x", "-3", "3..1", "31", "99999", "."] {
            assert_eq!(
                p.command(&format!("set batt.cutoff {v}"), true, 3900),
                Some(("Error: range is 2.7-3.4V (2700-3400mV) or off".into(), false)),
                "{v}"
            );
        }
        assert_eq!(p.cutoff_mv, 3000);
        assert_eq!(set(&mut p, "set batt.resume 3.05"), "Error: must be at least 0.10V above batt.cutoff (3.00V)");
        assert_eq!(set(&mut p, "set batt.resume 3.1"), "OK - batt resume 3.10V");
        assert_eq!(set(&mut p, "set batt.cutoff 3.01"), "Error: must be at least 0.10V below batt.resume (3.10V)");
        assert_eq!(set(&mut p, "set batt.resume off"), "OK - batt resume off");
        assert_eq!(set(&mut p, "set batt.resume 4.2"), "Error: range is 2.8-4.1V (2800-4100mV) or off");
        assert_eq!(set(&mut p, "set batt.sleep 5"), "OK - batt sleep 5 min");
        assert_eq!(set(&mut p, "set batt.sleep 120 min"), "OK - batt sleep 120 min");
        assert_eq!(set(&mut p, "set batt.sleep 4"), "Error: range is 5-120 minutes");
        assert_eq!(set(&mut p, "set batt.cutoff off"), "OK - batt cutoff off");

        assert_eq!(
            p.command("set batt.cutoff 3.3", true, 3200),
            Some(("Error: cannot exceed current battery (3.20V)".into(), false))
        );
        assert_eq!(p.command("get batt.cutoff", false, 0), Some(("Error: unsupported".into(), false)));
        assert_eq!(p.command("get batt.other", true, 0), None);
        assert_eq!(p.command("get name", true, 0), None);
    }

    #[test]
    fn stored_lines_survive_a_reload() {
        let p = CutoffPrefs { cutoff_mv: 3100, resume_mv: 0, sleep_mins: 45 };
        let mut text = String::new();
        p.serialize(&mut text);
        let mut q = CutoffPrefs::default();
        for (k, v) in text.lines().filter_map(|l| l.split_once('=')) {
            q.load(k, v);
        }
        assert_eq!(q, p);
        for (k, v) in [("batt_cutoff", "3500"), ("batt_resume", "1"), ("batt_sleep", "0"), ("name", "3000")] {
            q.load(k, v);
        }
        assert_eq!(q, p, "out of range or not ours");
    }
}
