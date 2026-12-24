//! When the GPS receiver runs and what of it is believed (upstream 1.19: `CommonGpsPrefs`,
//! `MicroNMEALocationProvider`, `GpsGuard`): continuous or periodic (`gps period`), one fix on
//! demand (`gps once`), the limits of a search, and the optional guard against a spoofed position
//! or time. The firmware switches the receiver and hands its readings to [`GpsControl::poll`].

use alloc::format;
use alloc::string::String;
use core::fmt::Write;

use crate::gps::GpsReading;
use crate::util::{Fixed, atoi, fabsf, i32_div_10n};

/// A periodic search without a fix ends after this long, once there has been one since boot.
const SEARCH_MS: u64 = 300_000;
/// After the first fix the receiver stays on for this long, or until it uses enough satellites.
const SETTLE_MS: u64 = 10_000;
const ENOUGH_SATS: u8 = 5;
/// A 2D fix does not replace a 3D one younger than this.
const PREFER_3D_MS: u64 = 300_000;
const TIME_SYNC_MS: u64 = 1_800_000;
const MAX_FIRST_FIX_SECS: u32 = 86_400;
const MAX_FENCE_M: u32 = 20_000_000;

/// The stored settings, part of both roles' prefs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct GpsPrefs {
    /// Seconds between two acquisitions; 0 = the receiver stays on.
    pub period_secs: u32,
    /// The limit of a periodic search before the first fix since boot; 0 = none.
    pub first_fix_secs: u32,
    /// Off by default: no upstream build has it.
    pub guard: bool,
    /// The guard's fence around the node's own `lat`/`lon`; 0 = none.
    pub fence_m: u32,
}

impl Default for GpsPrefs {
    fn default() -> Self {
        Self { period_secs: 0, first_fix_secs: 3600, guard: false, fence_m: 1000 }
    }
}

impl GpsPrefs {
    pub(crate) fn serialize(&self, s: &mut String) {
        let _ = writeln!(s, "gps_period={}", self.period_secs);
        let _ = writeln!(s, "gps_ffix={}", self.first_fix_secs);
        let _ = writeln!(s, "gps_guard={}", self.guard as u8);
        let _ = writeln!(s, "gps_fence={}", self.fence_m);
    }

    pub(crate) fn load(&mut self, key: &str, value: &str) {
        let v = atoi(value);
        match key {
            "gps_period" => self.period_secs = v,
            "gps_ffix" => self.first_fix_secs = v.min(MAX_FIRST_FIX_SECS),
            "gps_guard" => self.guard = v != 0,
            "gps_fence" => self.fence_m = v.min(MAX_FENCE_M),
            _ => {}
        }
    }
}

/// What the firmware tells at each [`GpsControl::poll`].
pub struct GpsInput<'a> {
    pub prefs: &'a GpsPrefs,
    /// `gps on`.
    pub enabled: bool,
    /// The node's own `lat` and `lon`, millionths of a degree; (0, 0) = not set.
    pub home: (i32, i32),
    /// Uptime, ms.
    pub now: u64,
    /// The node's clock.
    pub clock: u32,
    pub reading: Option<GpsReading>,
}

/// What it is to do.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct GpsStep {
    /// The receiver runs.
    pub power: bool,
    /// A new trusted position.
    pub fix: Option<GpsReading>,
    /// Set the clock to this.
    pub time: Option<u32>,
}

#[derive(Clone, Copy, Debug)]
struct LastFix {
    reading: GpsReading,
    at: u64,
}

/// One stretch of the receiver being on.
#[derive(Clone, Copy, Debug)]
struct Search {
    since: u64,
    first_fix: Option<u64>,
    /// A fix good enough to stop at: 3D, or of an unknown kind.
    good_fix: bool,
}

pub struct GpsControl {
    search: Option<Search>,
    next_search: u64,
    /// `gps once` with the GPS off: on until then.
    once_until: Option<u64>,
    next_poll: u64,
    last: Option<LastFix>,
    /// Seconds with a fix in a row: the time is steady after a few.
    steady_secs: u32,
    time_wanted: bool,
    last_time_sync: u64,
    /// Seconds to the first fix: of the last search that found one, and the most.
    ttf: Option<(u32, u32)>,
    hits: u32,
    misses: u32,
    guard: Guard,
    /// The last poll's reading and clock, for the commands.
    seen: Option<GpsReading>,
    clock: u32,
}

impl GpsControl {
    /// `build_epoch`: no GPS time before it is believed (the guard).
    pub fn new(build_epoch: u32) -> Self {
        Self {
            search: None,
            next_search: 0,
            once_until: None,
            next_poll: 0,
            last: None,
            steady_secs: 0,
            time_wanted: true,
            last_time_sync: 0,
            ttf: None,
            hits: 0,
            misses: 0,
            guard: Guard::new(build_epoch),
            seen: None,
            clock: 0,
        }
    }

    /// The last trusted position, millionths of a degree and millimetres.
    pub fn position(&self) -> Option<(i32, i32, i32)> {
        self.last.map(|f| (f.reading.lat, f.reading.lon, f.reading.alt_mm))
    }

    /// The clock was set by hand: the guard's idea of its drift starts over.
    pub fn clock_set(&mut self) {
        self.guard.clock_set();
    }

    fn finish(&mut self, next: u64) {
        if self.search.take().is_some_and(|s| s.first_fix.is_none()) {
            self.misses += 1;
            self.hits = 0;
        }
        self.steady_secs = 0;
        self.next_search = next;
    }

    /// Call it often; it does its work once a second.
    pub fn poll(&mut self, input: GpsInput) -> GpsStep {
        let GpsInput { prefs, enabled, home, now, clock, reading } = input;
        let mut step = GpsStep { power: self.search.is_some(), ..Default::default() };
        if now < self.next_poll {
            return step;
        }
        self.next_poll = now + 1000;
        (self.clock, self.seen) = (clock, reading);
        self.guard.configure(prefs.guard);

        // a good fix ends `gps once` a moment later
        if self.search.is_some_and(|s| s.good_fix) {
            self.once_until = self.once_until.map(|t| t.min(now + SETTLE_MS));
        }
        self.once_until = self.once_until.filter(|&t| now < t);
        if !enabled && self.once_until.is_none() {
            // switched off is no miss
            (self.search, self.steady_secs, self.next_search) = (None, 0, 0);
            return GpsStep::default();
        }
        if self.search.is_none() && now >= self.next_search {
            self.search = Some(Search { since: now, first_fix: None, good_fix: false });
        }
        let Some(mut search) = self.search else {
            return GpsStep::default();
        };
        step.power = true;

        match reading.filter(|r| r.valid) {
            Some(r) => {
                self.steady_secs += 1;
                if r.satellites > 0 && self.guard.accept_fix(&r, prefs.fence_m, home, now) {
                    // less precise, but as valid: a recent 3D fix stays
                    let keep = r.fix_mode == 2
                        && self.last.is_some_and(|l| l.reading.fix_mode == 3 && now - l.at < PREFER_3D_MS);
                    if !keep {
                        self.last = Some(LastFix { reading: r, at: now });
                        step.fix = Some(r);
                    }
                    if search.first_fix.is_none() {
                        search.first_fix = Some(now);
                        let secs = ((now - search.since + 500) / 1000) as u32;
                        self.ttf = Some((secs, self.ttf.map_or(0, |(_, max)| max).max(secs)));
                        self.hits += 1;
                        self.misses = 0;
                    }
                    search.good_fix |= r.fix_mode != 2;
                }
            }
            None => {
                self.steady_secs = 0;
                if let Some(r) = &reading {
                    self.guard.no_fix(r.satellites);
                }
            }
        }
        self.search = Some(search);

        self.time_wanted |= now - self.last_time_sync > TIME_SYNC_MS;
        if self.time_wanted
            && self.steady_secs > 3
            && let Some(t) = reading.and_then(|r| r.time)
            && self.guard.accept_time(t, clock, now)
        {
            (self.time_wanted, self.last_time_sync) = (false, now);
            step.time = Some(t);
        }

        if prefs.period_secs > 0 && self.once_until.is_none() {
            // the clock has had its chance, or had none to take
            let time_done = !self.time_wanted || self.steady_secs > 6;
            let settled = search.first_fix.is_some_and(|t| now - t >= SETTLE_MS)
                || reading.is_some_and(|r| r.satellites >= ENOUGH_SATS);
            let limit = if self.last.is_some() { SEARCH_MS } else { prefs.first_fix_secs as u64 * 1000 };
            if (search.good_fix && time_done && settled) || (limit > 0 && now - search.since >= limit) {
                self.finish(now + prefs.period_secs as u64 * 1000);
                step.power = false;
            }
        }
        step
    }

    /// Until when a board that sleeps between packets may: `now` = not at all, as the receiver is
    /// listened to (a search with an end, or a fix the clock waits for).
    pub fn deadline(&self, prefs: &GpsPrefs, enabled: bool, now: u64) -> Option<u64> {
        if !enabled && self.once_until.is_none() {
            return None;
        }
        if self.search.is_none() {
            return Some(self.next_search);
        }
        let bounded = prefs.period_secs > 0 || self.once_until.is_some();
        (bounded || (self.time_wanted && self.seen.is_some_and(|r| r.valid))).then_some(now)
    }

    /// The `gps ...` commands of upstream 1.19 this keeps: the reply, and whether the settings
    /// (`prefs`, `enabled`) changed. `None` = none of them.
    pub(crate) fn command(
        &mut self, arg: &str, prefs: &mut GpsPrefs, enabled: &mut bool, home: (i32, i32), now: u64,
    ) -> Option<(String, bool)> {
        let (word, value) = arg.split_once(' ').map_or((arg, ""), |(w, v)| (w, v.trim()));
        let said = |s: &str| Some((String::from(s), false));
        let ok = Some((String::from("OK"), true));
        match (word, value) {
            ("", _) => Some((self.status(prefs, *enabled, now), false)),
            ("on" | "off", "") => {
                *enabled = word == "on";
                self.once_until = None;
                self.next_poll = 0;
                ok
            }
            ("fix", "") => Some((self.fix_status(now), false)),
            ("once", "" | "-s") => {
                self.time_wanted |= value == "-s";
                self.next_poll = 0;
                if !*enabled && self.once_until.is_none() {
                    self.once_until = Some(now + SEARCH_MS);
                    return said("OK - turning on and acquiring");
                }
                if self.search.is_none() {
                    self.next_search = 0;
                    return said("OK - waking gps");
                }
                said("OK - gps already on")
            }
            ("sync", "") => {
                self.time_wanted = true;
                said("OK")
            }
            ("period", "") if prefs.period_secs == 0 => said("> 0 (continuous)"),
            ("period", "") => Some((format!("> {}", prefs.period_secs), false)),
            ("period", v) => {
                let Some(secs) = parse_duration(v) else {
                    return said("Error, invalid gps period");
                };
                (prefs.period_secs, *enabled) = (secs, true);
                (self.search, self.next_search, self.next_poll) = (None, 0, 0);
                ok
            }
            ("firstfix", "") if prefs.first_fix_secs == 0 => said("> 0 (no limit)"),
            ("firstfix", "") => Some((format!("> {}", prefs.first_fix_secs), false)),
            ("firstfix", v) => {
                let Some(secs) = parse_duration(v).filter(|&s| s <= MAX_FIRST_FIX_SECS) else {
                    return said("Error, invalid first fix timeout");
                };
                prefs.first_fix_secs = secs;
                ok
            }
            ("fix_stats", "") => {
                let (last, max) = match self.ttf {
                    Some((last, max)) => (show_duration(last), show_duration(max)),
                    None => ("-".into(), "-".into()),
                };
                Some((format!("> ttf:{last}/{max} ok:{} miss:{}", self.hits, self.misses), false))
            }
            ("guard", "") => Some((self.guard.status(prefs.guard, now), false)),
            ("guard", "on" | "off") => {
                prefs.guard = value == "on";
                ok
            }
            ("fence", "") => Some((format!("> {}", prefs.fence_m), false)),
            ("fence", v) => {
                let Some(m) = v.parse().ok().filter(|&m: &u32| m <= MAX_FENCE_M) else {
                    return said("Error, invalid fence");
                };
                prefs.fence_m = m;
                ok
            }
            ("ref", "") => Some((format!("> {}", show_position(home.0, home.1)), false)),
            _ => None,
        }
    }

    /// `gps guard accept`: the operator says the GPS time of an alert is right. The time to set.
    pub(crate) fn accept_time(&mut self, now: u64) -> Result<u32, &'static str> {
        if !self.guard.alert {
            return Err("Error, no time alert");
        }
        let t = self.seen.filter(|r| r.valid && self.steady_secs > 3).and_then(|r| r.time);
        match t.filter(|&t| self.guard.accept_alerted(t, self.clock, now)) {
            Some(t) => {
                (self.time_wanted, self.last_time_sync) = (false, now);
                Ok(t)
            }
            None => Err("Error, no current trusted fix with the alerted time"),
        }
    }

    fn status(&self, prefs: &GpsPrefs, enabled: bool, now: u64) -> String {
        let mode = match prefs.period_secs {
            0 => "continuous".into(),
            s => format!("periodic ({s}s)"),
        };
        if !enabled && self.once_until.is_none() {
            return format!("> off, {mode}");
        }
        let activity = if self.search.is_some() || self.next_search <= now { "active" } else { "waiting" };
        let fix = match &self.last {
            Some(f) => format!("{} sats {} ago", f.reading.satellites, show_duration(((now - f.at) / 1000) as u32)),
            None => "no fix".into(),
        };
        format!("> on, {activity}, {fix}, {mode}")
    }

    fn fix_status(&self, now: u64) -> String {
        let search = match &self.search {
            Some(s) => format!(", acq {}", show_duration(((now - s.since) / 1000) as u32)),
            None => String::new(),
        };
        let Some(f) = &self.last else {
            return format!("> No fix{search}");
        };
        let (r, position) = (&f.reading, show_position(f.reading.lat, f.reading.lon));
        // the poll before last at the latest
        if now - f.at <= 2500 && self.search.is_some() {
            format!("> Fix ({} sat): {position}", r.satellites)
        } else {
            let age = show_duration(((now - f.at) / 1000) as u32);
            format!("> Fix {age} ago ({} sat){search}: {position}", r.satellites)
        }
    }
}

fn show_position(lat: i32, lon: i32) -> String {
    format!("{}, {}", Fixed(i32_div_10n(lat, 6), 6), Fixed(i32_div_10n(lon, 6), 6))
}

/// One unit, rounded down: `45s`, `12m`, `3h`.
fn show_duration(secs: u32) -> String {
    match secs {
        0..60 => format!("{secs}s"),
        60..3600 => format!("{}m", secs / 60),
        _ => format!("{}h", secs / 3600),
    }
}

/// `<n>[s|m|h|d]`, seconds by default.
fn parse_duration(s: &str) -> Option<u32> {
    let (n, unit) = match s.char_indices().last()? {
        (i, 's') => (&s[..i], 1),
        (i, 'm') => (&s[..i], 60),
        (i, 'h') => (&s[..i], 3600),
        (i, 'd') => (&s[..i], 86_400),
        _ => (s, 1),
    };
    n.parse::<u32>().ok()?.checked_mul(unit)
}

const GUARD_MIN_SATS: u8 = 4;
/// HDOP 4.0, in tenths.
const GUARD_MAX_HDOP10: u8 = 40;
/// This many consistent fixes in a row, a second apart, before one is trusted...
const GUARD_STABLE_FIXES: u8 = 5;
/// ...each within this many metres of the one before.
const GUARD_STABLE_M: f32 = 100.0;
const GUARD_MAX_SPEED_KMH: f32 = 250.0;
/// The most GPS moves a plausible clock.
const GUARD_MAX_STEP: u32 = 600;
/// After the first sync only by the clock's own drift: so much, and a second per 10000.
const GUARD_DRIFT_SECS: u32 = 5;
/// GPS and clock disagreeing by the same offset for this long is an alert.
const GUARD_ALERT_MS: u64 = 3_600_000;
const GUARD_ALERT_TOLERANCE: i64 = 60;
/// A trusted fix counts as current for this long.
const GUARD_CURRENT_MS: u64 = 5000;
const TEN_YEARS: u32 = 10 * 365 * 86_400;

/// Checks of position and time against spoofing (upstream `GpsGuard`).
struct Guard {
    on: bool,
    min_epoch: u32,
    /// The last trusted position and when.
    trusted: Option<((i32, i32), u64)>,
    /// The fixes in a row that agree, and the last of them.
    stable: u8,
    candidate: (i32, i32),
    fix_status: String,
    time_status: String,
    /// When a GPS time was last accepted.
    synced: Option<u64>,
    /// The time refused: GPS minus clock, and since when.
    disagreement: Option<(i64, u64)>,
    alert: bool,
}

impl Guard {
    fn new(build_epoch: u32) -> Self {
        Self {
            on: false,
            min_epoch: build_epoch.saturating_sub(86_400),
            trusted: None,
            stable: 0,
            candidate: (0, 0),
            fix_status: "no fix".into(),
            time_status: "-".into(),
            synced: None,
            disagreement: None,
            alert: false,
        }
    }

    /// Switched on or off, it starts over.
    fn configure(&mut self, on: bool) {
        if on != self.on {
            *self = Self { on, ..Self::new(self.min_epoch + 86_400) };
        }
    }

    fn clock_set(&mut self) {
        (self.synced, self.disagreement, self.alert) = (None, None, false);
    }

    fn no_fix(&mut self, sats: u8) {
        self.stable = 0;
        self.fix_status = format!("no fix {sats}sat");
    }

    fn accept_fix(&mut self, r: &GpsReading, fence_m: u32, home: (i32, i32), now: u64) -> bool {
        if !self.on {
            return true;
        }
        let here = (r.lat, r.lon);
        let from_home = if fence_m > 0 && home != (0, 0) { distance_m(home, here) } else { 0.0 };
        let moved = self.trusted.map(|(p, at)| (distance_m(p, here), ((now - at) as f32 / 1000.0).max(1.0)));
        let refused = if r.satellites < GUARD_MIN_SATS {
            Some(("sats", 0.0))
        } else if r.hdop10 == 0 || r.hdop10 > GUARD_MAX_HDOP10 {
            Some(("hdop", 0.0))
        } else if from_home > fence_m as f32 {
            Some(("fence", from_home))
        } else {
            moved.filter(|(m, secs)| m / secs > GUARD_MAX_SPEED_KMH / 3.6).map(|(m, _)| ("jump", m))
        };
        if let Some((why, metres)) = refused {
            self.stable = 0;
            self.fix_status = match metres {
                0.0 => format!("rej {why}"),
                m => format!("rej {why} {}km", Fixed((m / 1000.0) as f64, 1)),
            };
            return false;
        }
        if self.trusted.is_none() || self.stable < GUARD_STABLE_FIXES {
            if self.stable > 0 && distance_m(self.candidate, here) > GUARD_STABLE_M {
                self.stable = 0;
            }
            self.stable += 1;
            self.candidate = here;
            if self.stable < GUARD_STABLE_FIXES {
                self.fix_status = format!("settle {}/{GUARD_STABLE_FIXES}", self.stable);
                return false;
            }
        }
        self.trusted = Some((here, now));
        self.fix_status = format!("ok {}sat", r.satellites);
        true
    }

    fn is_current(&self, now: u64) -> bool {
        self.trusted.is_some_and(|(_, at)| now - at <= GUARD_CURRENT_MS)
    }

    fn is_plausible(&self, epoch: u32) -> bool {
        (self.min_epoch..=self.min_epoch.saturating_add(TEN_YEARS)).contains(&epoch)
    }

    fn accept_time(&mut self, gps: u32, clock: u32, now: u64) -> bool {
        if !self.on {
            return true;
        }
        let step = gps as i64 - clock as i64;
        let refused = if !self.is_current(now) {
            Some("rej nofix".into())
        } else if !self.is_plausible(gps) {
            Some("rej range".into())
        } else if self.is_plausible(clock) {
            // once synced, only the clock's drift is corrected: nobody walks it away in steps
            let limit = self.synced.map_or(GUARD_MAX_STEP, |at| {
                (GUARD_DRIFT_SECS + ((now - at) / 10_000_000) as u32).min(GUARD_MAX_STEP)
            });
            (step.unsigned_abs() > limit as u64).then(|| {
                match self.disagreement {
                    Some((offset, since)) if (step - offset).abs() <= GUARD_ALERT_TOLERANCE => {
                        self.alert |= now - since >= GUARD_ALERT_MS;
                    }
                    _ => (self.disagreement, self.alert) = (Some((step, now)), false),
                }
                format!("rej step {step}s")
            })
        } else {
            None // no clock to speak of: GPS sets it
        };
        if let Some(why) = refused {
            self.time_status = why;
            return false;
        }
        self.time_status = format!("ok {step:+}s");
        self.clock_set();
        self.synced = Some(now);
        true
    }

    fn accept_alerted(&mut self, gps: u32, clock: u32, now: u64) -> bool {
        let step = gps as i64 - clock as i64;
        let same = self.disagreement.is_some_and(|(offset, _)| (step - offset).abs() <= GUARD_ALERT_TOLERANCE);
        if !self.alert || !same || !self.is_current(now) || !self.is_plausible(gps) {
            return false;
        }
        self.clock_set();
        self.synced = Some(now);
        self.time_status = "ok manual".into();
        true
    }

    fn status(&self, on: bool, now: u64) -> String {
        if !on {
            return "> off".into();
        }
        // checked only when a sync is due: an old "ok" without a current fix isn't shown as one
        let waits = self.time_status.starts_with("ok") && !self.is_current(now);
        let time = if waits { "wait" } else { &self.time_status };
        let mut s = format!("> {} time {time}", self.fix_status);
        if self.alert
            && let Some((offset, since)) = self.disagreement
        {
            let _ = write!(s, " ALERT gps-clk {offset:+}s {}m", (now - since) / 60_000);
        }
        s
    }
}

/// Great-circle distance in metres of two positions in millionths of a degree.
fn distance_m(a: (i32, i32), b: (i32, i32)) -> f32 {
    use core::f32::consts::{FRAC_PI_2, PI};
    const RAD: f32 = PI / 180e6;
    // up to 90 degrees either way, good to 7 digits
    let sin = |x: f32| {
        let x2 = x * x;
        x * (1.0 - x2 / 6.0 * (1.0 - x2 / 20.0 * (1.0 - x2 / 42.0 * (1.0 - x2 / 72.0 * (1.0 - x2 / 110.0)))))
    };
    let cos_lat = |lat: i32| sin(FRAC_PI_2 - fabsf(lat as f32 * RAD));
    let half = |d: i64| sin(d as f32 * RAD / 2.0);
    // the differences as integers: no digits are lost on close points
    let mut dlon = b.1 as i64 - a.1 as i64;
    if dlon.abs() > 180_000_000 {
        dlon -= dlon.signum() * 360_000_000;
    }
    let (s_lat, s_lon) = (half(b.0 as i64 - a.0 as i64), half(dlon));
    let h = sqrt((s_lat * s_lat + cos_lat(a.0) * cos_lat(b.0) * s_lon * s_lon).min(1.0));
    let asin = |x: f32| {
        let x2 = x * x;
        x * (1.0 + x2 * (1.0 / 6.0 + x2 * (3.0 / 40.0 + x2 * (15.0 / 336.0 + x2 * (105.0 / 3456.0)))))
    };
    let angle = if h <= 0.5 { asin(h) } else { FRAC_PI_2 - 2.0 * asin(sqrt((1.0 - h) / 2.0)) };
    2.0 * 6_371_000.0 * angle
}

/// Newton's method from a guess by the exponent.
fn sqrt(x: f32) -> f32 {
    if x <= 0.0 {
        return 0.0;
    }
    let mut y = f32::from_bits((x.to_bits() >> 1) + 0x1FBD_1DF5);
    for _ in 0..4 {
        y = (y + x / y) / 2.0;
    }
    y
}

#[cfg(test)]
mod tests {
    use super::*;

    const BUILD: u32 = 1_766_000_000;
    const HOME: (i32, i32) = (56_151_000, 101_633_000);

    struct Rig {
        gps: GpsControl,
        prefs: GpsPrefs,
        enabled: bool,
        now: u64,
        clock: u32,
        reading: Option<GpsReading>,
    }

    impl Rig {
        fn new(prefs: GpsPrefs) -> Self {
            Self { gps: GpsControl::new(BUILD), prefs, enabled: true, now: 10_000, clock: BUILD + 100, reading: None }
        }

        /// A second passes; GPS and clock both go on.
        fn tick(&mut self) -> GpsStep {
            self.now += 1000;
            self.clock += 1;
            if let Some(t) = self.reading.as_mut().and_then(|r| r.time.as_mut()) {
                *t += 1;
            }
            let step = self.gps.poll(GpsInput {
                prefs: &self.prefs,
                enabled: self.enabled,
                home: HOME,
                now: self.now,
                clock: self.clock,
                reading: self.reading,
            });
            self.clock = step.time.unwrap_or(self.clock);
            step
        }

        fn ticks(&mut self, n: u32) -> GpsStep {
            (0..n).map(|_| self.tick()).last().unwrap()
        }

        fn cmd(&mut self, arg: &str) -> String {
            self.gps.command(arg, &mut self.prefs, &mut self.enabled, HOME, self.now).unwrap().0
        }
    }

    fn fix(offset: i64, sats: u8) -> GpsReading {
        GpsReading {
            valid: true,
            lat: HOME.0,
            lon: HOME.1,
            satellites: sats,
            hdop10: 12,
            fix_mode: 3,
            time: Some((BUILD as i64 + 100 + offset) as u32),
            ..Default::default()
        }
    }

    #[test]
    fn continuous_stays_on_and_sets_the_clock() {
        let mut r = Rig::new(GpsPrefs::default());
        assert!(r.tick().power);
        assert_eq!(r.cmd(""), "> on, active, no fix, continuous");
        assert_eq!(r.cmd("fix"), "> No fix, acq 0s");
        r.reading = Some(fix(40, 7));
        assert_eq!(r.tick().fix, r.reading);
        assert_eq!(r.tick().time, None, "not steady yet");
        assert_eq!(r.ticks(2).time, r.reading.unwrap().time);
        assert_eq!(r.ticks(1000), GpsStep { power: true, fix: r.reading, time: None });
        assert_eq!(r.cmd(""), "> on, active, 7 sats 0s ago, continuous");
        assert_eq!(r.cmd("fix"), "> Fix (7 sat): 56.151000, 101.633000");
        assert_eq!(r.cmd("fix_stats"), "> ttf:1s/1s ok:1 miss:0");
        r.cmd("off");
        assert_eq!(r.tick(), GpsStep::default());
        assert_eq!(r.cmd(""), "> off, continuous");
        assert!(r.gps.position().is_some());
    }

    #[test]
    fn periodic_sleeps_between_fixes() {
        let mut r = Rig::new(GpsPrefs::default());
        assert_eq!(r.cmd("period 10m"), "OK");
        assert_eq!(r.cmd("period"), "> 600");
        r.reading = Some(fix(0, 8));
        assert!(r.ticks(3).power, "the time isn't steady yet");
        assert!(!r.tick().power);
        r.reading = None;
        assert_eq!(r.gps.deadline(&r.prefs, true, r.now), Some(r.now + 600_000));
        assert_eq!(r.cmd(""), "> on, waiting, 8 sats 0s ago, periodic (600s)");
        assert!(!r.ticks(599).power);
        assert!(r.tick().power);
        // nothing is found any more: five minutes, then the next period
        assert!(r.ticks(299).power);
        assert!(!r.tick().power);
        assert_eq!(r.cmd("fix_stats"), "> ttf:0s/0s ok:0 miss:1");
        assert_eq!(r.cmd("once"), "OK - waking gps");
        assert!(r.tick().power);
        assert_eq!(r.cmd("once"), "OK - gps already on");
    }

    #[test]
    fn the_first_fix_may_take_longer() {
        let mut r = Rig::new(GpsPrefs { period_secs: 60, ..Default::default() });
        assert!(r.ticks(3600).power);
        assert!(!r.tick().power, "an hour is over");
        assert_eq!(r.cmd("firstfix 90s"), "OK");
        assert_eq!(r.cmd("firstfix"), "> 90");
        assert_eq!(r.cmd("firstfix 2d"), "Error, invalid first fix timeout");
        assert_eq!(r.cmd("firstfix 0"), "OK");
        assert_eq!(r.cmd("firstfix"), "> 0 (no limit)");
        assert!(r.ticks(60).power);
        assert!(r.ticks(100_000).power);
    }

    #[test]
    fn a_flat_fix_is_taken_but_waited_on() {
        let mut r = Rig::new(GpsPrefs { period_secs: 60, ..Default::default() });
        r.reading = Some(GpsReading { fix_mode: 2, ..fix(0, 8) });
        assert!(r.ticks(100).power);
        assert!(r.gps.position().is_some());
        r.reading = Some(fix(100, 8));
        assert!(!r.tick().power, "3D at last");
        r.reading = Some(GpsReading { fix_mode: 2, lat: 1, ..fix(200, 8) });
        r.ticks(65);
        assert_eq!(r.gps.position().unwrap().0, HOME.0, "the 3D one is still good");
    }

    #[test]
    fn once_turns_itself_off() {
        let mut r = Rig::new(GpsPrefs::default());
        r.enabled = false;
        assert!(!r.tick().power);
        assert_eq!(r.cmd("once -s"), "OK - turning on and acquiring");
        assert!(r.tick().power);
        r.reading = Some(fix(30, 6));
        assert!(r.ticks(5).power);
        assert_eq!(r.clock, r.reading.unwrap().time.unwrap());
        assert!(!r.ticks(10).power);
        assert!(!r.enabled);
        r.reading = None;
        r.cmd("once");
        assert!(r.ticks(299).power);
        assert!(!r.tick().power, "nothing found in five minutes");
    }

    #[test]
    fn the_guard_wants_steady_fixes_near_home() {
        let mut r = Rig::new(GpsPrefs { guard: true, ..Default::default() });
        r.reading = Some(fix(0, 7));
        assert_eq!(r.ticks(4).fix, None);
        assert_eq!(r.cmd("guard"), "> settle 4/5 time rej nofix");
        assert!(r.tick().fix.is_some());
        r.tick();
        assert_eq!(r.cmd("guard"), "> ok 7sat time ok +0s");

        for (bad, says) in [
            (GpsReading { satellites: 3, ..fix(0, 3) }, "> rej sats"),
            (GpsReading { hdop10: 41, ..fix(0, 7) }, "> rej hdop"),
            (GpsReading { hdop10: 0, ..fix(0, 7) }, "> rej hdop"),
            (GpsReading { lat: HOME.0 + 20_000, ..fix(0, 7) }, "> rej fence 2.2km"),
            (GpsReading { lat: HOME.0 + 8_000, ..fix(0, 7) }, "> rej jump 0.9km"),
        ] {
            r.reading = Some(bad);
            assert_eq!(r.tick().fix, None);
            assert!(r.cmd("guard").starts_with(says), "{} {says}", r.cmd("guard"));
        }
        assert_eq!(r.gps.position().unwrap().0, HOME.0);
        assert_eq!(r.cmd("fence 3000"), "OK");
        assert_eq!(r.cmd("fence x"), "Error, invalid fence");
        r.reading = Some(GpsReading { lat: HOME.0 + 20_000, ..fix(0, 7) });
        assert!(r.ticks(60).fix.is_some(), "slow enough by now, and inside");
        assert_eq!(r.cmd("ref"), "> 56.151000, 101.633000");
        r.cmd("guard off");
        r.reading = Some(GpsReading { lat: 5, ..fix(0, 1) });
        assert!(r.tick().fix.is_some());
        assert_eq!(r.cmd("guard"), "> off");
    }

    #[test]
    fn the_guard_lets_nobody_walk_the_clock_away() {
        let mut r = Rig::new(GpsPrefs { guard: true, ..Default::default() });
        r.reading = Some(fix(500, 7));
        r.ticks(10);
        assert_eq!(r.clock, r.reading.unwrap().time.unwrap(), "up to ten minutes at first");
        let honest = r.reading.unwrap().time.unwrap() as i64 - r.clock as i64;
        assert_eq!(honest, 0);
        // half an hour later the "GPS" is 5 minutes ahead
        r.reading.as_mut().unwrap().time.as_mut().unwrap().add(300);
        let before = r.clock;
        r.ticks(1900);
        assert_eq!(r.clock, before + 1900);
        assert!(r.cmd("guard").contains("time rej step 300s"), "{}", r.cmd("guard"));
        assert_eq!(r.gps.accept_time(r.now), Err("Error, no time alert"));
        r.ticks(3700);
        assert!(r.cmd("guard").contains("ALERT gps-clk +300s"), "{}", r.cmd("guard"));
        assert_eq!(r.gps.accept_time(r.now), Ok(r.reading.unwrap().time.unwrap()));
        assert!(r.cmd("guard").ends_with("time ok manual"));

        // a clock from another age is no clock
        let mut r = Rig::new(GpsPrefs { guard: true, ..Default::default() });
        r.clock = 3_500_000_000;
        r.reading = Some(fix(0, 7));
        r.ticks(10);
        assert_eq!(r.clock, r.reading.unwrap().time.unwrap());
        // and a GPS time before this firmware was made is none
        let mut r = Rig::new(GpsPrefs { guard: true, ..Default::default() });
        r.reading = Some(fix(-200_000, 7));
        r.ticks(10);
        assert_eq!(r.clock, BUILD + 110);
        assert!(r.cmd("guard").ends_with("time rej range"));
    }

    trait Add {
        fn add(&mut self, n: u32);
    }
    impl Add for u32 {
        fn add(&mut self, n: u32) {
            *self += n;
        }
    }

    #[test]
    fn distances() {
        let near = |a: f32, b: f32| (a - b).abs() <= b * 0.001;
        assert_eq!(distance_m(HOME, HOME), 0.0);
        assert!(near(distance_m((0, 0), (0, 1_000_000)), 111_195.0));
        assert!(near(distance_m((55_755_826, 37_617_300), (59_934_280, 30_335_099)), 633_000.0), "Moscow, St Petersburg");
        assert!(near(distance_m((0, 179_999_000), (0, -179_999_000)), 222.4), "over the date line");
        assert!(near(distance_m((0, 0), (0, 180_000_000)), 20_015_087.0));
        assert!(near(distance_m((-90_000_000, 0), (90_000_000, 0)), 20_015_087.0));
        assert!((distance_m(HOME, (HOME.0 + 100, HOME.1)) - 11.1).abs() < 0.1);
    }

    #[test]
    fn durations_and_stored_lines() {
        for (s, secs) in [("0", Some(0)), ("90", Some(90)), ("5m", Some(300)), ("2h", Some(7200)), ("1d", Some(86_400)), ("m", None), ("", None), ("5x", None), ("-1", None), ("99999d", None)] {
            assert_eq!(parse_duration(s), secs, "{s}");
        }
        let p = GpsPrefs { period_secs: 900, first_fix_secs: 0, guard: true, fence_m: 0 };
        let mut text = String::new();
        p.serialize(&mut text);
        let mut q = GpsPrefs::default();
        for (k, v) in text.lines().filter_map(|l| l.split_once('=')) {
            q.load(k, v);
        }
        assert_eq!(p, q);
    }
}
