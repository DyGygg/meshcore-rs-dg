//! Telemetry pushed to subscribers (upstream 1.19, `REQ_TYPE_SUBSCRIBE`): a client names the values
//! it watches and how far each must move; once a minute the repeater compares, and sends its
//! telemetry when one did. In RAM only: the client subscribes again before its time is up.

use alloc::boxed::Box;
use alloc::vec::Vec;

use super::*;
use crate::lpp;

/// The longest subscription, in seconds.
const MAX_SECS: u16 = 3600;
/// Upstream keeps the watched values in this many bytes.
const MAX_DELTAS_LEN: usize = 14;
const CHECK_INTERVAL_MS: u64 = 60_000;

/// One watched value.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Watch {
    channel: u8,
    kind: u8,
    min_delta: f32,
}

#[derive(Clone, Debug)]
pub struct Subscription {
    tag: [u8; 4],
    /// Uptime, ms.
    expires: u64,
    /// The scope of floods to the client.
    region: u16,
    /// Each with the value last pushed.
    watches: Vec<(Watch, f32)>,
}

/// The watched values as a client writes them: LPP records with upstream's own sizes and scales
/// (`LPPDataHelpers.h`), which differ from the library's for the humidity.
fn parse_watches(mut deltas: &[u8]) -> Vec<Watch> {
    let mut out = Vec::new();
    while let [channel, kind, rest @ ..] = deltas {
        let size = match kind {
            136 => 9,
            240 => 8,
            113 | 134 => 6,
            100 | 118 | 130 | 131 | 133 => 4,
            135 => 3,
            2 | 3 | 101 | 103 | 104 | 115 | 116 | 117 | 121 | 125 | 128 | 132 => 2,
            _ => 1,
        };
        let multiplier = match kind {
            117 | 130 | 131 => 1000.0,
            2 | 3 | 116 => 100.0,
            103 | 104 | 115 => 10.0,
            _ => 1.0,
        };
        let Some((value, next)) = rest.split_at_checked(size) else {
            break;
        };
        // movement (GPS) and the like are no single value: a repeater's telemetry has none
        if size <= 4 {
            let raw = value.iter().fold(0u32, |v, &b| v << 8 | b as u32);
            out.push(Watch { channel: *channel, kind: *kind, min_delta: raw as f32 / multiplier });
        }
        deltas = next;
    }
    out
}

impl Repeater {
    /// The node's telemetry as LPP records: battery, sensors (if `environment`), the chip's own
    /// temperature.
    pub(super) fn telemetry_lpp(&self, environment: bool, out: &mut Vec<u8>) {
        let volts = (self.board.batt_mv as u32 / 10) as u16; // 0.01 V
        out.extend_from_slice(&[TELEM_CHANNEL_SELF, LPP_VOLTAGE]);
        out.extend_from_slice(&volts.to_be_bytes());
        if environment {
            out.extend_from_slice(&self.board.sensor_lpp);
        }
        if let Some(t) = self.board.mcu_temp_c {
            out.extend_from_slice(&[TELEM_CHANNEL_SELF, LPP_TEMPERATURE]);
            out.extend_from_slice(&((t * 10.0) as i16).to_be_bytes());
        }
    }

    /// `[tag 4][seconds u16][reserved][length][watched values]`, not for guests; the reply says
    /// for how long and in which scope, or 0 seconds if there is none to use.
    pub(super) fn subscribe(&mut self, ctx: &MeshCtx, client: usize, args: &[u8], reply: &mut Vec<u8>) {
        let guest = self.acl[client].permissions & PERM_ACL_ROLE_MASK == PERM_ACL_GUEST;
        let Some((head, deltas)) = args.split_first_chunk::<8>().filter(|_| !guest && self.room.is_none()) else {
            return reply.clear();
        };
        let request_region = self.recv_region.filter(|&id| id != 0).and_then(|id| self.regions.find_by_id(id));
        let region = request_region.or_else(|| self.regions.default_region());
        let deltas = deltas.get(..head[7] as usize).filter(|d| (3..=MAX_DELTAS_LEN).contains(&d.len()));
        let (Some(region), Some(deltas)) = (region, deltas) else {
            return reply.extend_from_slice(&[0; 4]);
        };
        let secs = u16::from_le_bytes([head[4], head[5]]).min(MAX_SECS);
        // one renewed goes on from what the client was last told
        let old = self.acl[client].subscription.take();
        let last = |w: &Watch| {
            old.as_ref().and_then(|s| s.watches.iter().find(|(o, _)| (o.channel, o.kind) == (w.channel, w.kind))).map_or(0.0, |o| o.1)
        };
        self.acl[client].subscription = Some(Box::new(Subscription {
            tag: [head[0], head[1], head[2], head[3]],
            expires: ctx.now + secs as u64 * 1000,
            region: region.id,
            watches: parse_watches(deltas).into_iter().map(|w| (w, last(&w))).collect(),
        }));
        reply.extend_from_slice(&secs.to_le_bytes());
        reply.extend_from_slice(&[0; 2]);
        reply.extend_from_slice(region.name.as_bytes());
        if self.next_telemetry_push == 0 {
            self.next_telemetry_push = ctx.now + CHECK_INTERVAL_MS;
        }
    }

    pub(super) fn unsubscribe(&mut self, ctx: &mut MeshCtx, client: usize, reply: &mut Vec<u8>) {
        let guest = self.acl[client].permissions & PERM_ACL_ROLE_MASK == PERM_ACL_GUEST;
        if guest || self.room.is_some() {
            return reply.clear();
        }
        self.acl[client].subscription = None;
        reply.extend_from_slice(&[0; 8]);
        let mut blob = [0u8; 2];
        ctx.rng.fill(&mut blob); // packet-hash uniqueness
        reply.extend_from_slice(&blob);
    }

    /// Once a minute, while anybody is subscribed.
    pub(super) fn telemetry_push_loop(&mut self, ctx: &mut MeshCtx) {
        if self.next_telemetry_push == 0 || ctx.now < self.next_telemetry_push {
            return;
        }
        for c in &mut self.acl {
            c.subscription.take_if(|s| s.expires < ctx.now);
        }
        if self.acl.iter().all(|c| c.subscription.is_none()) {
            self.next_telemetry_push = 0;
            return;
        }
        self.next_telemetry_push = ctx.now + CHECK_INTERVAL_MS;

        let mut telemetry = Vec::new();
        self.telemetry_lpp(true, &mut telemetry);
        for i in 0..self.acl.len() {
            let Some(s) = self.acl[i].subscription.as_mut() else {
                continue;
            };
            let Some(scope) = self.regions.find_by_id(s.region).and_then(|r| self.regions.first_key(r)) else {
                continue; // the region is gone
            };
            let value = |w: &Watch| lpp::find(&telemetry, w.channel, w.kind).unwrap_or(0.0);
            if !s.watches.iter().any(|(w, last)| crate::util::fabsf(value(w) - last) > w.min_delta) {
                continue;
            }
            for (w, last) in &mut s.watches {
                *last = value(w);
            }
            let mut data = Vec::with_capacity(8 + telemetry.len());
            data.extend_from_slice(&s.tag);
            data.extend_from_slice(&ctx.current_time_unique().to_le_bytes());
            data.extend_from_slice(&telemetry);
            let c = &self.acl[i];
            let Some(pkt) = ctx.create_datagram(PAYLOAD_TYPE_RESPONSE, &c.id, &c.shared_secret, &data) else {
                continue;
            };
            match c.out_path() {
                Some((len, path)) => ctx.send_direct(pkt, len, path, 0),
                None => self.send_flood_scoped(ctx, pkt, Some(scope), 0, self.prefs.path_hash_mode as usize + 1),
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn watched_values() {
        let w = |channel, kind, min_delta| Watch { channel, kind, min_delta };
        assert_eq!(parse_watches(&[1, 116, 0, 10, 2, 104, 0, 50]), [w(1, 116, 0.1), w(2, 104, 5.0)]);
        assert_eq!(parse_watches(&[1, 136, 0, 0, 0, 50, 0, 0, 0, 0, 0, 1, 103, 0, 5]), [w(1, 103, 0.5)], "no movement");
        assert_eq!(parse_watches(&[1, 116, 0]), [], "cut short");
        assert_eq!(parse_watches(&[1]), []);
    }
}
