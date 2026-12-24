//! Multicast DNS for the companion's TCP link (upstream 1.19, `ENABLE_ESP_MDNS`): apps on the same
//! Wi-Fi find the node as a `_meshcore._tcp` service (RFC 6762 and 6763, as much as one service
//! needs). The firmware owns the socket; packets are read and written here.

use alloc::string::String;
use alloc::vec::Vec;

pub const PORT: u16 = 5353;
pub const GROUP: [u8; 4] = [224, 0, 0, 251];

const SERVICE: [&str; 3] = ["_meshcore", "_tcp", "local"];
const SERVICES: [&str; 4] = ["_services", "_dns-sd", "_udp", "local"];

const TYPE_A: u16 = 1;
const TYPE_PTR: u16 = 12;
const TYPE_TXT: u16 = 16;
const TYPE_SRV: u16 = 33;
const TYPE_ANY: u16 = 255;
const CLASS_IN: u16 = 1;
/// Of a record only this node has: receivers drop what they knew before.
const CACHE_FLUSH: u16 = 0x8000;
const TTL_HOST: u32 = 120;
const TTL_SERVICE: u32 = 4500;
/// Labels of the longest name looked at.
const MAX_LABELS: usize = 8;

/// The one service of this node.
pub struct Service {
    /// Host and instance name ([`host_name`]).
    pub host: String,
    pub port: u16,
    pub txt: Vec<(&'static str, String)>,
}

/// `meshcore_<node name>`, without what a host name cannot hold.
pub fn host_name(node_name: &str) -> String {
    let mut s = String::from("meshcore_");
    s.extend(node_name.chars().filter(|c| c.is_ascii_alphanumeric() || matches!(c, '-' | '_')));
    s.truncate(63);
    s
}

/// Which records an answer carries.
#[derive(Clone, Copy, Default, PartialEq, Debug)]
struct Wanted {
    /// The list of service types.
    types: bool,
    /// The service's instances: this node.
    instances: bool,
    /// Port, host and TXT of the instance.
    details: bool,
    address: bool,
}

impl Service {
    /// Unasked, when the node comes up.
    pub fn announcement(&self, address: [u8; 4]) -> Vec<u8> {
        self.response(&[0; 2], &[], Wanted { types: false, instances: true, details: true, address: true }, address)
    }

    /// The answer to a query, if it asks for anything of this node. `legacy`: it came from another
    /// port than 5353, from a plain resolver that takes a unicast answer repeating its question.
    pub fn answer(&self, query: &[u8], legacy: bool, address: [u8; 4]) -> Option<Vec<u8>> {
        let header = query.first_chunk::<12>()?;
        if header[2] & 0xF8 != 0 {
            return None; // a response, or no plain query
        }
        let mut wanted = Wanted::default();
        let mut at = 12;
        for _ in 0..u16::from_be_bytes([header[4], header[5]]) {
            let (name, end) = read_name(query, at)?;
            let kind = u16::from_be_bytes([*query.get(end)?, *query.get(end + 1)?]);
            at = end + 4;
            let is = |t: u16| kind == t || kind == TYPE_ANY;
            if same(&name, &SERVICES) {
                wanted.types |= is(TYPE_PTR);
            } else if same(&name, &SERVICE) && is(TYPE_PTR) {
                (wanted.instances, wanted.details, wanted.address) = (true, true, true);
            } else if same(&name, &self.instance()) && (is(TYPE_SRV) || is(TYPE_TXT)) {
                (wanted.details, wanted.address) = (true, true);
            } else if same(&name, &[self.host.as_str(), "local"]) {
                wanted.address |= is(TYPE_A);
            }
        }
        if wanted == Wanted::default() {
            return None;
        }
        let questions = if legacy { query.get(12..at)? } else { &[] };
        let id = if legacy { [header[0], header[1]] } else { [0; 2] };
        let mut out = self.response(&id, questions, wanted, address);
        if legacy {
            out[4..6].copy_from_slice(&header[4..6]);
        }
        Some(out)
    }

    fn instance(&self) -> [&str; 4] {
        [&self.host, SERVICE[0], SERVICE[1], SERVICE[2]]
    }

    fn response(&self, id: &[u8; 2], questions: &[u8], wanted: Wanted, address: [u8; 4]) -> Vec<u8> {
        let host = [self.host.as_str(), "local"];
        let mut records = Vec::new();
        let mut count = 0u16;
        let mut record = |name: &[&str], kind: u16, class: u16, ttl: u32, data: &[u8]| {
            push_name(&mut records, name);
            records.extend_from_slice(&kind.to_be_bytes());
            records.extend_from_slice(&class.to_be_bytes());
            records.extend_from_slice(&ttl.to_be_bytes());
            records.extend_from_slice(&(data.len() as u16).to_be_bytes());
            records.extend_from_slice(data);
            count += 1;
        };
        // the flag is mDNS's own: a plain resolver knows no such class
        let own = if questions.is_empty() { CLASS_IN | CACHE_FLUSH } else { CLASS_IN };
        if wanted.types {
            record(&SERVICES, TYPE_PTR, CLASS_IN, TTL_SERVICE, &name(&SERVICE));
        }
        if wanted.instances {
            record(&SERVICE, TYPE_PTR, CLASS_IN, TTL_SERVICE, &name(&self.instance()));
        }
        if wanted.details {
            let mut srv = Vec::from([0; 4]); // priority, weight
            srv.extend_from_slice(&self.port.to_be_bytes());
            push_name(&mut srv, &host);
            record(&self.instance(), TYPE_SRV, own, TTL_HOST, &srv);
            let mut txt = Vec::new();
            for (key, value) in &self.txt {
                let value = crate::util::truncate_str(value, 250 - key.len());
                txt.push((key.len() + 1 + value.len()) as u8);
                txt.extend_from_slice(key.as_bytes());
                txt.push(b'=');
                txt.extend_from_slice(value.as_bytes());
            }
            record(&self.instance(), TYPE_TXT, own, TTL_SERVICE, &txt);
        }
        if wanted.address {
            record(&host, TYPE_A, own, TTL_HOST, &address);
        }
        let mut out = Vec::with_capacity(12 + questions.len() + records.len());
        out.extend_from_slice(id);
        out.extend_from_slice(&[0x84, 0, 0, 0]); // an authoritative response, no questions
        out.extend_from_slice(&count.to_be_bytes());
        out.extend_from_slice(&[0; 4]);
        out.extend_from_slice(questions);
        out.extend_from_slice(&records);
        out
    }
}

fn push_name(out: &mut Vec<u8>, labels: &[&str]) {
    for l in labels {
        out.push(l.len() as u8);
        out.extend_from_slice(l.as_bytes());
    }
    out.push(0);
}

fn name(labels: &[&str]) -> Vec<u8> {
    let mut out = Vec::new();
    push_name(&mut out, labels);
    out
}

/// The labels of the name at `at`, and where what follows it starts.
fn read_name(packet: &[u8], mut at: usize) -> Option<(Vec<&[u8]>, usize)> {
    let mut labels = Vec::new();
    let mut end = None;
    // each pointer must lead back, so this ends
    loop {
        let len = *packet.get(at)? as usize;
        match len >> 6 {
            0 if len == 0 => return Some((labels, end.unwrap_or(at + 1))),
            0 => {
                if labels.len() == MAX_LABELS {
                    return None;
                }
                labels.push(packet.get(at + 1..at + 1 + len)?);
                at += 1 + len;
            }
            3 => {
                let to = (len & 0x3F) << 8 | *packet.get(at + 1)? as usize;
                end = end.or(Some(at + 2));
                if to >= at {
                    return None;
                }
                at = to;
            }
            _ => return None,
        }
    }
}

fn same(labels: &[&[u8]], wanted: &[&str]) -> bool {
    labels.len() == wanted.len() && labels.iter().zip(wanted).all(|(a, b)| a.eq_ignore_ascii_case(b.as_bytes()))
}

#[cfg(test)]
mod tests {
    use super::*;

    const IP: [u8; 4] = [192, 168, 1, 7];

    fn service() -> Service {
        Service { host: host_name("Дом Hill 2!"), port: 5000, txt: alloc::vec![("node-name", "Дом Hill 2!".into())] }
    }

    fn query(id: u16, names: &[(&[&str], u16)]) -> Vec<u8> {
        let mut q = id.to_be_bytes().to_vec();
        q.extend_from_slice(&[0, 0, 0, names.len() as u8, 0, 0, 0, 0, 0, 0]);
        for (n, kind) in names {
            push_name(&mut q, n);
            q.extend_from_slice(&kind.to_be_bytes());
            q.extend_from_slice(&CLASS_IN.to_be_bytes());
        }
        q
    }

    /// The types of the records of an answer, read back by the rules they are written by.
    fn records(p: &[u8]) -> Vec<(u16, u16, Vec<u8>)> {
        let mut at = 12;
        for _ in 0..u16::from_be_bytes([p[4], p[5]]) {
            at = read_name(p, at).unwrap().1 + 4;
        }
        let mut out = Vec::new();
        for _ in 0..u16::from_be_bytes([p[6], p[7]]) {
            let (_, e) = read_name(p, at).unwrap();
            let len = u16::from_be_bytes([p[e + 8], p[e + 9]]) as usize;
            out.push((u16::from_be_bytes([p[e], p[e + 1]]), u16::from_be_bytes([p[e + 2], p[e + 3]]), p[e + 10..e + 10 + len].to_vec()));
            at = e + 10 + len;
        }
        assert_eq!(at, p.len());
        out
    }

    #[test]
    fn host_names() {
        assert_eq!(host_name("Дом Hill 2!"), "meshcore_Hill2");
        assert_eq!(host_name(&"a".repeat(100)).len(), 63);
    }

    #[test]
    fn a_browser_gets_everything_at_once() {
        let a = service().answer(&query(9, &[(&["_MeshCore", "_tcp", "local"], TYPE_PTR)]), false, IP).unwrap();
        assert_eq!(a[..6], [0, 0, 0x84, 0, 0, 0]);
        let r = records(&a);
        assert_eq!(r.iter().map(|r| r.0).collect::<Vec<_>>(), [TYPE_PTR, TYPE_SRV, TYPE_TXT, TYPE_A]);
        assert_eq!(r[0].2, name(&["meshcore_Hill2", "_meshcore", "_tcp", "local"]));
        assert_eq!(r[1].2[..6], [0, 0, 0, 0, 0x13, 0x88], "port 5000");
        assert_eq!(r[2].2[1..11], *b"node-name=");
        assert_eq!(r[3].2, IP);
        assert_eq!((r[0].1, r[3].1), (CLASS_IN, CLASS_IN | CACHE_FLUSH), "the PTR is shared");
        assert_eq!(records(&service().announcement(IP)), r);
    }

    #[test]
    fn single_questions() {
        let s = service();
        let ask = |n: &[&str], kind| s.answer(&query(1, &[(n, kind)]), false, IP).map(|a| records(&a).iter().map(|r| r.0).collect::<Vec<_>>());
        assert_eq!(ask(&["meshcore_hill2", "local"], TYPE_A), Some(alloc::vec![TYPE_A]));
        assert_eq!(ask(&SERVICES, TYPE_PTR), Some(alloc::vec![TYPE_PTR]));
        assert_eq!(ask(&["meshcore_Hill2", "_meshcore", "_tcp", "local"], TYPE_SRV), Some(alloc::vec![TYPE_SRV, TYPE_TXT, TYPE_A]));
        assert_eq!(ask(&["other", "local"], TYPE_A), None);
        assert_eq!(ask(&["meshcore_Hill2", "local"], 28), None, "no IPv6 address");
        assert_eq!(ask(&["_http", "_tcp", "local"], TYPE_PTR), None);
    }

    #[test]
    fn a_plain_resolver_gets_its_question_back() {
        let q = query(0x1234, &[(&["meshcore_Hill2", "local"], TYPE_A)]);
        let a = service().answer(&q, true, IP).unwrap();
        assert_eq!(a[..2], [0x12, 0x34]);
        assert_eq!(a[12..q.len()], q[12..]);
        assert_eq!(records(&a), [(TYPE_A, CLASS_IN, IP.to_vec())]);
    }

    #[test]
    fn broken_packets_are_ignored() {
        let s = service();
        let q = query(1, &[(&SERVICE, TYPE_PTR), (&SERVICE, TYPE_PTR)]);
        for n in 0..q.len() {
            s.answer(&q[..n], false, IP);
        }
        let mut response = q.clone();
        response[2] = 0x84;
        assert_eq!(s.answer(&response, false, IP), None);
        let mut endless = query(1, &[]);
        endless[5] = 1;
        endless.extend_from_slice(&[0xC0, 12, 0, 12, 0, 1]);
        assert_eq!(s.answer(&endless, false, IP), None, "a pointer to itself");
        // the second question's name as a pointer to the first's
        let mut q = query(1, &[(&["other", "local"], TYPE_A)]);
        q[5] = 2;
        q.extend_from_slice(&[9]);
        q.extend_from_slice(b"_meshcore");
        q.extend_from_slice(&[4]);
        q.extend_from_slice(b"_tcp");
        q.extend_from_slice(&[0xC0, 18, 0, 12, 0, 1]);
        assert!(s.answer(&q, false, IP).is_some());
    }
}
