//! The companion on the Wi-Fi under its name (`meshcore_<name>.local`, service `_meshcore._tcp`),
//! for apps to find it: the socket of [`meshcore::mdns`].

use alloc::vec;

use embassy_futures::select::select;
use embassy_net::udp::{PacketMetadata, UdpSocket};
use embassy_net::{IpAddress, IpEndpoint, Ipv4Address, Stack};
use embassy_time::Timer;
use log::warn;
use meshcore::mdns::{GROUP, PORT, Service};

#[embassy_executor::task]
pub async fn task(stack: Stack<'static>, service: Service) {
    let group = Ipv4Address::from(GROUP);
    if let Err(e) = stack.join_multicast_group(group) {
        warn!("mDNS: {e:?}");
        return;
    }
    let everyone = IpEndpoint::new(IpAddress::Ipv4(group), PORT);
    let (mut rx_meta, mut tx_meta) = ([PacketMetadata::EMPTY; 4], [PacketMetadata::EMPTY; 2]);
    let (mut rx, mut tx, mut buf) = (vec![0u8; 1536], vec![0u8; 1024], vec![0u8; 1024]);
    let mut socket = UdpSocket::new(stack, &mut rx_meta, &mut rx, &mut tx_meta, &mut tx);
    socket.set_hop_limit(Some(255));
    if let Err(e) = socket.bind(PORT) {
        warn!("mDNS: {e:?}");
        return;
    }
    loop {
        stack.wait_config_up().await;
        let Some(address) = stack.config_v4().map(|c| c.address.address().octets()) else {
            continue;
        };
        let serve = async {
            // twice, a second apart (RFC 6762, 8.3)
            for _ in 0..2 {
                let _ = socket.send_to(&service.announcement(address), everyone).await;
                Timer::after_secs(1).await;
            }
            loop {
                // a packet too long for the buffer is dropped
                let Ok((n, from)) = socket.recv_from(&mut buf).await else {
                    continue;
                };
                let legacy = from.endpoint.port != PORT;
                if let Some(answer) = service.answer(&buf[..n], legacy, address) {
                    let to = if legacy { from.endpoint } else { everyone };
                    let _ = socket.send_to(&answer, to).await;
                }
            }
        };
        select(serve, stack.wait_config_down()).await;
    }
}
