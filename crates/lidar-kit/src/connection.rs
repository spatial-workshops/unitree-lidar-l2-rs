//! UDP link to an L2 in Ethernet mode.

use crate::framer::PacketFramer;
use crate::protocol::{self, LidarPacket};
use socket2::{Domain, Protocol, Socket, Type};
use std::net::{Ipv4Addr, SocketAddr, SocketAddrV4, UdpSocket};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::Duration;

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ConnectionConfig {
    /// IP address of the lidar (factory default 192.168.1.62).
    pub lidar_ip: String,
    /// UDP port the lidar listens on for commands (factory default 6101).
    pub lidar_port: u16,
    /// UDP port on this computer that the lidar streams to (factory default 6201).
    pub local_port: u16,
    /// Local address to bind. "0.0.0.0" accepts data on any interface; the lidar itself
    /// sends to 192.168.1.2 by default, so your Ethernet adapter must have that address.
    pub bind_address: String,
}

impl Default for ConnectionConfig {
    fn default() -> Self {
        Self {
            lidar_ip: protocol::DEFAULT_LIDAR_IP.into(),
            lidar_port: protocol::DEFAULT_LIDAR_PORT,
            local_port: protocol::DEFAULT_HOST_PORT,
            bind_address: "0.0.0.0".into(),
        }
    }
}

#[derive(Debug, thiserror::Error)]
pub enum ConnectionError {
    #[error("Invalid IP address: {0}")]
    InvalidAddress(String),
    #[error("Socket error: {0}")]
    Socket(String),
}

/// Called on the receive thread for every validated packet.
pub type PacketHandler = Arc<dyn Fn(LidarPacket) + Send + Sync>;
/// Called on the receive thread with every raw datagram (for statistics and recording).
pub type DatagramHandler = Arc<dyn Fn(&[u8]) + Send + Sync>;

/// UDP link to an L2 in Ethernet mode. Packets are delivered on a private background
/// thread through the handler passed to [`start`](Self::start).
pub struct LidarUdpConnection {
    config: ConnectionConfig,
    socket: Mutex<Option<Arc<UdpSocket>>>,
    lidar_address: Mutex<Option<SocketAddr>>,
    running: Arc<AtomicBool>,
    thread: Mutex<Option<JoinHandle<()>>>,
}

impl LidarUdpConnection {
    pub fn new(config: ConnectionConfig) -> Self {
        Self {
            config,
            socket: Mutex::new(None),
            lidar_address: Mutex::new(None),
            running: Arc::new(AtomicBool::new(false)),
            thread: Mutex::new(None),
        }
    }

    pub fn config(&self) -> &ConnectionConfig {
        &self.config
    }

    pub fn is_running(&self) -> bool {
        self.running.load(Ordering::SeqCst)
    }

    /// Opens and binds the UDP socket and starts receiving.
    pub fn start(&self, on_packet: PacketHandler, on_datagram: Option<DatagramHandler>) -> Result<(), ConnectionError> {
        if self.is_running() {
            return Ok(());
        }
        let lidar_ip: Ipv4Addr = parse_ip(&self.config.lidar_ip)?;
        let bind_ip: Ipv4Addr = parse_ip(&self.config.bind_address)?;
        let lidar = SocketAddr::V4(SocketAddrV4::new(lidar_ip, self.config.lidar_port));
        let local = SocketAddr::V4(SocketAddrV4::new(bind_ip, self.config.local_port));

        let sock = Socket::new(Domain::IPV4, Type::DGRAM, Some(Protocol::UDP))
            .map_err(|e| ConnectionError::Socket(e.to_string()))?;
        let _ = sock.set_reuse_address(true);
        // Allows a quick reconnect while the previous socket is still winding down.
        #[cfg(all(unix, not(any(target_os = "solaris", target_os = "illumos"))))]
        let _ = sock.set_reuse_port(true);
        // The lidar streams ~1 MB/s; give the kernel room to absorb UI hiccups.
        let _ = sock.set_recv_buffer_size(8 * 1024 * 1024);
        // Wake up periodically so stop() is honoured promptly.
        let _ = sock.set_read_timeout(Some(Duration::from_millis(200)));
        sock.bind(&local.into())
            .map_err(|e| ConnectionError::Socket(format!("cannot bind UDP port {}: {e}", self.config.local_port)))?;
        let socket: Arc<UdpSocket> = Arc::new(sock.into());

        *self.socket.lock().unwrap() = Some(socket.clone());
        *self.lidar_address.lock().unwrap() = Some(lidar);
        self.running.store(true, Ordering::SeqCst);

        let running = self.running.clone();
        let handle = std::thread::Builder::new()
            .name("L2 UDP receive".into())
            .spawn(move || receive_loop(socket, running, on_packet, on_datagram))
            .map_err(|e| ConnectionError::Socket(e.to_string()))?;
        *self.thread.lock().unwrap() = Some(handle);
        Ok(())
    }

    /// Stops the receive thread and closes the socket.
    pub fn stop(&self) {
        self.running.store(false, Ordering::SeqCst);
        if let Some(handle) = self.thread.lock().unwrap().take() {
            let _ = handle.join();
        }
        *self.socket.lock().unwrap() = None;
    }

    /// Sends a raw packet to the lidar's command port.
    pub fn send(&self, data: &[u8]) -> bool {
        let socket = self.socket.lock().unwrap().clone();
        let address = *self.lidar_address.lock().unwrap();
        match (socket, address) {
            (Some(s), Some(a)) => s.send_to(data, a).map(|n| n == data.len()).unwrap_or(false),
            _ => false,
        }
    }

    pub fn start_rotation(&self) -> bool {
        self.send(&protocol::start_rotation_packet())
    }
    pub fn stop_rotation(&self) -> bool {
        self.send(&protocol::stop_rotation_packet())
    }
    pub fn request_version(&self) -> bool {
        self.send(&protocol::version_request_packet())
    }
    /// Writes the work mode and then resets the lidar so it takes effect (as Unitree's
    /// examples do). Blocks for about 1 s between the two. The lidar restarts and data
    /// pauses for a few seconds.
    pub fn set_work_mode(&self, mode: protocol::WorkMode) -> bool {
        let mut serial_free = mode;
        serial_free.0 &= !protocol::WorkMode::SERIAL;
        let ok = self.send(&protocol::work_mode_packet(serial_free));
        std::thread::sleep(std::time::Duration::from_millis(1000));
        ok && self.send(&protocol::reset_packet())
    }
}

impl Drop for LidarUdpConnection {
    fn drop(&mut self) {
        self.stop();
    }
}

fn parse_ip(s: &str) -> Result<Ipv4Addr, ConnectionError> {
    s.trim().parse().map_err(|_| ConnectionError::InvalidAddress(s.to_string()))
}

fn receive_loop(
    socket: Arc<UdpSocket>,
    running: Arc<AtomicBool>,
    on_packet: PacketHandler,
    on_datagram: Option<DatagramHandler>,
) {
    let mut framer = PacketFramer::new();
    let mut buffer = vec![0u8; 65_536];
    while running.load(Ordering::SeqCst) {
        let n = match socket.recv(&mut buffer) {
            Ok(n) if n > 0 => n,
            _ => continue, // timeout or transient error
        };
        if let Some(cb) = &on_datagram {
            cb(&buffer[..n]);
        }
        // UDP preserves datagram boundaries; a packet never spans datagrams, so a fresh
        // framer state per datagram keeps one bad datagram from affecting the next.
        framer.reset();
        framer.feed_with(&buffer[..n], |p| on_packet(p));
    }
}
