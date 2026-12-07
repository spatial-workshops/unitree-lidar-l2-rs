//! Splits a byte stream (UDP datagrams or serial data) into validated L2 packets.

use crate::protocol::{self, LidarPacket, HEADER_MAGIC, HEADER_SIZE, MAX_PACKET_SIZE, TAIL_MAGIC, TAIL_SIZE};

/// A datagram normally carries exactly one packet, but the framer copes with several
/// packets per datagram, packets split across reads and garbage between packets.
#[derive(Debug, Default)]
pub struct PacketFramer {
    pub crc_errors: usize,
    pub dropped_bytes: usize,
    buffer: Vec<u8>,
    start: usize,
}

impl PacketFramer {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn reset(&mut self) {
        self.buffer.clear();
        self.start = 0;
    }

    /// Appends bytes and returns every complete packet now available.
    pub fn feed(&mut self, bytes: &[u8]) -> Vec<LidarPacket> {
        let mut packets = Vec::new();
        self.feed_with(bytes, |p| packets.push(p));
        packets
    }

    /// Like [`feed`](Self::feed), but hands each packet to `sink` instead of collecting them.
    pub fn feed_with(&mut self, bytes: &[u8], mut sink: impl FnMut(LidarPacket)) {
        self.buffer.extend_from_slice(bytes);

        while self.buffer.len() - self.start >= HEADER_SIZE {
            let s = self.start;
            // Find the header magic.
            if self.buffer[s..s + 4] != HEADER_MAGIC {
                self.start += 1;
                self.dropped_bytes += 1;
                continue;
            }

            let packet_type = self.read_u32(s + 4);
            let size = self.read_u32(s + 8) as usize;
            if !(HEADER_SIZE + TAIL_SIZE..=MAX_PACKET_SIZE).contains(&size) {
                self.start += 1;
                self.dropped_bytes += 1;
                continue;
            }
            if self.buffer.len() - s < size {
                break; // wait for more bytes
            }

            let end = s + size;
            let tail_ok = self.buffer[end - 2..end] == TAIL_MAGIC;
            let payload = &self.buffer[s + HEADER_SIZE..end - TAIL_SIZE];
            let crc_ok = protocol::crc32(payload) == self.read_u32(end - TAIL_SIZE);

            if !(tail_ok && crc_ok) {
                if tail_ok {
                    self.crc_errors += 1;
                }
                self.start += 1;
                self.dropped_bytes += 1;
                continue;
            }

            sink(LidarPacket::decode(packet_type, &self.buffer[s..end]));
            self.start = end;
        }

        // Compact the buffer.
        if self.start > 0 {
            self.buffer.drain(..self.start);
            self.start = 0;
        }
        if self.buffer.len() > 4 * MAX_PACKET_SIZE {
            // Never grow without bound.
            self.dropped_bytes += self.buffer.len();
            self.buffer.clear();
        }
    }

    fn read_u32(&self, o: usize) -> u32 {
        u32::from_le_bytes([self.buffer[o], self.buffer[o + 1], self.buffer[o + 2], self.buffer[o + 3]])
    }
}
