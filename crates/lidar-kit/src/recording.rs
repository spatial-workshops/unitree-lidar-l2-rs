//! Raw packet recordings (`.l2raw`): every UDP datagram from the lidar with its arrival time,
//! so a session can be replayed exactly (`l2sim --replay`) or reprocessed offline
//! (`l2replay`), e.g. to compare odometry settings on real data.
//!
//! Format: the 8-byte magic `L2RAW\0\0\x01`, then records of
//! `f64 seconds since start (LE) | u32 length (LE) | datagram bytes`.

use std::fs::File;
use std::io::{self, BufReader, BufWriter, Read, Write};
use std::path::Path;
use std::time::Instant;

pub const MAGIC: [u8; 8] = *b"L2RAW\0\0\x01";

pub struct RawRecorder {
    out: BufWriter<File>,
    start: Instant,
    bytes: u64,
    datagrams: u64,
}

impl RawRecorder {
    pub fn create(path: &Path) -> io::Result<RawRecorder> {
        let mut out = BufWriter::with_capacity(1 << 20, File::create(path)?);
        out.write_all(&MAGIC)?;
        Ok(RawRecorder { out, start: Instant::now(), bytes: 8, datagrams: 0 })
    }

    pub fn write(&mut self, datagram: &[u8]) -> io::Result<()> {
        self.write_at(self.start.elapsed().as_secs_f64(), datagram)
    }

    /// Writes a datagram with an explicit time (for synthetic recordings).
    pub fn write_at(&mut self, t: f64, datagram: &[u8]) -> io::Result<()> {
        self.out.write_all(&t.to_le_bytes())?;
        self.out.write_all(&(datagram.len() as u32).to_le_bytes())?;
        self.out.write_all(datagram)?;
        self.bytes += 12 + datagram.len() as u64;
        self.datagrams += 1;
        Ok(())
    }

    pub fn elapsed(&self) -> f64 {
        self.start.elapsed().as_secs_f64()
    }
    pub fn bytes(&self) -> u64 {
        self.bytes
    }
    pub fn datagrams(&self) -> u64 {
        self.datagrams
    }

    pub fn finish(mut self) -> io::Result<()> {
        self.out.flush()
    }
}

/// Reads a whole recording: (seconds since start, datagram) pairs. A truncated final record
/// (e.g. the app was killed mid-write) is ignored.
pub fn read_recording(path: &Path) -> io::Result<Vec<(f64, Vec<u8>)>> {
    let mut input = BufReader::with_capacity(1 << 20, File::open(path)?);
    let mut magic = [0u8; 8];
    input.read_exact(&mut magic)?;
    if magic != MAGIC {
        return Err(io::Error::new(io::ErrorKind::InvalidData, "not an L2 raw recording (.l2raw)"));
    }
    let mut records = Vec::new();
    let mut head = [0u8; 12];
    loop {
        match input.read_exact(&mut head) {
            Ok(()) => {}
            Err(e) if e.kind() == io::ErrorKind::UnexpectedEof => break,
            Err(e) => return Err(e),
        }
        let t = f64::from_le_bytes(head[..8].try_into().unwrap());
        let len = u32::from_le_bytes(head[8..].try_into().unwrap()) as usize;
        if len > 1 << 16 {
            return Err(io::Error::new(io::ErrorKind::InvalidData, "corrupt recording"));
        }
        let mut data = vec![0u8; len];
        match input.read_exact(&mut data) {
            Ok(()) => records.push((t, data)),
            Err(e) if e.kind() == io::ErrorKind::UnexpectedEof => break,
            Err(e) => return Err(e),
        }
    }
    Ok(records)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_trip() {
        let path = std::env::temp_dir().join(format!("l2raw-test-{}.l2raw", std::process::id()));
        let mut rec = RawRecorder::create(&path).unwrap();
        rec.write(&[1, 2, 3]).unwrap();
        rec.write(&[4; 1044]).unwrap();
        rec.finish().unwrap();
        let back = read_recording(&path).unwrap();
        std::fs::remove_file(&path).ok();
        assert_eq!(back.len(), 2);
        assert_eq!(back[0].1, vec![1, 2, 3]);
        assert_eq!(back[1].1.len(), 1044);
        assert!(back[1].0 >= back[0].0);
    }
}
