use crate::Result;
use std::{fmt::Write, fs::File, io::Read, path::Path};

pub const MAX_LEN: usize = 126_976;
pub const CHUNK: usize = 256;

fn preflight(data: &[u8]) -> Result<()> {
    if data.is_empty() || data.len() > MAX_LEN { return Err("invalid HCD size".into()); }
    let mut off = 0;
    while off < data.len() {
        let record = &data[off..];
        if record.len() < 3 { return Err(format!("truncated HCD header at {off}").into()); }
        let op = u16::from_le_bytes([record[0], record[1]]);
        let len = usize::from(record[2]);
        if len < 4 || record.len() < 3 + len {
            return Err(format!("invalid HCD record length at {off}").into());
        }
        let addr = u32::from_le_bytes(record[3..7].try_into()?);
        let data_len = len - 4;
        match op {
            0xfc4c if (1..=249).contains(&data_len) => {
                let end = addr.checked_add(data_len as u32 - 1).ok_or("HCD write address overflow")?;
                if !(addr >= 0x000d0000 && end <= 0x000dffff || addr >= 0x00200000 && end <= 0x00246fff) {
                    return Err(format!("HCD write outside RAM at {off}: {addr:#010x}..{end:#010x}").into());
                }
            }
            0xfc4e if data_len == 0 && matches!(addr, 0xffffffff | 0x002404f0) => {
                if off == 0 || record.len() != 7 { return Err("expected writes then one final HCD launch".into()); }
                return Ok(());
            }
            _ => return Err(format!("invalid HCD record {op:#06x} at {off}").into()),
        }
        off += 3 + len;
    }
    Err("missing HCD launch".into())
}

fn crc32(data: &[u8]) -> u32 {
    let mut crc = u32::MAX;
    for &byte in data {
        crc ^= u32::from(byte);
        for _ in 0..8 {
            crc = (crc >> 1) ^ if crc & 1 == 0 { 0 } else { 0xedb88320 };
        }
    }
    !crc
}

fn sha256(data: &[u8]) -> [u8; 32] {
    const K: [u32; 64] = [
        0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
        0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
        0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
        0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
        0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
        0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
        0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
        0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
    ];
    let mut state: [u32; 8] = [
        0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19,
    ];
    let (blocks, rem) = data.as_chunks::<64>();
    let mut padding = [0; 128];
    let n = if rem.len() < 56 { 64 } else { 128 };
    padding[..rem.len()].copy_from_slice(rem);
    padding[rem.len()] = 0x80;
    padding[n - 8..n].copy_from_slice(&(data.len() as u64 * 8).to_be_bytes());
    for block in blocks.iter().chain(padding[..n].as_chunks::<64>().0) {
        let mut w = [0u32; 64];
        for (word, bytes) in w.iter_mut().zip(block.as_chunks::<4>().0) {
            *word = u32::from_be_bytes(*bytes);
        }
        for i in 16..64 {
            let x = w[i - 15];
            let y = w[i - 2];
            let s0 = x.rotate_right(7) ^ x.rotate_right(18) ^ (x >> 3);
            let s1 = y.rotate_right(17) ^ y.rotate_right(19) ^ (y >> 10);
            w[i] = w[i - 16].wrapping_add(s0).wrapping_add(w[i - 7]).wrapping_add(s1);
        }
        let [mut a, mut b, mut c, mut d, mut e, mut f, mut g, mut h] = state;
        for i in 0..64 {
            let s1 = e.rotate_right(6) ^ e.rotate_right(11) ^ e.rotate_right(25);
            let ch = (e & f) ^ (!e & g);
            let t1 = h.wrapping_add(s1).wrapping_add(ch).wrapping_add(K[i]).wrapping_add(w[i]);
            let s0 = a.rotate_right(2) ^ a.rotate_right(13) ^ a.rotate_right(22);
            let t2 = s0.wrapping_add((a & b) ^ (a & c) ^ (b & c));
            [a, b, c, d, e, f, g, h] = [t1.wrapping_add(t2), a, b, c, d.wrapping_add(t1), e, f, g];
        }
        for (word, v) in state.iter_mut().zip([a, b, c, d, e, f, g, h]) {
            *word = word.wrapping_add(v);
        }
    }
    state.map(u32::to_be_bytes).as_flattened().try_into().unwrap()
}

fn hex(data: &[u8]) -> String {
    let mut out = String::with_capacity(data.len() * 2);
    for byte in data { write!(out, "{byte:02x}").unwrap(); }
    out
}

pub struct Image {
    data: Vec<u8>,
    crc: u32,
    sha: String,
}

impl Image {
    pub fn read(path: &Path) -> Result<Self> {
        let mut data = Vec::new();
        File::open(path)?.take(MAX_LEN as u64 + 1).read_to_end(&mut data)?;
        Self::new(data)
    }

    fn new(data: Vec<u8>) -> Result<Self> {
        preflight(&data)?;
        Ok(Self { crc: crc32(&data), sha: hex(&sha256(&data)), data })
    }

    pub fn describe(&self) {
        println!("HCD preflight OK len={} crc32={:08x} sha256={}", self.data.len(), self.crc, self.sha);
    }

    pub fn upload(&self, mut command: impl FnMut(&str) -> Result<String>) -> Result<()> {
        let len = self.data.len();
        let begin = format!("bt load-hcd begin {len} {:08x} {} 2", self.crc, self.sha);
        ack(&command(&begin)?)?;
        for (i, chunk) in self.data.chunks(CHUNK).enumerate() {
            let off = i * CHUNK;
            let cmd = format!("bt load-hcd chunk {off} {}", hex(chunk));
            if let Err(e) = command(&cmd).and_then(|s| ack(&s)) {
                let _ = command("bt load-hcd abort");
                return Err(format!("HCD upload at {off}: {e}").into());
            }
            eprint!("\rHCD {}/{len} bytes", off + chunk.len());
        }
        eprintln!();
        let reply = command("bt load-hcd commit").map_err(|e| {
            let msg = e.to_string();
            if msg.contains(": ERR") {
                format!("HCD commit rejected: {msg}")
            } else {
                format!("HCD commit outcome unknown (prior store was already erased): {msg}")
            }
        })?;
        ack(&reply)?;
        println!("{}", crate::mask(&reply));
        Ok(())
    }
}

pub fn ack(reply: &str) -> Result<()> {
    let mut parts = reply.split_ascii_whitespace();
    if !matches!(parts.next(), Some("OK" | "ACK")) {
        return Err(format!("unexpected HCD reply: {reply}").into());
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn record(op: u16, addr: u32, n: usize) -> Vec<u8> {
        let mut bytes = op.to_le_bytes().to_vec();
        bytes.push((n + 4) as u8);
        bytes.extend(addr.to_le_bytes());
        bytes.resize(n + 7, 0x55);
        bytes
    }

    fn image(addr: u32, n: usize) -> Vec<u8> {
        [record(0xfc4c, addr, n), record(0xfc4e, u32::MAX, 0)].concat()
    }

    #[test]
    fn digests() {
        assert_eq!(crc32(b"123456789"), 0xcbf43926);
        assert_eq!(hex(&sha256(b"abc")), "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
        assert_eq!(hex(&sha256(b"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq")),
            "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");
    }

    #[test]
    fn ram_windows() {
        for base in [0x000d0000, 0x00200000] {
            preflight(&image(base, 249)).unwrap();
            assert!(preflight(&image(base, 250)).is_err());
            assert!(preflight(&image(base, 0)).is_err());
            assert!(preflight(&image(base - 1, 2)).is_err());
        }
        for end in [0x000dffff, 0x00246fff] {
            preflight(&image(end, 1)).unwrap();
            assert!(preflight(&image(end, 2)).is_err());
            assert!(preflight(&image(end + 1, 1)).is_err());
        }
        for addr in [0xff000000, 0xfffffffe, 0x00000000] {
            assert!(preflight(&image(addr, 4)).is_err());
        }
    }

    #[test]
    fn record_policy() {
        let mut good = image(0x00200000, 16);
        for n in 0..good.len() { assert!(preflight(&good[..n]).is_err()); }
        for op in [0xfc2eu16, 0xfccc, 0xffce, 0x1234] {
            let mut bad = good.clone();
            bad[..2].copy_from_slice(&op.to_le_bytes());
            assert!(preflight(&bad).is_err());
        }
        let write = record(0xfc4c, 0x000d0000, 1);
        let launch = record(0xfc4e, 0x002404f0, 0);
        preflight(&[write.clone(), launch.clone()].concat()).unwrap();
        for bad in [
            [write.clone(), record(0xfc4e, 0x12345678, 0)].concat(),
            [write.clone(), record(0xfc4e, u32::MAX, 1)].concat(),
            [good.clone(), write].concat(), [good.clone(), launch.clone()].concat(), launch,
        ] {
            assert!(preflight(&bad).is_err());
        }
        good.push(0);
        assert!(preflight(&good).is_err());
    }

    #[test]
    fn store_limit() {
        let writes = record(0xfc4c, 0x00200000, 249).repeat(MAX_LEN / CHUNK - 1);
        let mut data = [writes, image(0x000d0000, 242)].concat();
        assert_eq!(data.len(), MAX_LEN);
        preflight(&data).unwrap();
        data.splice(..0, record(0xfc4c, 0x000d0000, 1));
        assert!(preflight(&data).is_err());
    }

    #[test]
    fn upload_sequence() {
        let img = Image::new(image(0x00200000, 249)).unwrap();
        let mut sent = vec![];
        img.upload(|cmd| {
            crate::cdc::validate(cmd)?;
            sent.push(cmd.to_owned());
            Ok("OK".to_owned())
        }).unwrap();
        assert_eq!(sent.len(), 4);
        assert!(sent[0].starts_with("bt load-hcd begin 263 "));
        assert_eq!(sent[1], format!("bt load-hcd chunk 0 {}", hex(&img.data[..256])));
        assert_eq!(sent[2], "bt load-hcd chunk 256 4efc04ffffffff");
        assert_eq!(sent[3], "bt load-hcd commit");
        sent.clear();
        assert!(img.upload(|cmd| {
            sent.push(cmd.to_owned());
            Ok(if sent.len() == 2 { "BT state=OFF" } else { "OK" }.to_owned())
        }).is_err());
        assert_eq!(sent.len(), 3);
        assert_eq!(sent[2], "bt load-hcd abort");
        assert!(ack("OKAY").is_err());
    }
}
