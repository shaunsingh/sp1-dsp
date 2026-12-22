use crate::Result;
use crate::cfg::{ClassHMode, Config, GainMode};
use crate::peq::{Band, COUNT, Kind, Profile};
use hidapi::{HidApi, HidDevice};
use serde::Serialize;

const ID: u8 = 0x4b;
const READ: u8 = 0x80;
const WRITE: u8 = 1;
const PEQ: u8 = 9;
const VERSION: u8 = 12;
const DEFAULT: u8 = 101;
const TEMP: [u8; 8] = [WRITE, 10, 4, 0, 0, 255, 255, 0];
type Wire = [u8; 64];

fn report(payload: &[u8]) -> Wire {
    let mut wire = [0; 64];
    wire[0] = ID;
    wire[1..=payload.len()].copy_from_slice(payload);
    wire
}

fn response(wire: &[u8], command: u8) -> Result<&[u8]> {
    if wire.len() != 64 || !wire.starts_with(&[ID, READ, command]) {
        return Err(format!("invalid HID reply to command {command:#04x} ({} bytes)", wire.len()).into());
    }
    Ok(&wire[1..])
}

fn slot_id(slot: u8) -> u8 {
    if slot == 0 { DEFAULT } else { slot + 1 }
}

fn slot_index(id: u8) -> Result<u8> {
    match id {
        DEFAULT | 0 => Ok(0),
        1..=4 => Ok(id - 1),
        _ => Err(format!("unknown wire slot {id}").into()),
    }
}

#[derive(Debug, PartialEq, Eq, Clone, Copy)]
pub enum Flash {
    Persist,
    Disable,
    Enable(u8),
}

impl Flash {
    fn payload(self) -> Vec<u8> {
        match self {
            Self::Persist => vec![1,1,1,0],
            Self::Disable => vec![1,1,0,0,0],
            Self::Enable(slot) => vec![1,1,1,slot,0],
        }
    }

    fn wire(self) -> Wire { report(&self.payload()) }
}

pub fn decode_flash_eq(data: &[u8]) -> Result<Flash> {
    match data {
        [1,1,1,0] => Ok(Flash::Persist),
        [1,1,1,0,rest @ ..] if data.len() == 63 && rest.iter().all(|&v| v == 0) => Ok(Flash::Persist),
        [1,1,flag,slot,0,rest @ ..] if matches!(data.len(), 5 | 63) && rest.iter().all(|&v| v == 0) => match (flag,slot) {
            (0,0) => Ok(Flash::Disable),
            (1,1..=255) => Ok(Flash::Enable(*slot)),
            _ => Err("invalid flash flag or slot".into()),
        },
        _ => Err("invalid flash packet".into()),
    }
}

#[derive(Clone, Copy)]
pub enum Register { Mic, Preamp, Filter, Balance(u8), Gain, Work }

impl Register {
    fn command(self) -> u8 {
        match self {
            Self::Mic => 2, Self::Preamp => 3, Self::Filter => 0x11, Self::Balance(_) => 0x16,
            Self::Gain => 0x19, Self::Work => 0x1d,
        }
    }

    fn read(self) -> Wire {
        let mut wire = report(&[READ, self.command(), 0]);
        if let Self::Balance(ch) = self { wire[4] = ch; }
        wire
    }

    pub fn write(self, value: u8) -> Wire {
        let cmd = self.command();
        match self {
            Self::Mic | Self::Preamp => report(&[WRITE,cmd,2,0,value]),
            Self::Balance(ch) => report(&[WRITE,cmd,2,ch,0,value]),
            Self::Filter | Self::Gain | Self::Work => report(&[WRITE,cmd,1,value]),
        }
    }

    fn decode(self, data: &[u8]) -> Result<u8> {
        match (self, data) {
            (Self::Mic | Self::Preamp, [READ,cmd,2,0,v,..]) if *cmd == self.command() => Ok(*v),
            (Self::Balance(ch), [READ,0x16,2,c,0,v,..]) if *c == ch => Ok(*v),
            (Self::Filter | Self::Gain | Self::Work, [READ,cmd,1,v,..]) if *cmd == self.command() => Ok(*v),
            _ => Err(format!("bad register reply for {:#04x}", self.command()).into()),
        }
    }
}

fn read_band(index: u8) -> Wire { report(&[READ,PEQ,0,0,index,0]) }

#[derive(PartialEq, Debug)]
struct Packet {
    index: u8,
    slot: u8,
    q30: [i32; 5],
    band: Band,
}

impl Packet {
    fn new(index: u8, slot: u8, band: Band) -> Self {
        let q30 = if band.kind == Kind::Bypass { [0; 5] } else {
            // fw rounds the normalized bq to f32 before saturating q2.30
            band.design().0.map(|v| (f64::from(v as f32) * 1073741824.0).round() as i32)
        };
        Self { index, slot, q30, band }
    }

    fn encode(&self) -> [u8; 37] {
        let mut data = [0; 37];
        data[..5].copy_from_slice(&[WRITE, PEQ, 0x18, 0, self.index]);
        for (chunk, value) in data[7..27].as_chunks_mut::<4>().0.iter_mut().zip(self.q30) {
            *chunk = value.to_le_bytes();
        }
        if self.band.kind != Kind::Bypass {
            // 102/256 falls just below the hw limit of 0.4
            let q = (self.band.q * 256.0).round().max(103.0) as u16;
            let gain = (self.band.gain_db * 256.0).round() as i16;
            data[27..29].copy_from_slice(&self.band.freq_hz.to_le_bytes());
            data[29..31].copy_from_slice(&q.to_le_bytes());
            data[31..33].copy_from_slice(&gain.to_le_bytes());
        }
        data[33] = match self.band.kind {
            Kind::Lsq => 1,
            Kind::Pk | Kind::Bypass => 2,
            Kind::Hsq => 3,
            Kind::Lp => 4,
            Kind::Hp => 5,
        };
        data[35] = self.slot;
        data
    }

    fn decode(data: &[u8]) -> Result<Self> {
        if data.len() < 37 || !matches!(data[0], READ | WRITE) || data[1..4] != [PEQ,0x18,0]
            || data[4] as usize >= COUNT || data[5..7] != [0,0] || data[34] != 0 || data[36] != 0 {
            return Err("bad PEQ packet".into());
        }
        let mut q30 = [0; 5];
        for (value, chunk) in q30.iter_mut().zip(data[7..27].as_chunks::<4>().0) {
            *value = i32::from_le_bytes(*chunk);
        }
        let freq = u16::from_le_bytes([data[27],data[28]]);
        let q = u16::from_le_bytes([data[29],data[30]]);
        let gain = i16::from_le_bytes([data[31],data[32]]);
        let band = if matches!(freq, 0 | 65535) || q == 0 {
            Band::default()
        } else {
            let kind = match data[33] {
                1 => Kind::Lsq, 2 => Kind::Pk, 3 => Kind::Hsq, 4 => Kind::Lp, 5 => Kind::Hp,
                value => return Err(format!("bad filter type {value}").into()),
            };
            Band::new(kind, freq, gain as f64 / 256.0, q as f64 / 256.0)
        };
        Ok(Self { index: data[4], slot: data[35], q30, band })
    }
}

fn profile_writes(slot: u8, p: &Profile) -> Vec<Wire> {
    let mut tx = Vec::new();
    for i in 0..COUNT {
        let band = p.bands.get(i).copied().unwrap_or_default();
        tx.push(report(&Packet::new(i as u8, slot, band).encode()));
    }
    tx.push(Register::Preamp.write(p.preamp_db as u8));
    tx.push(report(&TEMP));
    tx
}

pub fn writes(cfg: &Config) -> Vec<Wire> {
    let mut tx = Vec::new();
    for slot in 0..4 {
        if let Some(p) = cfg.slots.get(&slot.to_string()) {
            let id = slot_id(slot);
            tx.push(Flash::Enable(id).wire());
            tx.extend(profile_writes(id, p));
            tx.push(Flash::Persist.wire());
        }
    }
    tx.push(Register::Gain.write(u8::from(cfg.gain == GainMode::High)));
    tx.push(Register::Work.write(u8::from(cfg.class_h == ClassHMode::Fixed)));
    tx.push(Flash::Enable(slot_id(cfg.slot)).wire());
    if cfg.bypass { tx.push(Flash::Disable.wire()); }
    tx
}

#[derive(Serialize)]
#[serde(rename_all = "kebab-case")]
pub struct Snapshot {
    pub slot: u8,
    pub profile: Profile,
    pub version: String,
    pub dac_filter: u8,
    pub balance: [u8; 2],
    pub gain: u8,
    pub class_h: u8,
    pub mic_gain: i8,
}

fn version(data: &[u8]) -> Result<String> {
    match data {
        [READ, VERSION, n, text @ ..] if *n > 0 && *n as usize <= text.len() => Ok(std::str::from_utf8(&text[..*n as usize])?.to_owned()),
        _ => Err("bad version reply".into()),
    }
}

pub struct Device(HidDevice);

impl Device {
    pub fn find() -> Result<Option<Self>> {
        let api = HidApi::new()?;
        let mut matches = api.device_list().filter(|d| d.vendor_id() == 0x3302 && d.product_id() == 0x43cc && d.usage_page() >= 0xff00);
        let Some(info) = matches.next() else { return Ok(None); };
        if matches.next().is_some() { return Err("multiple WalkPlay HID interfaces found".into()); }
        Ok(Some(Self(info.open_device(&api)?)))
    }

    pub fn open() -> Result<Self> {
        Self::find()?.ok_or_else(|| "no WalkPlay HID interface (3302:43cc)".into())
    }

    pub fn send(&self, wire: &Wire) -> Result<()> {
        if self.0.write(wire)? != wire.len() { return Err("short HID write".into()); }
        Ok(())
    }

    fn query(&self, request: &Wire) -> Result<[u8; 63]> {
        self.send(request)?;
        let mut rx = [0;64];
        let n = self.0.read_timeout(&mut rx, 1500)?;
        if n == 0 { return Err(format!("timeout reading HID command {:#04x}", request[2]).into()); }
        Ok(response(&rx[..n], request[2])?.try_into()?)
    }

    fn get(&self, reg: Register) -> Result<u8> { reg.decode(&self.query(&reg.read())?) }

    fn active(&self) -> Result<u8> {
        let data = self.query(&report(&[READ,PEQ,0]))?;
        slot_index(data[35])
    }

    fn select(&self, slot: u8) -> Result<()> {
        self.send(&Flash::Enable(slot_id(slot)).wire())
    }

    pub fn bypass(&self, on: bool) -> Result<()> {
        if on { self.send(&Flash::Disable.wire()) } else { self.select(self.active()?) }
    }

    fn profile(&self, slot: u8) -> Result<Profile> {
        let mut bands = Vec::with_capacity(COUNT);
        for index in 0..COUNT as u8 {
            let packet = Packet::decode(&self.query(&read_band(index))?)?;
            if packet.index != index || slot_index(packet.slot)? != slot {
                return Err(format!("unexpected HID slot/band while reading {slot}/{index}").into());
            }
            bands.push(packet.band);
        }
        Ok(Profile { bands, preamp_db: self.get(Register::Preamp)? as i8 })
    }

    pub fn pull(&self, requested: Option<u8>) -> Result<Snapshot> {
        let original = self.active()?;
        let slot = requested.unwrap_or(original);
        if original != slot {
            eprintln!("selecting slot {slot} temporarily enables EQ; HID cannot read the prior bypass state");
            self.select(slot)?;
        }
        let result = self.profile(slot);
        if original != slot { self.select(original)?; }
        Ok(Snapshot {
            slot, profile: result?, version: version(&self.query(&report(&[READ,VERSION,0]))?)?,
            dac_filter: self.get(Register::Filter)?,
            balance: [self.get(Register::Balance(0))?, self.get(Register::Balance(1))?],
            gain: self.get(Register::Gain)?, class_h: self.get(Register::Work)?, mic_gain: self.get(Register::Mic)? as i8,
        })
    }

    pub fn verify_slots(&self, original: u8) -> Result<()> {
        let result = (0..4).try_for_each(|slot| -> Result<()> {
            self.select(slot)?;
            let before = self.profile(slot)?;
            // round-trip the current settings in ram only
            for wire in profile_writes(slot_id(slot), &before) { self.send(&wire)?; }
            if self.profile(slot)? != before { return Err(format!("slot {slot} failed HID readback").into()); }
            Ok(())
        });
        self.select(original)?;
        result
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn exact(wire: Wire, payload: &[u8]) {
        assert_eq!(wire[0], 0x4b);
        assert_eq!(&wire[1..=payload.len()], payload);
        assert!(wire[1+payload.len()..].iter().all(|b| *b == 0));
    }

    #[test]
    fn flash_cases() {
        for (op, bytes) in [
            (Flash::Persist, &[1,1,1,0][..]), (Flash::Disable, &[1,1,0,0,0]), (Flash::Enable(101), &[1,1,1,101,0]),
        ] {
            assert_eq!(op.payload(), bytes);
            exact(op.wire(), bytes);
            assert_eq!(decode_flash_eq(bytes).unwrap(), op);
            assert_eq!(decode_flash_eq(&op.wire()[1..]).unwrap(), op);
        }
        assert!(decode_flash_eq(&[1,1,1,0,0]).is_err());
        assert_eq!([0,1,2,3].map(slot_id), [101,2,3,4]);
    }

    #[test]
    fn registers() {
        for (reg,req,reply) in [
            (Register::Mic, &[128,2,0][..], &[128,2,2,0,0][..]),
            (Register::Preamp, &[128,3,0], &[128,3,2,0,253]),
            (Register::Filter, &[128,17,0], &[128,17,1,4]),
            (Register::Balance(1), &[128,22,0,1], &[128,22,2,1,0,7]),
            (Register::Gain, &[128,25,0], &[128,25,1,1]),
            (Register::Work, &[128,29,0], &[128,29,1,0]),
        ] {
            exact(reg.read(), req);
            let value = reg.decode(reply).unwrap();
            assert_eq!(value, *reply.last().unwrap());
            let mut write = reply.to_vec();
            write[0] = 1;
            exact(reg.write(value), &write);
        }
    }

    #[test]
    fn version_and_temp() {
        exact(report(&[READ,VERSION,0]), &[128,12,0]);
        let rx = report(b"\x80\x0c\x031.0");
        assert_eq!(version(response(&rx, VERSION).unwrap()).unwrap(), "1.0");
        assert!(response(&rx[..63],VERSION).is_err());
        assert!(response(&rx, PEQ).is_err());
        exact(report(&TEMP), &[1,10,4,0,0,255,255,0]);
    }

    #[test]
    fn band_layout() {
        exact(report(&[READ,PEQ,0]), &[128,9,0]);
        exact(read_band(7), &[128,9,0,0,7,0]);
        let packet = Packet { index: 7, slot: 101, q30: [0x12345678,-1,i32::MIN,1,0], band: Band::new(Kind::Hsq,1000,-1.5,1.25) };
        let mut bytes = [1,9,24,0,7,0,0, 120,86,52,18, 255,255,255,255, 0,0,0,128, 1,0,0,0, 0,0,0,0, 232,3,64,1,128,254,3,0,101,0];
        assert_eq!(packet.encode(), bytes);
        assert_eq!(Packet::decode(&bytes).unwrap(),packet);
        bytes[0] = 128;
        assert_eq!(Packet::decode(&bytes).unwrap(),packet);
        let disabled = Packet::new(0,101,Band::default());
        assert_eq!(Packet::decode(&disabled.encode()).unwrap(), disabled);
    }
}
