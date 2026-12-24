use crate::peq::{self, Band, Kind, Profile};
use mlua::{Function, Lua, LuaSerdeExt, Table, Value};
use serde::{Deserialize, Serialize};
use std::{collections::BTreeMap, fmt::Write, path::{Path, PathBuf}};

const FENNEL: &str = include_str!("../lua/fennel.lua");

macro_rules! modes {
    ($name:ident, $first:ident => $default:literal, $($variant:ident => $word:literal),+) => {
        #[derive(Clone, Copy, Debug, Default, Deserialize, Serialize, PartialEq, Eq, clap::ValueEnum)]
        pub enum $name {
            #[default]
            #[serde(rename = $default)]
            #[value(name = $default)]
            $first,
            $(#[serde(rename = $word)] #[value(name = $word)] $variant),+
        }
        impl std::fmt::Display for $name {
            fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
                f.write_str(match self { Self::$first => $default, $(Self::$variant => $word),+ })
            }
        }
    };
}

modes!(OutputMode, Auto => "auto", Hp => "hp", Spk => "spk", Bt => "bt");
modes!(GainMode, Low => "low", High => "high");
modes!(ClassHMode, Auto => "auto", Fixed => "fixed");
modes!(SpatialMode, Off => "off", Crossfeed => "crossfeed", Apple => "apple", Dolby => "dolby");
modes!(LoudnessMode, Off => "off", Apple => "apple", Full => "full");
modes!(AtmosMode, Off => "off", Near => "near", Mid => "mid", Far => "far");
modes!(AtmosTarget, Dolby => "dolby", Apple => "apple");
modes!(UsbMode, Stereo => "2.0", Five => "5.1", Height => "5.1.2", Seven => "7.1");
modes!(Layout, Height => "5.1.2", Five => "5.1", Seven => "7.1");
modes!(InputMode, Auto => "auto", Usb => "usb", Bt => "bt");

impl std::str::FromStr for UsbMode {
    type Err = String;

    fn from_str(reply: &str) -> Result<Self, String> {
        let word = reply.trim().strip_prefix("USB MODE ");
        [Self::Stereo, Self::Five, Self::Height, Self::Seven].into_iter()
            .find(|m| word == Some(m.to_string().as_str()))
            .ok_or_else(|| format!("unexpected usb mode reply {reply:?}"))
    }
}

#[derive(Debug, Deserialize, Serialize)]
#[serde(default, deny_unknown_fields, rename_all = "kebab-case")]
struct LoudnessCfg {
    mode: LoudnessMode,
    ref_spl: u8,
    adaptive: bool,
}

impl Default for LoudnessCfg {
    fn default() -> Self { Self { mode: LoudnessMode::Off, ref_spl: 80, adaptive: false } }
}

#[derive(Default, Debug, Deserialize, Serialize)]
#[serde(default, deny_unknown_fields, rename_all = "kebab-case")]
struct AtmosDistCfg {
    front: Option<AtmosMode>,
    side: Option<AtmosMode>,
    aux: Option<AtmosMode>,
    fc: Option<AtmosMode>,
}

#[derive(Default, Debug, Deserialize, Serialize)]
#[serde(default, deny_unknown_fields, rename_all = "kebab-case")]
struct AtmosCfg {
    mode: AtmosMode,
    target: AtmosTarget,
    layout: Layout,
    dist: AtmosDistCfg,
}

#[derive(Default, Debug, Deserialize, Serialize)]
#[serde(default, deny_unknown_fields, rename_all = "kebab-case")]
pub struct BtCfg {
    input: Option<InputMode>,
    pub hcd: Option<PathBuf>,
}

#[derive(Debug, Deserialize, Serialize)]
#[serde(default, deny_unknown_fields, rename_all = "kebab-case")]
struct RouteCfg {
    slot: u8,
    bypass: bool,
    ref_spl: u8,
}

impl Default for RouteCfg {
    fn default() -> Self { Self { slot: 0, bypass: true, ref_spl: 80 } }
}

#[derive(Default, Debug, Deserialize, Serialize)]
#[serde(default, deny_unknown_fields, rename_all = "kebab-case")]
struct RoutesCfg {
    hp: Option<RouteCfg>,
    spk: Option<RouteCfg>,
    bt: Option<RouteCfg>,
}

impl RoutesCfg {
    fn configured(&self) -> impl Iterator<Item = (&'static str, &RouteCfg)> {
        [("hp", &self.hp), ("spk", &self.spk), ("bt", &self.bt)].into_iter()
            .filter_map(|(name, route)| Some((name, route.as_ref()?)))
    }
}

#[derive(Debug, Deserialize, Serialize)]
#[serde(default, deny_unknown_fields, rename_all = "kebab-case")]
pub struct HilCfg {
    pub soak_secs: u64,
    pub max_underruns: u64,
    pub max_overruns: u64,
}

impl Default for HilCfg {
    fn default() -> Self { Self { soak_secs: 30, max_underruns: 0, max_overruns: 0 } }
}

#[derive(Default, Debug, Deserialize, Serialize)]
#[serde(default, deny_unknown_fields, rename_all = "kebab-case")]
pub struct Config {
    pub slot: u8,
    output: OutputMode,
    pub gain: GainMode,
    pub class_h: ClassHMode,
    pub bypass: bool,
    spatial: SpatialMode,
    loudness: LoudnessCfg,
    atmos: AtmosCfg,
    pub bt: BtCfg,
    routes: RoutesCfg,
    pub hil: HilCfg,
    pub slots: BTreeMap<String, Profile>,
}

fn check_band(b: Band) -> Result<(), &'static str> {
    if !(20..=16000).contains(&b.freq_hz) { return Err("freq-hz must be 20..16000"); }
    if !(-10.0..=10.0).contains(&b.gain_db) { return Err("gain-db must be -10..10"); }
    // 0.4 rounds to 102 on the wire
    if !(102.0 / 256.0..=8.0).contains(&b.q) { return Err("q must be 102/256..8"); }
    Ok(())
}

fn check_profile(p: &Profile) -> Result<(), String> {
    if !(-24..=12).contains(&p.preamp_db) { return Err("preamp-db must be -24..12".into()); }
    if p.bands.len() > peq::COUNT { return Err("expected at most 10 bands".into()); }
    for (i, &b) in p.bands.iter().enumerate() {
        check_band(b).map_err(|e| format!("band {i}: {e}"))?;
    }
    Ok(())
}

fn check_route(name: &str, r: &RouteCfg) -> crate::Result<()> {
    if r.slot > 3 { return Err(format!("route {name}: slot must be 0..3").into()); }
    if !(65..=120).contains(&r.ref_spl) { return Err(format!("route {name}: ref-spl must be 65..120").into()); }
    Ok(())
}

impl Config {
    fn validate(&self) -> crate::Result<()> {
        if self.slot > 3 { return Err("slot must be 0..3".into()); }
        if !(65..=120).contains(&self.loudness.ref_spl) { return Err("ref-spl must be 65..120".into()); }
        for (name, route) in self.routes.configured() { check_route(name, route)?; }
        for (slot, profile) in &self.slots {
            if !matches!(slot.as_str(), "0" | "1" | "2" | "3") {
                return Err(format!("invalid slot key {slot:?}, expected 0..3").into());
            }
            check_profile(profile).map_err(|e| format!("slot {slot}: {e}"))?;
        }
        Ok(())
    }

    pub fn expected_active(&self, active_out: u8) -> (u8, bool) {
        let route = match active_out {
            1 => self.routes.hp.as_ref(),
            2 => self.routes.spk.as_ref(),
            3 => self.routes.bt.as_ref(),
            _ => None,
        };
        route.map_or((self.slot, self.bypass), |r| (r.slot, r.bypass))
    }

    pub fn commands(&self, usb: UsbMode) -> Vec<String> {
        let mut out = vec![
            format!("out {}", self.output),
            format!("loudness ref {}", self.loudness.ref_spl),
            format!("loudness {}", self.loudness.mode),
            format!("loudness adaptive {}", if self.loudness.adaptive { "on" } else { "off" }),
        ];
        if usb == UsbMode::Stereo {
            out.push(format!("spatial {}", self.spatial));
            out.push(format!("atmos layout {}", self.atmos.layout.to_string().replace('.', "")));
        }
        out.push(format!("atmos target {}", self.atmos.target));
        for (group, dist) in [("front", self.atmos.dist.front), ("side", self.atmos.dist.side),
            ("aux", self.atmos.dist.aux), ("fc", self.atmos.dist.fc)] {
            if let Some(d) = dist { out.push(format!("atmos dist {group} {d}")); }
        }
        out.push(format!("atmos {}", self.atmos.mode));
        if let Some(input) = self.bt.input {
            out.push(format!("bt input {input}"));
        }
        for (name, route) in self.routes.configured() {
            let bypass = if route.bypass { "on" } else { "off" };
            out.push(format!("route {name} {} {bypass} {}", route.slot, route.ref_spl));
        }
        out
    }
}

fn profile(lua: &Lua, value: Value) -> mlua::Result<Profile> {
    let p = lua.from_value(value)?;
    check_profile(&p).map_err(mlua::Error::runtime)?;
    Ok(p)
}

fn band_fn(lua: &Lua, kind: Kind, freq: u16, gain: f64, q: f64) -> mlua::Result<Value> {
    let b = Band::new(kind, freq, gain, q);
    check_band(b).map_err(mlua::Error::runtime)?;
    lua.to_value(&b)
}

fn setup(lua: &Lua) -> mlua::Result<Table> {
    let fennel: Table = lua.load(FENNEL).set_name("@fennel.lua").eval()?;
    lua.register_module("fennel", &fennel)?;
    let sp1 = lua.create_table()?;
    sp1.set("flat", lua.to_value(&Profile::default())?)?;
    for (name, kind) in [("pk", Kind::Pk), ("ls", Kind::Lsq), ("hs", Kind::Hsq)] {
        sp1.set(name, lua.create_function(move |lua, (freq, gain, q): (u16, f64, f64)| {
            band_fn(lua, kind, freq, gain, q)
        })?)?;
    }
    for (name, kind) in [("lp", Kind::Lp), ("hp", Kind::Hp)] {
        sp1.set(name, lua.create_function(move |lua, (freq, q): (u16, f64)| {
            band_fn(lua, kind, freq, 0.0, q)
        })?)?;
    }
    sp1.set("peq", lua.create_function(|lua, (preamp_db, bands): (i8, Value)| {
        let bands: Vec<Band> = lua.from_value(bands)?;
        let p = Profile { preamp_db, bands };
        check_profile(&p).map_err(mlua::Error::runtime)?;
        lua.to_value(&p)
    })?)?;
    for name in ["band", "shelf"] {
        sp1.set(name, lua.create_function(move |lua, (kind, freq, gain, q): (Value, u16, f64, f64)| {
            let kind = lua.from_value(kind)?;
            if name == "shelf" && !matches!(kind, Kind::Lsq | Kind::Hsq) {
                return Err(mlua::Error::runtime("shelf expects lsq or hsq"));
            }
            band_fn(lua, kind, freq, gain, q)
        })?)?;
    }
    sp1.set("tilt", lua.create_function(|lua, db: f64| {
        let pair = peq::tilt(db);
        check_band(pair[0]).map_err(mlua::Error::runtime)?;
        lua.to_value(&pair)
    })?)?;
    sp1.set("compose", lua.create_function(|lua, (base, extra): (Value, Value)| {
        let bands: Vec<Band> = lua.from_value(extra)?;
        for &band in &bands { check_band(band).map_err(mlua::Error::runtime)?; }
        let p = profile(lua, base)?.compose(bands).map_err(mlua::Error::runtime)?;
        check_profile(&p).map_err(mlua::Error::runtime)?;
        lua.to_value(&p)
    })?)?;
    sp1.set("headroom", lua.create_function(|lua, base: Value| Ok(profile(lua, base)?.peak()))?)?;
    sp1.set("auto-preamp", lua.create_function(|lua, (base, ceiling): (Value, f64)| {
        if !ceiling.is_finite() { return Err(mlua::Error::runtime("non-finite ceiling")); }
        let mut p = profile(lua, base)?;
        p.preamp_db = peq::auto_preamp(&p, ceiling).map_err(mlua::Error::runtime)?;
        lua.to_value(&p)
    })?)?;
    lua.globals().set("sp1", sp1)?;
    Ok(fennel)
}

fn evaluate(method: &str, source: &str) -> crate::Result<Config> {
    let lua = Lua::new();
    let run: Function = setup(&lua)?.get(method)?;
    let config: Config = lua.from_value(run.call(source)?)?;
    config.validate()?;
    Ok(config)
}

pub fn load(path: &Path) -> crate::Result<Config> {
    evaluate("dofile", path.to_str().ok_or("invalid utf-8 config path")?)
}

pub fn to_fennel(profile: &Profile) -> String {
    let mut text = format!("(peq {} [\n", profile.preamp_db);
    for b in &profile.bands {
        match b.kind {
            Kind::Pk => writeln!(text, "  (pk {} {} {})", b.freq_hz, b.gain_db, b.q).unwrap(),
            Kind::Lsq => writeln!(text, "  (ls {} {} {})", b.freq_hz, b.gain_db, b.q).unwrap(),
            Kind::Hsq => writeln!(text, "  (hs {} {} {})", b.freq_hz, b.gain_db, b.q).unwrap(),
            Kind::Lp => writeln!(text, "  (lp {} {})", b.freq_hz, b.q).unwrap(),
            Kind::Hp => writeln!(text, "  (hp {} {})", b.freq_hz, b.q).unwrap(),
            Kind::Bypass => {}
        }
    }
    text.push_str("])");
    text
}

#[cfg(test)]
mod tests {
    use super::*;

    fn eval(src: &str) -> crate::Result<Config> { evaluate("eval", src) }

    #[test]
    fn example() {
        let config = load(Path::new("../sp.fnl")).unwrap();
        assert_eq!(config.slots.len(), 4);
        let warm = &config.slots["0"];
        assert_eq!(warm.bands.len(), 10);
        assert_eq!(warm.bands[9], Band::new(Kind::Lsq, 105, 1.5, 0.71));
        assert!(warm.peak() + warm.preamp_db as f64 <= -0.5);
        assert!(config.commands(UsbMode::Stereo).contains(&"atmos layout 512".to_owned()));
        assert!(config.commands(UsbMode::Stereo).contains(&"loudness adaptive off".to_owned()));
        assert!(config.commands(UsbMode::Stereo).contains(&"bt input auto".to_owned()));
        assert!(config.commands(UsbMode::Stereo).contains(&"route hp 0 on 80".to_owned()));
        assert!(config.commands(UsbMode::Stereo).contains(&"route bt 0 off 80".to_owned()));
    }

    #[test]
    fn usb_modes() {
        let config = load(Path::new("../sp.fnl")).unwrap();
        for (reply, mode, count) in [("USB MODE 2.0\r\n", UsbMode::Stereo, 16), ("USB MODE 5.1", UsbMode::Five, 14),
            ("USB MODE 5.1.2", UsbMode::Height, 14), ("USB MODE 7.1", UsbMode::Seven, 14)] {
            assert_eq!(reply.parse(), Ok(mode));
            let sent = config.commands(mode);
            assert_eq!(sent.len(), count);
            assert_eq!(sent.iter().any(|c| c.starts_with("spatial ") || c.starts_with("atmos layout ")), mode == UsbMode::Stereo);
        }
        for bad in ["", "2.0", "USB MODE", "USB MODE ", "USB MODE 9.1", "USB MODE 5.1.2.0", "USB MODE 2.0 x", "ERR"] {
            assert!(bad.parse::<UsbMode>().is_err(), "accepted {bad:?}");
        }
    }

    #[test]
    fn programmable() {
        let cfg = eval("(local {: pk : ls : hs : lp : hp : peq : compose : tilt : auto-preamp : flat} sp1)
            (local p (-> flat (compose (tilt 4))))
            (assert (> (sp1.headroom p) 1))
            {:slots {:1 (auto-preamp p -1) :2 (peq -2 [(ls 80 2 0.7) (pk 1000 -1 1.5) (hs 8000 1 0.7) (lp 12000 0.7) (hp 30 0.7)])}}").unwrap();
        let p = &cfg.slots["1"];
        assert_eq!(p.bands.len(), 2);
        assert!(p.peak() + p.preamp_db as f64 <= -1.0);
        assert_eq!(cfg.slots["2"].bands.len(), 5);
        let rendered = format!("(local {{: peq : pk : ls : hs : lp : hp}} sp1) {{:slots {{:1 {}}}}}", to_fennel(p));
        assert_eq!(&eval(&rendered).unwrap().slots["1"], p);
    }

    #[test]
    fn rejects_typos_and_limits() {
        for invalid in ["{:slto 1}", "{:loudness {:mdoe :apple}}", "{:slot 4}", "{:slots {:01 {}}}",
            "{:loudness {:ref-spl 121}}", "{:slots {:0 {:preamp-db -25}}}",
            "{:routes {:hp {:slot 4}}}", "{:routes {:bt {:ref-spl 64}}}", "{:bt {:input :spdif}}",
            "{:slots {:0 {:bands [{:type :pk}]}}}", "{:slots {:0 {:bands [{} {} {} {} {} {} {} {} {} {} {}]}}}",
            "(sp1.pk 19 1 1)", "(sp1.pk 100 11 1)", "(sp1.pk 100 1 0.39)",
            "(sp1.auto-preamp (sp1.peq 0 [(sp1.pk 1000 10 1) (sp1.pk 1000 10 1) (sp1.pk 1000 10 1)]) -0.5)"] {
            assert!(eval(invalid).is_err(), "accepted {invalid}");
        }
    }
}
