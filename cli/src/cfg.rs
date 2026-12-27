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
modes!(UsbMode, Stereo => "2.0", Five => "5.1", Height => "5.1.2", Seven => "7.1");
modes!(InputMode, Auto => "auto", Usb => "usb", Bt => "bt");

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
struct PairsCfg {
    front: Option<AtmosMode>,
    side: Option<AtmosMode>,
    aux: Option<AtmosMode>,
    fc: Option<AtmosMode>,
}

#[derive(Default, Debug, Deserialize, Serialize)]
#[serde(default, deny_unknown_fields, rename_all = "kebab-case")]
struct AtmosCfg {
    mode: Option<AtmosMode>,
}

#[derive(Default, Debug, Deserialize, Serialize)]
#[serde(default, deny_unknown_fields, rename_all = "kebab-case")]
struct SurroundCfg {
    slot: Option<u8>,
    custom: PairsCfg,
}

#[derive(Default, Debug, Deserialize, Serialize)]
#[serde(default, deny_unknown_fields, rename_all = "kebab-case")]
pub struct BtCfg {
    input: Option<InputMode>,
    pub hcd: Option<PathBuf>,
}

#[derive(Default, Debug, Deserialize, Serialize)]
#[serde(default, deny_unknown_fields, rename_all = "kebab-case")]
struct DysonCfg {
    eq_lock: Option<bool>,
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
    output: Option<OutputMode>,
    pub gain: GainMode,
    pub class_h: ClassHMode,
    pub bypass: bool,
    spatial: SpatialMode,
    loudness: LoudnessCfg,
    atmos: AtmosCfg,
    surround: SurroundCfg,
    visualizer: Option<bool>,
    pub bt: BtCfg,
    dyson: DysonCfg,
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
        if self.surround.slot.is_some_and(|s| !(1..=4).contains(&s)) { return Err("surround slot must be 1..4".into()); }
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

    // the device takes every one of them in any usb mode
    pub fn commands(&self) -> Vec<String> {
        // an output nobody named stays, the headset in use would drop otherwise
        let mut out: Vec<String> = self.output.iter().map(|o| format!("out {o}")).collect();
        out.extend([
            format!("loudness ref {}", self.loudness.ref_spl),
            format!("loudness {}", self.loudness.mode),
            format!("loudness adaptive {}", if self.loudness.adaptive { "on" } else { "off" }),
            format!("spatial {}", self.spatial),
            format!("atmos {}", self.atmos.mode.unwrap_or(AtmosMode::Mid)),
        ]);
        let custom = &self.surround.custom;
        for (pair, dist) in [("front", custom.front), ("side", custom.side), ("aux", custom.aux), ("fc", custom.fc)] {
            if let Some(d) = dist { out.push(format!("atmos dist {pair} {d}")); }
        }
        if let Some(on) = self.visualizer { out.push(format!("visualizer {}", if on { "on" } else { "off" })); }
        if let Some(input) = self.bt.input {
            out.push(format!("bt input {input}"));
        }
        // ahead of the routes, a lock on its way out must not reset the eq when one of them turns the peq on
        if let Some(on) = self.dyson.eq_lock { out.push(crate::cdc::dyson_eq_lock(on).to_owned()); }
        for (name, route) in self.routes.configured() {
            let bypass = if route.bypass { "on" } else { "off" };
            out.push(format!("route {name} {} {bypass} {}", route.slot, route.ref_spl));
        }
        out
    }

    // on its own because another layout takes the port off the bus right after the reply
    pub fn slot_command(&self) -> Option<String> { self.surround.slot.map(|s| format!("atmos slot {s}")) }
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
        for (slot, preamp, count, first, last) in [
            ("0", -4, 6, Band::new(Kind::Lsq, 99, -7.33984375, 0.703125), Band::new(Kind::Hsq, 6400, -4.30078125, 0.70703125)),
            ("1", -4, 6, Band::new(Kind::Lsq, 123, -1.96484375, 0.703125), Band::new(Kind::Hsq, 7350, -4.30078125, 0.70703125)),
            ("2", -6, 10, Band::new(Kind::Pk, 20, 5.32421875, 0.87109375), Band::new(Kind::Hsq, 7720, -3.66796875, 0.70703125)),
            ("3", -4, 5, Band::new(Kind::Lsq, 40, 1.25, 0.70703125), Band::new(Kind::Hsq, 8500, -3.0, 0.70703125)),
        ] {
            let p = &config.slots[slot];
            assert_eq!((p.preamp_db, p.bands.len()), (preamp, count), "slot {slot}");
            assert_eq!((p.bands[0], p.bands[count - 1]), (first, last), "slot {slot}");
            assert!(p.bands[1..count - 1].iter().all(|b| b.kind == Kind::Pk), "slot {slot}");
            assert!(p.peak() + p.preamp_db as f64 <= -0.5, "slot {slot}: unsafe headroom");
        }
        // slot 2 daybreak 1:1: 10 bands across 20..16 khz, shelves q <= 0.7071, peaks q <= 3.5
        assert!(config.slots["2"].bands.iter().filter(|b| b.kind == Kind::Pk).all(|b| b.q <= 3.5));
        assert!(config.slots["2"].bands.iter().filter(|b| matches!(b.kind, Kind::Lsq | Kind::Hsq)).all(|b| b.q <= 0.7071));
        // slot 3 preference: ls 40 +1.25, flat 200-500 hz, 3/4.7 khz fill, 7.0 khz daybreak peak match (7450 -4.3125), -3.00 db 8.5 khz shelf
        assert!(config.slots["3"].bands.iter().filter(|b| matches!(b.kind, Kind::Lsq | Kind::Hsq)).all(|b| b.q <= 0.7071));
        assert!(config.slots["3"].peak() + config.slots["3"].preamp_db as f64 <= -0.6);
        assert!(config.slots["3"].bands.iter().filter(|b| (2800..=3200).contains(&b.freq_hz)).all(|b| (2.0..=2.45).contains(&b.gain_db)));
        assert!(config.slots["3"].bands.iter().filter(|b| (4500..=4900).contains(&b.freq_hz)).all(|b| (0.75..=1.25).contains(&b.gain_db) && b.q <= 1.8));
        assert!(config.slots["3"].bands.iter().filter(|b| b.freq_hz > 6000).all(|b| b.q <= 2.1));
        assert_eq!(config.commands(), [
            "loudness ref 80", "loudness apple", "loudness adaptive off",
            "spatial dolby", "atmos mid",
            "atmos dist front near", "atmos dist side mid", "atmos dist aux mid", "atmos dist fc near", "visualizer on",
            "bt input auto", "dyson eq-lock off", "route hp 0 on 80", "route spk 3 on 80", "route bt 0 off 98",
        ]);
        assert_eq!(config.slot_command().as_deref(), Some("atmos slot 2"));
    }

    #[test]
    fn output_is_optional() {
        for src in ["{}", "{:slot 1 :bt {:input :auto}}"] {
            assert!(!eval(src).unwrap().commands().iter().any(|c| c.starts_with("out ")), "{src}");
        }
        for mode in ["auto", "hp", "spk", "bt"] {
            let sent = eval(&format!("{{:output :{mode}}}")).unwrap().commands();
            assert_eq!(sent[0], format!("out {mode}"));
            assert_eq!(sent.iter().filter(|c| c.starts_with("out ")).count(), 1);
        }
        assert!(eval("{:output :tape}").is_err());
    }

    #[test]
    fn dyson_eq_lock_is_optional() {
        for src in ["{}", "{:dyson {}}"] {
            assert!(!eval(src).unwrap().commands().iter().any(|c| c.starts_with("dyson ")), "{src}");
        }
        for (value, wire) in [("false", "dyson eq-lock off"), ("true", "dyson eq-lock on")] {
            let sent = eval(&format!("{{:dyson {{:eq-lock {value}}}}}")).unwrap().commands();
            assert_eq!(sent.iter().filter(|c| c.starts_with("dyson ")).collect::<Vec<_>>(), [wire]);
            crate::cdc::validate(wire).unwrap();
        }
        for value in [":off", "0", "1", "{}", "\"true\""] {
            assert!(eval(&format!("{{:dyson {{:eq-lock {value}}}}}")).is_err(), "accepted {value}");
        }
        for src in ["{:dyson true}", "{:dyson {:eq-lok false}}"] { assert!(eval(src).is_err(), "accepted {src}"); }
    }

    #[test]
    fn spatial_and_bed_mode_always_go_out() {
        for spatial in ["off", "crossfeed", "apple", "dolby"] {
            for (atmos, mode) in [("", "mid"), (":atmos {:mode :far}", "far"), (":atmos {:mode :off}", "off")] {
                let sent = eval(&format!("{{:spatial :{spatial} {atmos}}}")).unwrap().commands();
                let at = |c: String| sent.iter().position(|s| *s == c).unwrap_or_else(|| panic!("no {c}"));
                assert!(at(format!("spatial {spatial}")) < at(format!("atmos {mode}")));
                // the bus mode decides the layout and :spatial the target
                assert!(!sent.iter().any(|c| c.starts_with("atmos layout") || c.starts_with("atmos target") || c.starts_with("atmos slot")));
                for cmd in sent { crate::cdc::validate(&cmd).unwrap(); }
            }
        }
    }

    #[test]
    fn surround_and_visualizer_are_optional() {
        for src in ["{}", "{:surround {}}", "{:surround {:custom {}}}"] {
            let config = eval(src).unwrap();
            assert!(config.slot_command().is_none(), "{src}");
            assert!(!config.commands().iter().any(|c| c.starts_with("atmos dist") || c.starts_with("visualizer")), "{src}");
        }
        for slot in 1..=4 {
            let wire = eval(&format!("{{:surround {{:slot {slot}}}}}")).unwrap().slot_command().unwrap();
            assert_eq!(wire, format!("atmos slot {slot}"));
            crate::cdc::validate(&wire).unwrap();
        }
        let sent = eval("{:surround {:custom {:fc :far :aux :off}}}").unwrap().commands();
        assert_eq!(sent.iter().filter(|c| c.starts_with("atmos dist")).collect::<Vec<_>>(), ["atmos dist aux off", "atmos dist fc far"]);
        for (value, wire) in [("true", "visualizer on"), ("false", "visualizer off")] {
            assert!(eval(&format!("{{:visualizer {value}}}")).unwrap().commands().contains(&wire.to_owned()));
            crate::cdc::validate(wire).unwrap();
        }
        for src in ["{:surround {:slot 0}}", "{:surround {:slot 5}}", "{:surround {:custom {:lfe :mid}}}", "{:surround {:custom {:front :close}}}",
            "{:visualizer :on}", "{:atmos {:layout :5.1.2}}", "{:atmos {:target :dolby}}", "{:atmos {:dist {:front :mid}}}"] {
            assert!(eval(src).is_err(), "accepted {src}");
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
