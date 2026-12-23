use serde::{Deserialize, Serialize};
use std::f64::consts::TAU;

pub const COUNT: usize = 10;
const RATE: f64 = 48000.0;

#[derive(Clone, Copy, Debug, Deserialize, Serialize, PartialEq, Eq)]
#[serde(rename_all = "lowercase")]
pub enum Kind { Lsq, Pk, Hsq, Lp, Hp, Bypass }

#[derive(Clone, Copy, Debug, Deserialize, Serialize, PartialEq)]
#[serde(default, deny_unknown_fields, rename_all = "kebab-case")]
pub struct Band {
    pub kind: Kind,
    #[serde(alias = "freq")]
    pub freq_hz: u16,
    #[serde(alias = "gain")]
    pub gain_db: f64,
    pub q: f64,
}

impl Default for Band {
    fn default() -> Self { Self::new(Kind::Bypass, 1000, 0.0, 1.0) }
}

#[derive(Clone, Debug, Default, Deserialize, Serialize, PartialEq)]
#[serde(default, deny_unknown_fields, rename_all = "kebab-case")]
pub struct Profile {
    pub preamp_db: i8,
    pub bands: Vec<Band>,
}

// df2t order w/ negated feedback, as in the fw
#[derive(Clone, Copy)]
pub struct Biquad(pub [f64; 5]);

impl Band {
    pub const fn new(kind: Kind, freq_hz: u16, gain_db: f64, q: f64) -> Self {
        Self { kind, freq_hz, gain_db, q }
    }

    pub fn design(self) -> Biquad {
        let (s, c) = (TAU * self.freq_hz as f64 / RATE).sin_cos();
        let alpha = s / (2.0 * self.q);
        let a = 10_f64.powf(self.gain_db / 40.0);
        let [b0, b1, b2, a0, a1, a2] = match self.kind {
            Kind::Bypass => return Biquad([1.0, 0.0, 0.0, 0.0, 0.0]),
            Kind::Pk => [1.0 + alpha*a, -2.0*c, 1.0 - alpha*a,
                         1.0 + alpha/a, -2.0*c, 1.0 - alpha/a],
            Kind::Lp | Kind::Hp => {
                let sign = if self.kind == Kind::Lp { 1.0 } else { -1.0 };
                let b = (1.0 - sign*c) * 0.5;
                [b, 2.0*sign*b, b, 1.0+alpha, -2.0*c, 1.0-alpha]
            }
            Kind::Lsq | Kind::Hsq => {
                let sign = if self.kind == Kind::Lsq { 1.0 } else { -1.0 };
                let p = a + 1.0;
                let m = sign * (a - 1.0);
                let t = 2.0 * a.sqrt() * alpha;
                [a*(p-m*c+t), 2.0*a*(m-p*c), a*(p-m*c-t),
                 p+m*c+t, -2.0*(m+p*c), p+m*c-t]
            }
        };
        Biquad([b0, b1, b2, -a1, -a2].map(|v| v/a0))
    }
}

impl Biquad {
    fn db(self, (s, c): (f64, f64)) -> f64 {
        let [b0, b1, b2, x, y] = self.0;
        // rotate by one sample to reuse sin/cos across the cascade
        let power = |u: f64, v: f64, w: f64| ((u+w)*c + v).powi(2) + ((u-w)*s).powi(2);
        10.0 * (power(b0, b1, b2) / power(1.0, -x, -y)).log10()
    }
}

impl Profile {
    pub fn peak(&self) -> f64 {
        let filters: Vec<_> = self.bands.iter().filter(|b| b.kind != Kind::Bypass).map(|b| b.design()).collect();
        if filters.is_empty() { return 0.0; }
        let sweep = (0..=4096).map(|i| 20.0 * 1000_f64.powf(i as f64 / 4096.0));
        sweep.chain([0.0, RATE / 2.0]).chain(self.bands.iter().map(|b| b.freq_hz as f64)).map(|hz| {
            let phase = (TAU * hz / RATE).sin_cos();
            filters.iter().map(|bq| bq.db(phase)).sum::<f64>()
        }).fold(f64::NEG_INFINITY, f64::max)
    }

    pub fn compose(mut self, extra: Vec<Band>) -> Result<Self, &'static str> {
        self.bands.retain(|b| b.kind != Kind::Bypass);
        for band in extra {
            if self.bands.len() < COUNT {
                self.bands.push(band);
                continue;
            }
            // at capacity fold only an exact parameter match, never warp a shelf
            let target = self.bands.iter_mut().find(|b| {
                b.kind == band.kind && b.freq_hz == band.freq_hz && (b.q - band.q).abs() < f64::EPSILON
            }).ok_or("cannot compose more than 10 bands")?;
            target.gain_db += band.gain_db;
        }
        Ok(self)
    }
}

pub fn auto_preamp(profile: &Profile, target_ceiling_db: f64) -> i8 {
    (target_ceiling_db - profile.peak()).floor().clamp(-24.0, 12.0) as i8
}

pub fn tilt(db: f64) -> [Band; 2] {
    [Band::new(Kind::Lsq, 150, -db/2.0, 0.71), Band::new(Kind::Hsq, 3000, db/2.0, 0.71)]
}

include!(concat!(env!("OUT_DIR"), "/presets.rs"));

#[cfg(test)]
mod def {
    include!("def.rs");

    const GOOD: &str = "SP1_PRESET_BEGIN(\"a\", \"A one\", -4) // note\n\nSP1_PRESET_BAND(LOW_SHELF, 104, -7.5, 0.7) /* note */\nSP1_PRESET_BAND(PEAKING, 155, 1.0, 2.5)\nSP1_PRESET_END()\n";

    #[test]
    fn kinds_come_from_the_c_token() {
        let p = parse_def(GOOD).unwrap();
        assert_eq!(p, [DefPreset { key: "a".into(), preamp: -4,
            bands: vec![("Lsq", 104, -7.5, 0.7), ("Pk", 155, 1.0, 2.5)] }]);
        let shipped = parse_def(include_str!("../../dsp/data/presets.def")).unwrap();
        assert_eq!(shipped.iter().map(|p| p.bands.len()).collect::<Vec<_>>(), [9, 6, 9, 6]);
    }

    #[test]
    fn malformed_definitions_fail() {
        for (from, to) in [
            ("LOW_SHELF, 104", "LOW_SHELF, Pk, 104"), ("LOW_SHELF", "NOTCH"), ("LOW_SHELF, ", ""),
            ("0.7)", "0.7"), ("0.7)", "0.7) junk"), ("104", "104.5"), ("104", "99999"), ("-7.5", "-7"),
            ("-7.5", "nan"), ("-7.5", "1.0e3"), ("0.7", ""), ("-4)", "-400)"), ("-4)", "-010)"), ("-4)", "010)"), ("104", "0104"), ("-7.5", "-07.5"),
            ("// note", "// note \\"), ("// note", "// note \\ "), ("/* note */", "/* note */ \\"), ("\"a\"", "a"),
            ("SP1_PRESET_END()\n", ""), ("SP1_PRESET_END()", "SP1_PRESET_END(1)"), ("SP1_PRESET_BAND(P", "PRESET_BAND(P"),
            ("SP1_PRESET_BEGIN(\"a\", \"A one\", -4) // note\n", ""),
        ] {
            let bad = GOOD.replacen(from, to, 1);
            assert_ne!(bad, GOOD, "{from}");
            assert!(parse_def(&bad).is_err(), "accepted {to:?} for {from:?}");
        }
        assert!(parse_def(&format!("{GOOD}{GOOD}")).is_err());
        let band = "SP1_PRESET_BAND(PEAKING, 155, 1.0, 2.5)\n";
        assert!(parse_def(&GOOD.replace(band, &band.repeat(10))).is_err());
        assert!(parse_def(&GOOD.replace(band, "").replace("SP1_PRESET_BAND(LOW_SHELF, 104, -7.5, 0.7) /* note */\n", "")).is_err());
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn response() {
        let db = |kind, hz: f64| Band::new(kind, 1000, 6.0, 1.0).design().db((TAU*hz/RATE).sin_cos());
        for (kind, hz, expected) in [
            (Kind::Pk, 1000.0, 6.0), (Kind::Pk, 0.0, 0.0), (Kind::Pk, 24000.0, 0.0),
            (Kind::Lsq, 0.0, 6.0), (Kind::Lsq, 24000.0, 0.0),
            (Kind::Hsq, 0.0, 0.0), (Kind::Hsq, 24000.0, 6.0),
            (Kind::Lp, 0.0, 0.0), (Kind::Hp, 24000.0, 0.0), (Kind::Bypass, 1337.0, 0.0),
        ] { assert!((db(kind,hz)-expected).abs() < 1e-8); }
        assert!(db(Kind::Lp,24000.0) < -100.0 && db(Kind::Hp,0.0) < -100.0);
    }

    #[test]
    fn dyson_headroom() {
        for (name, profile) in presets() {
            assert!(profile.bands.len() <= COUNT);
            let peak = profile.peak();
            let firmware_reserve = 4.0;
            let local_preamp = (profile.preamp_db as f64 + firmware_reserve).min(0.0);
            assert!(peak + local_preamp - firmware_reserve <= -0.5, "{name} peak {peak}");
            assert!(peak + auto_preamp(&profile, -0.5) as f64 <= -0.5);
        }
    }
}
