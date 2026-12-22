use serde::{Deserialize, Serialize};
use std::f64::consts::TAU;

pub const COUNT: usize = 10;
const RATE: f64 = 48000.0;

#[derive(Clone, Copy, Debug, Default, Deserialize, Serialize, PartialEq, Eq)]
#[serde(rename_all = "lowercase")]
pub enum Kind {
    Lsq,
    Pk,
    Hsq,
    Lp,
    Hp,
    #[default]
    Bypass,
}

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
    fn default() -> Self {
        Self::new(Kind::Bypass, 1000, 0.0, 1.0)
    }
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
        sweep.chain(self.bands.iter().map(|b| b.freq_hz as f64)).map(|hz| {
            let phase = (TAU * hz / RATE).sin_cos();
            filters.iter().map(|bq| bq.db(phase)).sum::<f64>()
        }).fold(f64::NEG_INFINITY, f64::max)
    }

    pub fn compose(mut self, extra: Vec<Band>) -> Result<Self, String> {
        self.bands.retain(|b| b.kind != Kind::Bypass);
        for band in extra {
            if self.bands.len() < COUNT {
                self.bands.push(band);
                continue;
            }
            // at capacity fold shelves into the nearest matching shelf, never drop a band
            let target = self.bands.iter_mut().filter(|b| b.kind == band.kind && match b.kind {
                Kind::Lsq | Kind::Hsq => true,
                Kind::Pk => b.freq_hz == band.freq_hz && (b.q - band.q).abs() < f64::EPSILON,
                _ => false,
            }).min_by_key(|b| b.freq_hz.abs_diff(band.freq_hz))
              .ok_or("cannot compose more than 10 bands")?;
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

pub fn presets() -> [(&'static str, Profile); 4] {
    use Kind::{Hsq, Lsq, Pk};
    let b = Band::new;
    [
        ("dyson-jm1", Profile { preamp_db: -2, bands: vec![
            b(Lsq, 84, 6.10547, 0.863281),
            b(Pk, 40, -9.55078, 0.558594),
            b(Pk, 233, -1.00000, 3.042969),
            b(Pk, 409, -2.94531, 1.351562),
            b(Pk, 893, -0.91016, 2.343750),
            b(Pk, 1531, -2.82812, 2.121094),
            b(Pk, 3116, 1.70312, 4.500000),
            b(Pk, 6037, -3.12891, 2.667969),
            b(Pk, 7071, -8.02734, 4.000000),
            b(Hsq, 9143, -3.56250, 1.000000),
        ]}),
        ("dyson-harman", Profile { preamp_db: -3, bands: vec![
            b(Lsq, 86, 3.52344, 0.941406),
            b(Pk, 41, -7.96484, 0.554688),
            b(Pk, 238, -1.17188, 2.460938),
            b(Pk, 416, -1.72266, 1.949219),
            b(Pk, 1300, 3.08594, 1.269531),
            b(Pk, 1509, -4.72266, 1.062500),
            b(Pk, 3283, 2.61328, 4.500000),
            b(Pk, 4722, 3.22656, 3.503906),
            b(Pk, 6960, -4.39844, 4.000000),
            b(Hsq, 13234, -10.00000, 0.500000),
        ]}),
        ("dyson-neutral", Profile { preamp_db: -4, bands: vec![
            b(Lsq, 135, -2.54297, 1.000000),
            b(Pk, 39, -6.89453, 0.613281),
            b(Pk, 323, -1.72656, 0.500000),
            b(Pk, 645, 0.81641, 3.066406),
            b(Pk, 1130, 1.24609, 1.375000),
            b(Pk, 1665, -2.26172, 1.300781),
            b(Pk, 3284, 2.69141, 4.500000),
            b(Pk, 4725, 3.41016, 3.289062),
            b(Pk, 6957, -4.23438, 4.000000),
            b(Hsq, 14000, -10.00000, 0.500000),
        ]}),
        ("flat", Profile { preamp_db: 0, bands: vec![Band::default(); COUNT] }),
    ]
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
            assert_eq!(profile.bands.len(), COUNT);
            let peak = profile.peak();
            assert!(peak + profile.preamp_db as f64 <= 0.0, "{name} peak {peak}");
            assert!(peak + auto_preamp(&profile, -0.5) as f64 <= -0.5);
        }
    }
}
