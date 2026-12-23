use std::env;
use std::fmt::Write as _;
use std::fs;
use std::path::PathBuf;

include!("src/def.rs");

fn main() {
    let manifest = PathBuf::from(env::var("CARGO_MANIFEST_DIR").unwrap());
    let path = manifest.join("../dsp/data/presets.def");
    println!("cargo:rerun-if-changed={}", path.display());
    println!("cargo:rerun-if-changed={}", manifest.join("src/def.rs").display());

    let text = fs::read_to_string(&path).expect("read dsp/data/presets.def");
    let presets = parse_def(&text).unwrap_or_else(|e| panic!("presets.def: {e}"));
    assert_eq!(presets.len(), 4, "expected 4 presets in presets.def");

    let mut out = String::from(
        "pub fn presets() -> [(&'static str, Profile); 5] {\n    use Kind::{Hsq, Lsq, Pk};\n    let b = Band::new;\n    [\n",
    );
    for p in presets {
        writeln!(out, "        ({:?}, Profile {{ preamp_db: {}, bands: vec![", p.key, p.preamp).unwrap();
        for (kind, freq, gain, q) in p.bands {
            writeln!(out, "            b({kind}, {freq}, {gain:?}, {q:?}),").unwrap();
        }
        out.push_str("        ] }),\n");
    }
    out.push_str("        (\"flat\", Profile { preamp_db: 0, bands: vec![Band::default(); COUNT] }),\n    ]\n}\n");

    let dest = PathBuf::from(env::var("OUT_DIR").unwrap()).join("presets.rs");
    fs::write(dest, out).unwrap();
}
