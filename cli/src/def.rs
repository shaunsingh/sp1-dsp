// shared by build.rs and the unit tests, the c side reads the same file as an x-macro

#[derive(Debug, PartialEq)]
struct DefPreset {
    key: String,
    preamp: i8,
    bands: Vec<(&'static str, u16, f64, f64)>,
}

fn def_args<const N: usize>(line: &str, name: &str) -> Result<Option<[String; N]>, String> {
    let Some(rest) = line.strip_prefix(name).and_then(|s| s.trim_start().strip_prefix('(')) else {
        return Ok(None);
    };
    let inner = rest.strip_suffix(')').ok_or_else(|| format!("{name}: missing closing parenthesis"))?;
    let args: Vec<String> = if inner.trim().is_empty() {
        Vec::new()
    } else {
        inner.split(',').map(|s| s.trim().to_owned()).collect()
    };
    args.try_into().map(Some).map_err(|a: Vec<String>| format!("{name}: expected {N} arguments, got {}", a.len()))
}

fn def_text(arg: &str) -> Result<String, String> {
    arg.strip_prefix('"').and_then(|s| s.strip_suffix('"'))
        .filter(|s| !s.is_empty() && !s.contains(['"', '\\']))
        .map(str::to_owned).ok_or_else(|| format!("expected a quoted string, got {arg}"))
}

// c reads a leading zero as octal
fn def_num<T: std::str::FromStr>(arg: &str) -> Result<T, String> {
    let digits = arg.trim_start_matches(['+', '-']).as_bytes();
    if digits.len() > 1 && digits[0] == b'0' && digits[1].is_ascii_digit() { return Err(format!("leading zero in {arg}")); }
    arg.parse().map_err(|_| format!("bad number {arg}"))
}

// the c macro pastes an f suffix, which needs a decimal point
fn def_float(arg: &str) -> Result<f64, String> {
    let plain = arg.strip_prefix('-').unwrap_or(arg);
    match plain.split_once('.') {
        Some((a, b)) if !a.is_empty() && !b.is_empty() && (a.to_owned() + b).bytes().all(|c| c.is_ascii_digit()) => def_num(arg),
        _ => Err(format!("bad float {arg}")),
    }
}

fn def_line(line: &str, open: &mut Option<DefPreset>, done: &mut Vec<DefPreset>) -> Result<(), String> {
    if let Some([key, label, preamp]) = def_args(line, "SP1_PRESET_BEGIN")? {
        if open.is_some() { return Err("preset opened inside another".into()); }
        def_text(&label)?;
        let key = def_text(&key)?;
        if done.iter().any(|p| p.key == key) { return Err(format!("duplicate preset {key}")); }
        *open = Some(DefPreset { key, preamp: def_num(&preamp)?, bands: Vec::new() });
    } else if let Some([kind, freq, gain, q]) = def_args(line, "SP1_PRESET_BAND")? {
        let kind = match kind.as_str() {
            "LOW_SHELF" => "Lsq",
            "PEAKING" => "Pk",
            "HIGH_SHELF" => "Hsq",
            _ => return Err(format!("unknown filter {kind}")),
        };
        let preset = open.as_mut().ok_or("band outside a preset")?;
        preset.bands.push((kind, def_num(&freq)?, def_float(&gain)?, def_float(&q)?));
        if preset.bands.len() > 10 { return Err("more than 10 bands".into()); }
    } else if let Some([]) = def_args(line, "SP1_PRESET_END")? {
        let preset = open.take().ok_or("end without a preset")?;
        if preset.bands.is_empty() { return Err(format!("preset {} has no bands", preset.key)); }
        done.push(preset);
    } else {
        return Err(format!("unrecognized line {line:?}"));
    }
    Ok(())
}

fn parse_def(text: &str) -> Result<Vec<DefPreset>, String> {
    let (mut open, mut done) = (None, Vec::new());
    for (i, raw) in text.lines().enumerate() {
        // c joins the next line before it strips comments
        if raw.trim_end().ends_with('\\') { return Err(format!("line {}: line splice", i + 1)); }
        let mut line = raw.split("//").next().unwrap_or("").trim();
        if let Some((code, comment)) = line.split_once("/*") {
            if !comment.ends_with("*/") || comment.matches("*/").count() != 1 {
                return Err(format!("line {}: comment must end the line", i + 1));
            }
            line = code.trim();
        }
        if !line.is_empty() {
            def_line(line, &mut open, &mut done).map_err(|e| format!("line {}: {e}", i + 1))?;
        }
    }
    if open.is_some() { return Err("last preset is not closed".into()); }
    Ok(done)
}
