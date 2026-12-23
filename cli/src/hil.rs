use crate::Result;
use crate::cdc::{Codecs, Port, Selftest, Status, check_pincheck};
use crate::cfg::HilCfg;
use crate::hid::Device;
use std::thread;
use std::time::{Duration, Instant};

fn check_codecs(codecs: &Codecs) -> Result<()> {
    if !codecs.cs42 || !codecs.tas {
        return Err(format!("codec offline: cs42={} tas={}", codecs.cs42, codecs.tas).into());
    }
    Ok(())
}

fn evaluate(underruns: u64, overruns: u64, cfg: &HilCfg) -> Result<()> {
    if underruns > cfg.max_underruns || overruns > cfg.max_overruns {
        return Err(format!(
            "HIL limit exceeded: underruns={underruns} (max {}) overruns={overruns} (max {})",
            cfg.max_underruns, cfg.max_overruns
        ).into());
    }
    Ok(())
}

// the counter runs since boot, only restarts during this run count
fn check_restarts(baseline: u64, now: u64) -> Result<()> {
    if now != baseline {
        return Err(format!("I2S restarts detected: i2s_rst={baseline} -> {now}").into());
    }
    Ok(())
}

fn blocks(perf: &str) -> Result<u32> {
    let word = perf.split_ascii_whitespace().find_map(|w| w.strip_prefix("blocks="));
    Ok(word.ok_or("missing PERF blocks")?.parse()?)
}

// counters are 32 bit and wrap
fn check_progress(from: (u32, u32), to: (u32, u32)) -> Result<()> {
    let (pkts, blocks) = (to.0.wrapping_sub(from.0), to.1.wrapping_sub(from.1));
    if pkts == 0 || blocks == 0 {
        return Err(format!("no audio progress: packets +{pkts} blocks +{blocks}, play audio during the soak").into());
    }
    Ok(())
}

fn sample(port: &mut Port, cfg: &HilCfg, baseline: Option<u64>) -> Result<(Status, u64)> {
    let status: Status = port.echo("status")?.parse()?;
    check_codecs(&status.codecs)?;
    let st: Selftest = port.echo("selftest")?.parse()?;
    check_codecs(&st.codecs)?;
    check_restarts(baseline.unwrap_or(st.i2s_restarts), st.i2s_restarts)?;
    if !st.icode {
        return Err("icode alias check failed (icode=0)".into());
    }
    evaluate(status.underruns, status.overruns, cfg)?;
    Ok((status, st.i2s_restarts))
}

pub fn run(port: &mut Port, device: Option<&Device>, cfg: &HilCfg) -> Result<()> {
    let (initial, restarts) = sample(port, cfg, None)?;
    check_pincheck(&port.echo("pincheck")?)?;

    if let Some(hid) = device {
        if initial.slot > 3 {
            return Err(format!("cannot restore invalid slot {}", initial.slot).into());
        }
        // hid slot selection enables eq even if the original slot was bypassed
        let verified = hid.verify_slots(initial.slot);
        let restore = if initial.bypass { "bypass on" } else { "bypass off" };
        port.command(restore).map_err(|e| format!("could not restore bypass: {e}"))?;
        verified?;
        let (restored, _) = sample(port, cfg, Some(restarts))?;
        if restored.slot != initial.slot || restored.bypass != initial.bypass {
            return Err("slot or bypass not restored after HID verification".into());
        }
        println!("HID slots 0..3 verified");
    } else {
        println!("HID slot verification skipped");
    }

    let duration = Duration::from_secs(cfg.soak_secs);
    if !duration.is_zero() {
        let progress = |port: &mut Port| -> Result<(u32, u32)> {
            let (status, _) = sample(port, cfg, Some(restarts))?;
            if !status.usb_stream { return Err("no active USB stream during the soak".into()); }
            Ok((status.pkts, blocks(&port.command("perf")?)?))
        };
        let mut last = progress(port)?;
        let start = Instant::now();
        while start.elapsed() < duration {
            thread::sleep(duration.saturating_sub(start.elapsed()).clamp(Duration::from_millis(100), Duration::from_secs(1)));
            let now = progress(port)?;
            check_progress(last, now)?;
            last = now;
        }
    }
    println!("HIL passed ({}s soak)", cfg.soak_secs);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn inclusive_limits() {
        let cfg = HilCfg { max_underruns: 1, max_overruns: 2, soak_secs: 0 };
        assert!(evaluate(1, 2, &cfg).is_ok());
        assert!(evaluate(2, 0, &cfg).is_err());
        assert!(evaluate(0, 3, &cfg).is_err());
    }

    #[test]
    fn restarts_and_progress() {
        assert!(check_restarts(3, 3).is_ok() && check_restarts(3, 4).is_err() && check_restarts(3, 0).is_err());
        assert!(check_progress((10, 5), (1010, 755)).is_ok());
        assert!(check_progress((u32::MAX, u32::MAX), (3, 2)).is_ok());
        assert!(check_progress((10, 5), (10, 755)).is_err() && check_progress((10, 5), (1010, 5)).is_err());
        assert_eq!(blocks("PERF blocks=42 budget=85333cyc@64MHz\r\n  asrc last= 1").unwrap(), 42);
        assert!(blocks("PERF budget=85333cyc@64MHz").is_err());
    }

    #[test]
    fn both_codecs_required() {
        for (cs42, tas) in [(true, false), (false, true), (false, false), (true, true)] {
            assert_eq!(check_codecs(&Codecs { cs42, tas }).is_ok(), cs42 && tas);
        }
    }
}
