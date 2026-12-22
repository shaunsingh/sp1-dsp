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

fn sample(port: &mut Port, cfg: &HilCfg) -> Result<Status> {
    let line = port.command("status")?;
    println!("{line}");
    let status: Status = line.parse()?;
    check_codecs(&status.codecs)?;
    evaluate(status.underruns, status.overruns, cfg)?;
    Ok(status)
}

pub fn run(port: &mut Port, device: Option<&Device>, cfg: &HilCfg) -> Result<()> {
    let line = port.command("selftest")?;
    println!("{line}");
    check_codecs(&line.parse::<Selftest>()?.codecs)?;
    let initial = sample(port, cfg)?;
    let pins = port.command("pincheck")?;
    println!("{pins}");
    check_pincheck(&pins)?;

    if let Some(hid) = device {
        if initial.slot > 3 {
            return Err(format!("cannot restore invalid slot {}", initial.slot).into());
        }
        // hid slot selection enables eq even if the original slot was bypassed
        let verified = hid.verify_slots(initial.slot);
        let restore = if initial.bypass { "bypass on" } else { "bypass off" };
        port.command(restore).map_err(|e| format!("could not restore bypass: {e}"))?;
        verified?;
        let restored = sample(port, cfg)?;
        if restored.slot != initial.slot || restored.bypass != initial.bypass {
            return Err("slot or bypass not restored after HID verification".into());
        }
        println!("HID slots 0..3 verified");
    } else {
        println!("HID slot verification skipped");
    }

    let duration = Duration::from_secs(cfg.soak_secs);
    let start = Instant::now();
    while start.elapsed() < duration {
        thread::sleep(duration.saturating_sub(start.elapsed()).min(Duration::from_secs(1)));
        sample(port, cfg)?;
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
    fn both_codecs_required() {
        for (cs42, tas) in [(true, false), (false, true), (false, false), (true, true)] {
            assert_eq!(check_codecs(&Codecs { cs42, tas }).is_ok(), cs42 && tas);
        }
    }
}
