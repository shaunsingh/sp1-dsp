pub mod ble;
pub mod cdc;
mod cfg;
mod hid;
mod hil;
mod peq;
pub mod probe;

pub type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

use cdc::{Port, Status};
use cfg::Config;
use clap::{Args, Parser, Subcommand, ValueEnum};
use hid::Device;
use serde_json::json;
use std::{fmt::Write, path::PathBuf};

#[derive(Parser)]
#[command(version, about)]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

#[derive(Args)]
struct Serial {
    #[arg(long)]
    port: Option<String>,
}

impl Serial {
    fn open(&self) -> Result<Port> { Port::open(self.port.as_deref()) }
}

#[derive(Clone, Copy, ValueEnum)]
enum Toggle { On, Off }

#[derive(Subcommand)]
enum Dyson { Scan }

#[derive(Subcommand)]
enum Command {
    #[command(about = "Validate a Fennel config and inspect the wire reports offline")]
    Eval { file: PathBuf, #[arg(long)] json: bool },
    #[command(about = "Persist configured slots and set live HID and CDC controls")]
    Apply { file: PathBuf, #[command(flatten)] serial: Serial, #[arg(long)] dry_run: bool },
    #[command(about = "Read the live profile (selecting a different slot enables EQ)")]
    Pull { #[arg(long, value_parser = clap::value_parser!(u8).range(0..=3))] slot: Option<u8>, #[arg(long)] json: bool },
    Bypass { state: Toggle },
    #[command(about = "List stock and WalkPlay USB interfaces without opening them")]
    Probe,
    Status(Serial),
    Perf(Serial),
    Pincheck(Serial),
    #[command(about = "Run hardware checks and soak with optional Fennel thresholds")]
    Hil { #[command(flatten)] serial: Serial, #[arg(long)] soak: Option<u64>, #[arg(long)] config: Option<PathBuf> },
    #[command(subcommand)]
    Dyson(Dyson),
}

fn hex(bytes: &[u8]) -> String {
    let mut text = String::with_capacity(bytes.len() * 3);
    for (i, byte) in bytes.iter().enumerate() {
        if i > 0 { text.push(' '); }
        write!(text,"{byte:02X}").unwrap();
    }
    text
}

fn preview(cfg: &Config, json: bool, verbose: bool) -> Result<()> {
    let mut output = serde_json::to_value(cfg)?;
    for (key, p) in &cfg.slots {
        let peak = p.peak();
        let net = peak + p.preamp_db as f64;
        if net > 0.0 { eprintln!("warning: slot {key} exceeds 0 dB by {net:.3} dB"); }
        if json {
            output["slots"][key]["peak-db"] = json!(peak);
            output["slots"][key]["net-peak-db"] = json!(net);
        } else {
            println!("slot {key}: peak {peak:+.3} dB, preamp {:+} dB, net {net:+.3} dB", p.preamp_db);
            if verbose { println!("{}", cfg::to_fennel(p)); }
        }
    }
    if !verbose { return Ok(()); }
    let tx = hid::writes(cfg);
    if json {
        output["wire"] = json!(tx.iter().map(|wire| hex(wire)).collect::<Vec<_>>());
        output["cdc"] = json!(cfg.commands());
        println!("{}", serde_json::to_string_pretty(&output)?);
    } else {
        for wire in tx {
            if wire[2] == 1 { println!("flash: {:?}", hid::decode_flash_eq(&wire[1..])?); }
            println!("hid {}", hex(&wire));
        }
        for cmd in cfg.commands() { println!("cdc {cmd}"); }
    }
    Ok(())
}

fn apply(cfg: &Config, serial: &Serial) -> Result<()> {
    let mut port = serial.open()?;
    let device = Device::open()?;
    port.command("status")?.parse::<Status>()?;
    for wire in hid::writes(cfg) { device.send(&wire)?; }
    for cmd in cfg.commands() { println!("{}", port.command(&cmd)?); }
    let status: Status = port.command("status")?.parse()?;
    if status.slot != cfg.slot || status.bypass != cfg.bypass { return Err("slot or bypass readback mismatch".into()); }
    Ok(())
}

fn pull(slot: Option<u8>, json: bool) -> Result<()> {
    let live = Device::open()?.pull(slot)?;
    if json { println!("{}", serde_json::to_string_pretty(&live)?); }
    else {
        let gain = if live.gain == 0 { "low" } else { "high" };
        let work = if live.class_h == 0 { "auto" } else { "fixed" };
        println!(";; fw {} filter {} balance {:?} mic {} db", live.version, live.dac_filter, live.balance, live.mic_gain);
        println!("{{:slot {0} :gain :{gain} :class-h :{work} :slots {{:{0} {1}}}}}", live.slot, cfg::to_fennel(&live.profile));
    }
    Ok(())
}

fn run(command: Command) -> Result<()> {
    match command {
        Command::Eval { file, json } => preview(&cfg::load(&file)?, json, true),
        Command::Apply { file, serial, dry_run } => {
            let cfg = cfg::load(&file)?;
            preview(&cfg, false, dry_run)?;
            if dry_run { Ok(()) } else { apply(&cfg, &serial) }
        }
        Command::Pull { slot, json } => pull(slot, json),
        Command::Bypass { state } => Device::open()?.bypass(matches!(state, Toggle::On)),
        Command::Probe => probe::probe(),
        Command::Status(serial) => {
            let reply = serial.open()?.command("status")?;
            reply.parse::<Status>()?;
            println!("{reply}");
            Ok(())
        }
        Command::Perf(serial) => {
            let s: Status = serial.open()?.command("status")?.parse()?;
            println!("stream={} packets={} fill={} underruns={} overruns={}",s.usb_stream,s.pkts,s.fill,s.underruns,s.overruns);
            Ok(())
        }
        Command::Pincheck(serial) => {
            let reply = serial.open()?.command("pincheck")?;
            println!("{reply}");
            cdc::check_pincheck(&reply)
        }
        Command::Hil { serial, soak, config } => {
            let mut limits = match config { Some(path) => cfg::load(&path)?.hil, None => cfg::HilCfg::default() };
            if let Some(secs) = soak { limits.soak_secs = secs; }
            hil::run(&mut serial.open()?, Device::find()?.as_ref(), &limits)
        }
        Command::Dyson(Dyson::Scan) => ble::dyson_scan(),
    }
}

fn main() -> std::process::ExitCode {
    match run(Cli::parse().command) {
        Ok(()) => std::process::ExitCode::SUCCESS,
        Err(e) => { eprintln!("sp1: {e}"); std::process::ExitCode::FAILURE }
    }
}
