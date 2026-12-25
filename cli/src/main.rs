mod ble;
pub mod cdc;
mod cfg;
mod dysoncloud;
mod hcd;
mod hid;
mod hil;
mod peq;
mod probe;

pub type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

use cdc::{Port, Status};
use cfg::{Config, UsbMode};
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
enum Atmos {
    Status(Serial),
    #[command(about = "Pick the surround slot, 1 is 5.1, 2 is 5.1.2, 3 is 7.1 and 4 is 5.1.2 with your own distances")]
    Slot { #[arg(value_parser = clap::value_parser!(u8).range(1..=4))] slot: u8, #[command(flatten)] serial: Serial },
    Target { #[arg(value_parser = ["dolby", "apple"])] target: String, #[command(flatten)] serial: Serial },
}

#[derive(Subcommand)]
enum Dyson {
    Scan,
    #[command(about = "Sign in to the Dyson cloud and store the pairing key and account id")]
    Login { #[command(flatten)] login: dysoncloud::LoginArgs, #[command(flatten)] serial: Serial },
    Status(Serial),
    #[command(about = "Store the pairing key of the headset, 32 hex digits")]
    SetLtk { ltk: String, #[command(flatten)] serial: Serial },
    ClearLtk(Serial),
    #[command(about = "Store the account id the headset is registered to, 32 hex digits or a guid")]
    SetAccount { account: String, #[command(flatten)] serial: Serial },
    ClearAccount(Serial),
    #[command(about = "Open the control link, dyson status tells how it went")]
    Connect(Serial),
    Disconnect(Serial),
    #[command(about = "Keep the headset EQ on enhanced while the SP1 PEQ is active")]
    EqLock { state: Toggle, #[command(flatten)] serial: Serial },
}

#[derive(Args)]
struct BtRole {
    #[arg(value_parser = ["pair", "connect", "off"])]
    action: String,
    #[command(flatten)]
    serial: Serial,
}

#[derive(Subcommand)]
enum Bt {
    Status(Serial),
    Caps(Serial),
    Source(BtRole),
    Sink(BtRole),
    #[command(about = "Query or select the headset SBC codec mode")]
    Codec {
        #[arg(value_parser = ["auto", "xq", "js51"])]
        mode: Option<String>,
        #[command(flatten)]
        serial: Serial,
    },
    #[command(about = "Check and upload a RAM image or erase the stored image")]
    LoadHcd {
        #[arg(required_unless_present = "erase", conflicts_with = "erase")]
        file: Option<PathBuf>,
        #[arg(long)]
        erase: bool,
        #[arg(long, conflicts_with = "erase", help = "Validate and hash the file without opening a port")]
        preflight_only: bool,
        #[command(flatten)]
        serial: Serial,
    },
}

#[derive(Subcommand)]
enum Loudness {
    Adaptive { #[arg(value_parser = ["on", "off"])] state: String, #[command(flatten)] serial: Serial },
    Ref { spl: String, #[command(flatten)] serial: Serial },
}

#[derive(Subcommand)]
enum Command {
    #[command(about = "Validate a Fennel config and inspect the wire reports offline")]
    Eval { file: PathBuf, #[arg(long)] json: bool, #[arg(long, value_enum, default_value_t)] usb_mode: UsbMode },
    #[command(about = "Persist configured slots and set live HID and CDC controls")]
    Apply { file: PathBuf, #[command(flatten)] serial: Serial, #[arg(long)] dry_run: bool,
        #[arg(long, value_enum, default_value_t, requires = "dry_run", help = "USB mode to name in the preview, the commands are the same in all of them")] usb_mode: UsbMode },
    #[command(about = "Read the live profile (selecting a different slot enables EQ)")]
    Pull { #[arg(long, value_parser = clap::value_parser!(u8).range(0..=3))] slot: Option<u8>, #[arg(long)] json: bool },
    Bypass { state: Toggle },
    #[command(about = "List stock and WalkPlay USB interfaces without opening them")]
    Probe,
    Status(Serial),
    Perf(Serial),
    Pincheck(Serial),
    #[command(about = "Query or persist USB UAC2 channel mode, a change reconnects USB without a restart")]
    UsbMode { #[arg(value_parser = ["2.0", "5.1", "5.1.2", "7.1"])] mode: Option<String>, #[command(flatten)] serial: Serial },
    #[command(about = "Run hardware checks and soak with optional Fennel thresholds")]
    Hil { #[command(flatten)] serial: Serial, #[arg(long)] soak: Option<u64>, #[arg(long)] config: Option<PathBuf> },
    #[command(subcommand)]
    Atmos(Atmos),
    #[command(subcommand)]
    Dyson(Dyson),
    #[command(subcommand)]
    Bt(Bt),
    #[command(subcommand)]
    Loudness(Loudness),
    #[command(about = "Side LEDs that move with the music")]
    Visualizer { #[arg(value_parser = ["on", "off", "status"])] state: String, #[command(flatten)] serial: Serial },
}

fn mask(text: &str) -> String {
    let mut bytes = text.as_bytes().to_vec();
    for (i, addr) in text.as_bytes().windows(17).enumerate() {
        if matches!(addr[2], b':' | b'-') && addr.iter().enumerate().all(|(j, b)| {
            if j % 3 == 2 { *b == addr[2] } else { b.is_ascii_hexdigit() }
        }) {
            for octet in bytes[i..i + 12].as_chunks_mut::<3>().0 { octet[..2].fill(b'X'); }
        }
    }
    // compact addresses need a field name to distinguish them from raw codec bytes
    let lower = text.to_ascii_lowercase();
    for key in ["addr=", "bda=", "peer=", "mac="] {
        for (i, _) in lower.match_indices(key) {
            let start = i + key.len();
            let val = &lower[start..];
            let start = start + if val.starts_with("0x") { 2 } else { 0 };
            if lower[start..].bytes().take_while(u8::is_ascii_hexdigit).count() == 12 {
                bytes[start..start + 8].fill(b'X');
            }
        }
    }
    String::from_utf8(bytes).unwrap()
}

fn hex(bytes: &[u8]) -> String {
    let mut text = String::with_capacity(bytes.len() * 3);
    for (i, byte) in bytes.iter().enumerate() {
        if i > 0 { text.push(' '); }
        write!(text,"{byte:02X}").unwrap();
    }
    text
}

fn preview(cfg: &Config, usb: UsbMode, json: bool, verbose: bool) -> Result<()> {
    let mut output = if json { serde_json::to_value(cfg)? } else { serde_json::Value::Null };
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
        output["wire"] = tx.iter().map(|wire| hex(wire)).collect();
        output["usb-mode"] = json!(usb);
        output["cdc"] = json!(cfg.commands().into_iter().chain(cfg.slot_command()).collect::<Vec<_>>());
        println!("{output:#}");
    } else {
        for wire in tx {
            if wire[2] == 1 { println!("flash: {:?}", hid::decode_flash_eq(&wire[1..])?); }
            println!("hid {}", hex(&wire));
        }
        println!("usb mode {usb}");
        for cmd in cfg.commands().into_iter().chain(cfg.slot_command()) { println!("cdc {cmd}"); }
    }
    Ok(())
}

fn apply(cfg: &Config, serial: &Serial) -> Result<()> {
    if let Some(path) = &cfg.bt.hcd {
        let image = hcd::Image::read(path)?;
        image.describe();
        eprintln!("note: run `spcli bt load-hcd {}` to store controller image", path.display());
    }
    let mut port = serial.open()?;
    let device = Device::open()?;
    port.command("status")?.parse::<Status>()?;
    for wire in hid::writes(cfg) { device.send(&wire)?; }
    for cmd in cfg.commands() { port.echo(&cmd)?; }
    let status: Status = port.command("status")?.parse()?;
    let active_route = status.route.unwrap_or(status.out);
    let (want_slot, want_bypass) = cfg.expected_active(active_route);
    if status.slot != want_slot || status.bypass != want_bypass {
        return Err("slot or bypass readback mismatch".into());
    }
    if let Some(cmd) = cfg.slot_command() { port.echo(&cmd)?; }
    Ok(())
}

fn dyson_login(login: &dysoncloud::LoginArgs, serial: &Serial) -> Result<()> {
    let keys = login.keys()?;
    if login.print_only {
        eprintln!("warning: the ltk below is secret, anyone who has it can control the headset");
        println!("spcli dyson set-ltk {}\nspcli dyson set-account {}", keys.ltk, keys.account);
        return Ok(());
    }
    let mut port = serial.open()?;
    port.echo(&format!("dyson ltk {}", keys.ltk))?;
    port.echo(&format!("dyson account {}", keys.account))?;
    if !login.no_connect {
        port.echo("dyson connect")?;
        port.echo("dyson status")?;
    }
    Ok(())
}

fn pull(slot: Option<u8>, json: bool) -> Result<()> {
    let live = Device::open()?.pull(slot)?;
    if json { println!("{}", serde_json::to_string_pretty(&live)?); }
    else {
        let gain = if live.gain == 0 { "low" } else { "high" };
        let work = if live.class_h == 0 { "auto" } else { "fixed" };
        println!(";; fw {} filter {} balance {:?} mic {} db", live.version, live.dac_filter, live.balance, live.mic_gain);
        println!("(local {{: peq : pk : ls : hs : lp : hp}} sp1)");
        println!("{{:slot {0} :gain :{gain} :class-h :{work} :slots {{:{0} {1}}}}}", live.slot, cfg::to_fennel(&live.profile));
    }
    Ok(())
}

fn run(command: Command) -> Result<()> {
    match command {
        Command::Eval { file, json, usb_mode } => preview(&cfg::load(&file)?, usb_mode, json, true)?,
        Command::Apply { file, serial, dry_run, usb_mode } => {
            let cfg = cfg::load(&file)?;
            preview(&cfg, usb_mode, false, dry_run)?;
            if !dry_run { apply(&cfg, &serial)?; }
        }
        Command::Pull { slot, json } => pull(slot, json)?,
        Command::Bypass { state } => Device::open()?.bypass(matches!(state, Toggle::On))?,
        Command::Probe => probe::probe()?,
        Command::Status(serial) => {
            let reply = serial.open()?.command("status")?;
            reply.parse::<Status>()?;
            println!("{}", mask(&reply));
        }
        Command::Perf(serial) => { serial.open()?.echo("perf")?; }
        Command::Pincheck(serial) => cdc::check_pincheck(&serial.open()?.echo("pincheck")?)?,
        Command::UsbMode { mode, serial } => {
            let cmd = mode.map_or_else(|| "usb mode".to_owned(), |m| format!("usb mode {m}"));
            serial.open()?.echo(&cmd)?;
        }
        Command::Hil { serial, soak, config } => {
            let mut limits = match config { Some(path) => cfg::load(&path)?.hil, None => cfg::HilCfg::default() };
            if let Some(secs) = soak { limits.soak_secs = secs; }
            hil::run(&mut serial.open()?, Device::find()?.as_ref(), &limits)?;
        }
        Command::Atmos(Atmos::Status(serial)) => { serial.open()?.echo("atmos status")?; }
        Command::Atmos(Atmos::Slot { slot, serial }) => { serial.open()?.echo(&format!("atmos slot {slot}"))?; }
        Command::Visualizer { state, serial } => { serial.open()?.echo(&format!("visualizer {state}"))?; }
        Command::Atmos(Atmos::Target { target, serial }) => {
            serial.open()?.echo(&format!("atmos target {target}"))?;
        }
        Command::Dyson(Dyson::Scan) => ble::dyson_scan()?,
        Command::Dyson(Dyson::Login { login, serial }) => dyson_login(&login, &serial)?,
        Command::Dyson(Dyson::Status(serial)) => { serial.open()?.echo("dyson status")?; }
        Command::Dyson(Dyson::SetLtk { ltk, serial }) => {
            let cmd = format!("dyson ltk {}", cdc::secret(&ltk)?);
            serial.open()?.echo(&cmd)?;
        }
        Command::Dyson(Dyson::ClearLtk(serial)) => { serial.open()?.echo("dyson ltk clear")?; }
        Command::Dyson(Dyson::SetAccount { account, serial }) => {
            let cmd = format!("dyson account {}", cdc::secret(&account)?);
            serial.open()?.echo(&cmd)?;
        }
        Command::Dyson(Dyson::ClearAccount(serial)) => { serial.open()?.echo("dyson account clear")?; }
        Command::Dyson(Dyson::Connect(serial)) => { serial.open()?.echo("dyson connect")?; }
        Command::Dyson(Dyson::Disconnect(serial)) => { serial.open()?.echo("dyson disconnect")?; }
        Command::Dyson(Dyson::EqLock { state, serial }) => {
            serial.open()?.echo(cdc::dyson_eq_lock(matches!(state, Toggle::On)))?;
        }
        Command::Bt(Bt::Status(serial)) => { serial.open()?.echo("bt status")?; }
        Command::Bt(Bt::Caps(serial)) => { serial.open()?.echo("bt caps")?; }
        Command::Bt(Bt::Source(role)) => { role.serial.open()?.echo(&format!("bt source {}", role.action))?; }
        Command::Bt(Bt::Sink(role)) => { role.serial.open()?.echo(&format!("bt sink {}", role.action))?; }
        Command::Bt(Bt::Codec { mode, serial }) => {
            let cmd = mode.map_or_else(|| "bt codec".to_owned(), |m| format!("bt codec {m}"));
            serial.open()?.echo(&cmd)?;
        }
        Command::Bt(Bt::LoadHcd { file, erase, preflight_only, serial }) => {
            if erase {
                let reply = serial.open()?.command("bt load-hcd erase")?;
                hcd::ack(&reply)?;
                println!("{}", mask(&reply));
            } else {
                let image = hcd::Image::read(&file.ok_or("missing HCD file")?)?;
                image.describe();
                if !preflight_only {
                    let mut port = serial.open()?;
                    image.upload(|cmd| port.command(cmd))?;
                }
            }
        }
        Command::Loudness(Loudness::Adaptive { state, serial }) => {
            serial.open()?.echo(&format!("loudness adaptive {state}"))?;
        }
        Command::Loudness(Loudness::Ref { spl, serial }) => {
            let cmd = format!("loudness ref {spl}");
            cdc::validate(&cmd)?;
            serial.open()?.echo(&cmd)?;
        }
    }
    Ok(())
}

fn main() -> std::process::ExitCode {
    let cli = match Cli::try_parse() {
        Ok(cli) => cli,
        Err(e) if e.use_stderr() => {
            eprint!("{}", mask(&e.to_string()));
            return std::process::ExitCode::from(e.exit_code() as u8);
        }
        Err(e) => e.exit(),
    };
    match run(cli.command) {
        Ok(()) => std::process::ExitCode::SUCCESS,
        Err(e) => { eprintln!("sp1: {}", mask(&e.to_string())); std::process::ExitCode::FAILURE }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn masked_peers() {
        let addr = ["02", "00", "00", "00", "aB", "CD"];
        let reply = format!("BT peer={} bond={} bd_addr={} raw=000102030405", addr.join(":"), addr.join("-"), addr.concat());
        assert_eq!(mask(&reply), "BT peer=XX:XX:XX:XX:aB:CD bond=XX-XX-XX-XX-aB-CD bd_addr=XXXXXXXXaBCD raw=000102030405");
        assert_eq!(mask("é already XX:XX:XX:XX:00:00"), "é already XX:XX:XX:XX:00:00");
    }

    #[test]
    fn cli_actions() {
        for args in [
            "bt status", "bt caps", "bt source pair", "bt sink connect --port test",
            "bt load-hcd file", "bt load-hcd --erase", "bt load-hcd file --preflight-only",
            "atmos slot 1", "atmos slot 4 --port test", "visualizer on", "visualizer off", "visualizer status --port test", "usb-mode 5.1.2",
            "loudness adaptive on", "loudness adaptive off", "loudness ref 120",
            "dyson status", "dyson set-ltk 00", "dyson clear-ltk", "dyson set-account 00", "dyson clear-account",
            "dyson connect --port test", "dyson disconnect", "dyson login",
            "dyson eq-lock on", "dyson eq-lock off --port test",
            "dyson login --email user@example.com --country gb --serial TEST-1 --no-connect --port test",
            "dyson login --from-file keys.json --print-only",
        ] {
            Cli::try_parse_from(std::iter::once("spcli").chain(args.split(' '))).unwrap();
        }
        for args in [
            "bt source on", "bt sink", "bt load-hcd", "bt load-hcd file --erase",
            "bt load-hcd --erase --preflight-only", "bt load-hcd --preflight-only", "loudness adaptive yes",
            "dyson set-ltk", "dyson set-account", "dyson clear-ltk 00",
            "dyson eq-lock", "dyson eq-lock yes", "dyson eq-lock true",
            "atmos slot", "atmos slot 0", "atmos slot 5", "visualizer", "visualizer yes",
            "dyson login --country usa", "dyson login --from-file",
        ] {
            assert!(Cli::try_parse_from(std::iter::once("spcli").chain(args.split(' '))).is_err(), "{args}");
        }
    }
}
