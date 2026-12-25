use crate::{Result, cdc};
use clap::Args;
use serde::Deserialize;
use serde_json::{Value, json};
use std::fmt::Write as _;
use std::io::{BufRead, IsTerminal, Write as _};
use std::path::{Path, PathBuf};
use std::time::Duration;

const HOST: &str = "https://appapi.cp.dyson.com";
// constant of the public android client, not a user secret
const API_AUTH_CODE: &str = "80541406";

#[derive(Args)]
pub struct LoginArgs {
    #[arg(long, help = "MyDyson account email, asked for when omitted")]
    email: Option<String>,
    #[arg(long, default_value = "US", value_parser = country, help = "Two letter country code of the account")]
    country: String,
    #[arg(long, help = "Serial number of the headset, needed with more than one Dyson Zone")]
    serial: Option<String>,
    #[arg(long, help = "Read accountId and ltk from a JSON file instead of signing in")]
    from_file: Option<PathBuf>,
    #[arg(long, help = "Print the set commands with the secrets instead of storing them")]
    pub print_only: bool,
    #[arg(long, help = "Store the secrets without opening the control link")]
    pub no_connect: bool,
}

// no Debug, the fields must not end up in a message
pub struct Keys {
    pub account: String,
    pub ltk: String,
}

impl Keys {
    fn new(account: &str, ltk: &str) -> Result<Self> {
        let ltk: String = ltk.chars().filter(|c| *c != ':' && !c.is_whitespace()).collect();
        Ok(Self {
            account: cdc::secret(account).map_err(|e| format!("account id: {e}"))?.to_ascii_lowercase(),
            ltk: cdc::secret(&ltk).map_err(|e| format!("ltk: {e}"))?.to_ascii_lowercase(),
        })
    }
}

#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct Entry {
    serial_number: Option<String>,
    name: Option<String>,
    model: Option<String>,
    r#type: Option<String>,
}

impl Entry {
    fn serial(&self) -> Option<&str> {
        self.serial_number.as_deref().map(str::trim).filter(|s| !s.is_empty())
    }

    fn zone(&self) -> bool {
        let is = |field: &Option<String>, want: &str| field.as_ref().is_some_and(|s| s.trim().eq_ignore_ascii_case(want));
        is(&self.r#type, "571") || is(&self.model, "WP01")
    }
}

fn country(text: &str) -> std::result::Result<String, String> {
    let code = text.trim();
    if code.len() != 2 || !code.bytes().all(|b| b.is_ascii_alphabetic()) {
        return Err("expected a two letter country code".to_owned());
    }
    Ok(code.to_ascii_uppercase())
}

fn pick<'a>(devices: &'a [Entry], serial: Option<&str>) -> Result<&'a str> {
    if let Some(want) = serial.map(str::trim) {
        return devices.iter().filter_map(Entry::serial).find(|s| s.eq_ignore_ascii_case(want))
            .ok_or_else(|| format!("no device with serial {want:?} on this account").into());
    }
    let zones: Vec<_> = devices.iter().filter(|d| d.zone()).filter_map(|d| Some((d.serial()?, d))).collect();
    match zones.as_slice() {
        [] => Err("no Dyson Zone on this account".into()),
        [(serial, _)] => Ok(serial),
        _ => {
            let list: Vec<_> = zones.iter()
                .map(|(serial, d)| format!("{serial} ({:?})", d.name.as_deref().unwrap_or("unnamed"))).collect();
            Err(format!("more than one Dyson Zone, choose with --serial: {}", list.join(", ")).into())
        }
    }
}

fn encode(segment: &str) -> String {
    let mut out = String::with_capacity(segment.len());
    for b in segment.bytes() {
        if b.is_ascii_alphanumeric() || b"-._~".contains(&b) { out.push(b as char); }
        else { write!(out, "%{b:02X}").unwrap(); }
    }
    out
}

// serde errors can quote the value, so only the position is passed on
fn parse(text: &str) -> Result<Value> {
    serde_json::from_str(text).map_err(|e| format!("invalid json at line {}", e.line()).into())
}

fn field<'a>(data: &'a Value, name: &str) -> Result<&'a str> {
    data[name].as_str().ok_or_else(|| format!("no {name} text in the json").into())
}

fn from_json(text: &str) -> Result<Keys> {
    let data = parse(text)?;
    let account = if data["accountId"].is_null() && !data["account"].is_null() { "account" } else { "accountId" };
    Keys::new(field(&data, account)?, field(&data, "ltk")?)
}

fn from_file(path: &Path) -> Result<Keys> {
    std::fs::read_to_string(path).map_err(Into::into).and_then(|text| from_json(&text))
        .map_err(|e| format!("{}: {e}", path.display()).into())
}

struct Reply {
    step: &'static str,
    status: ureq::http::StatusCode,
    body: String,
}

impl Reply {
    // the body may repeat what was sent, so it stays out of the error
    fn ok(self) -> Result<Self> {
        if self.status.is_success() { Ok(self) }
        else { Err(format!("dyson cloud, {}: http {}", self.step, self.status.as_u16()).into()) }
    }

    fn json(&self) -> Result<Value> {
        parse(&self.body).map_err(|e| format!("dyson cloud, {}: {e}", self.step).into())
    }

    fn text(&self, name: &str) -> Result<String> {
        field(&self.json()?, name).map(str::to_owned).map_err(|e| format!("dyson cloud, {}: {e}", self.step).into())
    }
}

struct Cloud<'a> {
    agent: ureq::Agent,
    host: &'a str,
}

impl<'a> Cloud<'a> {
    fn new(host: &'a str) -> Self {
        // a redirect would carry the password to another address
        let agent = ureq::Agent::config_builder()
            .user_agent("android client").accept("application/json")
            .http_status_as_error(false).max_redirects(0)
            .timeout_global(Some(Duration::from_secs(30)))
            .build().new_agent();
        Self { agent, host }
    }

    fn get(&self, step: &'static str, path: &str, headers: &[(&str, &str)]) -> Result<Reply> {
        let mut req = self.agent.get(format!("{}{path}", self.host));
        for (name, value) in headers { req = req.header(*name, *value); }
        reply(step, req.call())
    }

    fn post(&self, step: &'static str, path: &str, body: &Value) -> Result<Reply> {
        reply(step, self.agent.post(format!("{}{path}", self.host)).send_json(body))?.ok()
    }

    fn login(&self, email: &str, country: &str, serial: Option<&str>, ask: impl FnOnce() -> Result<(String, String)>) -> Result<Keys> {
        let version = self.get("version check", "/v1/provisioningservice/application/Android/version", &[]);
        if let Err(e) = version.and_then(Reply::ok) { eprintln!("note: {e}"); }

        let user = "/v3/userregistration/email";
        let query = format!("country={country}&culture=en-{country}");
        self.post("account check", &format!("{user}/userstatus?country={country}"), &json!({ "email": email }))?;
        let challenge = self.post("code request", &format!("{user}/auth?{query}"), &json!({ "email": email }))?
            .text("challengeId")?;
        let (code, password) = ask()?;
        let session = self.post("code and password check", &format!("{user}/verify?{query}"), &json!({
            "challengeId": challenge, "email": email, "otpCode": code, "password": password,
        }))?;
        let account = session.text("account")?;
        let bearer = format!("Bearer {}", session.text("token")?);
        let auth = ("Authorization", bearer.as_str());

        let mut manifest = self.get("device list", "/v3/manifest", &[auth])?;
        if manifest.status.is_client_error() {
            manifest = self.get("device list", "/v2/provisioningservice/manifest", &[auth])?;
        }
        let manifest = manifest.ok()?;
        let devices: Vec<Entry> = serde_json::from_value(manifest.json()?)
            .map_err(|_| "dyson cloud, device list: unexpected json")?;
        let serial = pick(&devices, serial)?;

        let path = format!("/v1/lec/{}/ltk", encode(serial));
        let ltk = self.get("key request", &path, &[auth, ("X-Dyson-ApiAuthCode", API_AUTH_CODE)])?.ok()?.text("ltk")?;
        Keys::new(&account, &ltk)
    }
}

fn reply(step: &'static str, sent: std::result::Result<ureq::http::Response<ureq::Body>, ureq::Error>) -> Result<Reply> {
    let mut res = sent.map_err(|e| format!("dyson cloud, {step}: {e}"))?;
    let body = res.body_mut().read_to_string().map_err(|e| format!("dyson cloud, {step}: {e}"))?;
    Ok(Reply { step, status: res.status(), body })
}

fn read_line(mut input: impl BufRead) -> Result<String> {
    let mut line = String::new();
    input.read_line(&mut line)?;
    let len = line.strip_suffix('\n').map_or(line.len(), |s| s.strip_suffix('\r').unwrap_or(s).len());
    line.truncate(len);
    Ok(line)
}

fn required(name: &str, text: String) -> Result<String> {
    if text.is_empty() { Err(format!("no {name} given").into()) } else { Ok(text) }
}

// prompts use stderr so stdout only holds results
fn prompt(name: &str) -> Result<String> {
    eprint!("{name}: ");
    std::io::stderr().flush()?;
    required(name, read_line(std::io::stdin().lock())?.trim().to_owned())
}

fn prompt_password() -> Result<String> {
    let name = "MyDyson password";
    let text = if std::io::stdin().is_terminal() { rpassword::prompt_password(format!("{name}: "))? }
        else { read_line(std::io::stdin().lock())? };
    required(name, text)
}

impl LoginArgs {
    pub fn keys(&self) -> Result<Keys> {
        if let Some(path) = &self.from_file { return from_file(path); }
        let email = match &self.email {
            Some(email) => required("email", email.trim().to_owned())?,
            None => prompt("email")?,
        };
        Cloud::new(HOST).login(&email, &self.country, self.serial.as_deref(), || {
            eprintln!("check your email for the 6-digit code from dyson");
            Ok((prompt("code")?, prompt_password()?))
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::{BufReader, Read};
    use std::net::TcpListener;

    const GUID: &str = "00112233-4455-6677-8899-AABBCCDDEEFF";
    const ACCOUNT: &str = "00112233445566778899aabbccddeeff";
    const LTK: &str = "0f0e0d0c0b0a09080706050403020100";

    fn fail<T>(res: Result<T>) -> String { res.err().unwrap().to_string() }

    fn devices(list: &Value) -> Vec<Entry> { Vec::deserialize(list).unwrap() }

    #[test]
    fn account_ids() {
        for good in [GUID, ACCOUNT, &format!(" {GUID}\n")] {
            assert_eq!(Keys::new(good, LTK).unwrap().account, ACCOUNT);
        }
        for bad in ["", "-", &GUID[1..], &format!("{GUID}0"), &GUID.replace('F', "G"), &GUID.replace('-', ":")] {
            assert_eq!(fail(Keys::new(bad, LTK)), "account id: expected 32 hex digits");
        }
    }

    #[test]
    fn long_term_keys() {
        let upper = LTK.to_ascii_uppercase();
        let pairs: Vec<_> = upper.as_bytes().chunks(2).map(|b| std::str::from_utf8(b).unwrap()).collect();
        for good in [LTK.to_owned(), upper.clone(), pairs.join("-"), pairs.join(":"), pairs.join(" "), format!("\t{upper}\r\n")] {
            assert_eq!(Keys::new(ACCOUNT, &good).unwrap().ltk, LTK);
        }
        for bad in ["", &LTK[2..], &format!("{LTK}00"), &LTK.replace('f', "g"), &pairs.join("_"), &format!("0x{}", &LTK[2..])] {
            assert_eq!(fail(Keys::new(ACCOUNT, bad)), "ltk: expected 32 hex digits");
        }
    }

    #[test]
    fn country_codes() {
        assert_eq!(country(" gb ").unwrap(), "GB");
        for bad in ["", "U", "USA", "U1", "é", "&a"] { assert!(country(bad).is_err(), "{bad}"); }
    }

    #[test]
    fn device_choice() {
        let fan = json!({ "serialNumber": "TEST-FAN-1", "name": "fan", "type": "527", "model": "TP07", "category": "ec" });
        let zone = json!({ "serialNumber": " TEST-ZONE-1 ", "name": "zone one", "type": "571", "model": null });
        let other = json!({ "serialNumber": "TEST-ZONE-2", "name": "zone two", "model": "wp01", "connectionCategory": "lecOnly" });
        let nameless = json!({ "type": "571" });

        assert_eq!(pick(&devices(&json!([fan, zone, nameless])), None).unwrap(), "TEST-ZONE-1");
        assert_eq!(pick(&devices(&json!([other, fan])), None).unwrap(), "TEST-ZONE-2");

        let all = devices(&json!([fan, zone, other]));
        assert_eq!(pick(&all, Some(" test-zone-2 ")).unwrap(), "TEST-ZONE-2");
        assert_eq!(pick(&all, Some("test-fan-1")).unwrap(), "TEST-FAN-1");
        assert_eq!(fail(pick(&all, Some("TEST-ZONE"))), "no device with serial \"TEST-ZONE\" on this account");
        assert_eq!(fail(pick(&all, None)),
            "more than one Dyson Zone, choose with --serial: TEST-ZONE-1 (\"zone one\"), TEST-ZONE-2 (\"zone two\")");
        for none in [json!([]), json!([fan]), json!([nameless])] {
            assert_eq!(fail(pick(&devices(&none), None)), "no Dyson Zone on this account");
        }
    }

    #[test]
    fn key_files() {
        for name in ["accountId", "account"] {
            let keys = from_json(&json!({ name: GUID, "ltk": LTK.to_ascii_uppercase(), "serial": "TEST" }).to_string()).unwrap();
            assert_eq!((keys.account.as_str(), keys.ltk.as_str()), (ACCOUNT, LTK));
        }
        for (bad, want) in [
            (json!({ "ltk": LTK }), "no accountId text in the json"),
            (json!({ "account": GUID }), "no ltk text in the json"),
            (json!({ "account": 7, "ltk": LTK }), "no account text in the json"),
            (json!([GUID, LTK]), "no accountId text in the json"),
            (json!({ "accountId": "00", "ltk": LTK }), "account id: expected 32 hex digits"),
            (json!({ "accountId": GUID, "ltk": "00" }), "ltk: expected 32 hex digits"),
        ] {
            assert_eq!(fail(from_json(&bad.to_string())), want);
        }
        assert_eq!(fail(from_json(&format!("{{\"ltk\": {LTK}"))), "invalid json at line 1");
        assert!(fail(from_file(Path::new("missing.json"))).starts_with("missing.json: "));
    }

    #[test]
    fn path_segments() {
        assert_eq!(encode("aZ09-._~"), "aZ09-._~");
        assert_eq!(encode("a b/c+d#e%f?é"), "a%20b%2Fc%2Bd%23e%25f%3F%C3%A9");
    }

    #[test]
    fn typed_lines() {
        for (input, want) in [(" p w \r\n", " p w "), ("pw\n\n", "pw"), ("pw\r", "pw\r"), ("pw", "pw"), ("", "")] {
            assert_eq!(read_line(input.as_bytes()).unwrap(), want);
        }
        assert_eq!(fail(required("code", String::new())), "no code given");
    }

    // answers one request per entry and returns what was asked
    fn serve(replies: Vec<(u16, Value)>) -> (String, std::thread::JoinHandle<Vec<(String, String)>>) {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let host = format!("http://{}", listener.local_addr().unwrap());
        let server = std::thread::spawn(move || replies.into_iter().map(|(status, body)| {
            let (stream, _) = listener.accept().unwrap();
            let mut reader = BufReader::new(&stream);
            let mut head = String::new();
            while !head.ends_with("\r\n\r\n") { assert!(reader.read_line(&mut head).unwrap() > 0); }
            let len = head.to_ascii_lowercase().lines()
                .find_map(|l| l.strip_prefix("content-length: ")?.parse().ok()).unwrap_or(0);
            let mut sent = vec![0; len];
            reader.read_exact(&mut sent).unwrap();
            let body = body.to_string();
            write!(&stream, "HTTP/1.1 {status} Test\r\nLocation: /elsewhere\r\nConnection: close\r\nContent-Length: {}\r\n\r\n{body}", body.len()).unwrap();
            (head, String::from_utf8(sent).unwrap())
        }).collect());
        (host, server)
    }

    fn sign_in(host: &str) -> Result<Keys> {
        Cloud::new(host).login("user@example.com", "GB", None, || Ok(("012345".to_owned(), " test pass ".to_owned())))
    }

    #[test]
    fn cloud_flow() {
        let (host, server) = serve(vec![
            (503, json!({})),
            (200, json!({ "accountStatus": "ACTIVE" })),
            (200, json!({ "challengeId": "test-challenge" })),
            (200, json!({ "token": "test-bearer", "account": GUID })),
            (404, json!({})),
            (200, json!([{ "serialNumber": "TEST/ZONE 1", "type": "571" }])),
            (200, json!({ "ltk": LTK.to_ascii_uppercase() })),
        ]);
        let keys = sign_in(&host).unwrap();
        assert_eq!((keys.account.as_str(), keys.ltk.as_str()), (ACCOUNT, LTK));

        let seen = server.join().unwrap();
        let lines: Vec<_> = seen.iter().map(|(head, _)| head.lines().next().unwrap().trim_end_matches(" HTTP/1.1")).collect();
        assert_eq!(lines, [
            "GET /v1/provisioningservice/application/Android/version",
            "POST /v3/userregistration/email/userstatus?country=GB",
            "POST /v3/userregistration/email/auth?country=GB&culture=en-GB",
            "POST /v3/userregistration/email/verify?country=GB&culture=en-GB",
            "GET /v3/manifest",
            "GET /v2/provisioningservice/manifest",
            "GET /v1/lec/TEST%2FZONE%201/ltk",
        ]);
        for (i, (head, _)) in seen.iter().enumerate() {
            let head = head.to_ascii_lowercase();
            assert!(head.contains("\r\nuser-agent: android client\r\n") && head.contains("\r\naccept: application/json\r\n"));
            assert_eq!(head.contains("\r\nauthorization: bearer test-bearer\r\n"), i >= 4);
            assert_eq!(head.contains("\r\nx-dyson-apiauthcode: 80541406\r\n"), i == 6);
        }
        let email = json!({ "email": "user@example.com" });
        assert_eq!([parse(&seen[1].1).unwrap(), parse(&seen[2].1).unwrap()], [email.clone(), email]);
        assert_eq!(parse(&seen[3].1).unwrap(), json!({
            "challengeId": "test-challenge", "email": "user@example.com", "otpCode": "012345", "password": " test pass ",
        }));
    }

    #[test]
    fn cloud_errors() {
        let echo = json!({ "message": "test pass test-bearer", "ltk": LTK });
        let start = [(200, json!({})), (200, json!({})), (200, json!({ "challengeId": "c" }))];
        let session = (200, json!({ "token": "test-bearer", "account": GUID }));
        let zone = (200, json!([{ "serialNumber": "TEST-1", "type": "571" }]));
        for (tail, want) in [
            (vec![(401, echo.clone())], "code and password check: http 401"),
            (vec![(307, echo.clone())], "code and password check: http 307"),
            (vec![(200, echo.clone())], "code and password check: no account text in the json"),
            (vec![session.clone(), (500, echo.clone())], "device list: http 500"),
            (vec![session.clone(), (403, echo.clone()), (403, echo.clone())], "device list: http 403"),
            (vec![session.clone(), (200, echo.clone())], "device list: unexpected json"),
            (vec![session.clone(), zone.clone(), (403, echo)], "key request: http 403"),
            (vec![session, zone, (200, json!({}))], "key request: no ltk text in the json"),
        ] {
            let (host, server) = serve(start.iter().cloned().chain(tail).collect());
            assert_eq!(fail(sign_in(&host)), format!("dyson cloud, {want}"));
            server.join().unwrap();
        }
    }
}
