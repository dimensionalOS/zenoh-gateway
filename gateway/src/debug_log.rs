//! The debug recorder ([`crate::ServerBuilder::debug_log`]): when on, each connection's state every second, the
//! events that change it, the host's network (Wi-Fi signal, interface and UDP counters, load), and what each page
//! records on its side, as JSON lines in one file. `flag` lines mark what shouldn't happen (lag on a local network,
//! a late heartbeat, a stalled event loop), once when it starts and once (`cleared`) when it ends.

use parking_lot::Mutex;
use serde_json::{Value, json};
use std::collections::{HashMap, HashSet};
use std::fs::File;
use std::io::{BufWriter, Write};
use std::path::{Path, PathBuf};
use std::time::Duration;

use crate::subscription::now_unix_ms;

/// The env var that turns the recorder on when the host didn't: a file path, or a directory to make one in.
pub const DEBUG_LOG_ENV: &str = "ZENOH_GATEWAY_DEBUG_LOG";

/// How often connections and the host are sampled.
pub const SAMPLE_INTERVAL: Duration = Duration::from_secs(1);

/// What counts as "shouldn't happen", for the `flag` lines.
#[derive(Clone, Copy, Debug)]
pub struct DebugThresholds {
    /// a round trip (ms) past which a page on a local network is flagged: ITU-T G.114 puts interactive use at 150 ms
    /// one way, and a local network's whole round trip should be far under it
    pub local_rtt_ms: f64,
    /// a Wi-Fi signal (dBm) under which the host's link is flagged: -67 dBm is the usual minimum for real-time traffic
    /// (Cisco's and Aruba's voice-grade Wi-Fi design guides)
    pub weak_wifi_dbm: f64,
}

impl Default for DebugThresholds {
    fn default() -> Self {
        DebugThresholds { local_rtt_ms: 150.0, weak_wifi_dbm: -67.0 }
    }
}

/// One JSON-lines file, rotated to `<file>.1` when it reaches `max_bytes` (so at most twice that on disk).
#[derive(Debug)]
pub struct DebugLog {
    path: PathBuf,
    max_bytes: u64,
    pub thresholds: DebugThresholds,
    writer: Mutex<(BufWriter<File>, u64)>,
    /// flags raised and not yet cleared, by (peer, name)
    raised: Mutex<HashSet<(Option<u64>, String)>>,
}

impl DebugLog {
    /// `path`: a file, or an existing directory to make `zenoh-gateway-debug-<unix ms>.jsonl` in.
    pub fn open(path: &Path, max_bytes: u64, thresholds: DebugThresholds) -> std::io::Result<Self> {
        let path = if path.is_dir() { path.join(format!("zenoh-gateway-debug-{}.jsonl", now_unix_ms() as u64)) } else { path.to_owned() };
        let file = std::fs::OpenOptions::new().create(true).append(true).open(&path)?;
        let written = file.metadata().map(|meta| meta.len()).unwrap_or(0);
        log::warn!("zenoh-gateway: debug log on, recording to {}", path.display());
        Ok(DebugLog { path, max_bytes, thresholds, writer: Mutex::new((BufWriter::new(file), written)), raised: Default::default() })
    }

    pub fn path(&self) -> &Path {
        &self.path
    }

    /// Writes one line: `record` plus `t` (unix ms) and `src` unless it has them.
    pub fn write(&self, mut record: Value) {
        if let Some(fields) = record.as_object_mut() {
            fields.entry("t").or_insert_with(|| json!(now_unix_ms()));
            fields.entry("src").or_insert_with(|| json!("gateway"));
        }
        let mut line = record.to_string();
        line.push('\n');
        let mut writer = self.writer.lock();
        if writer.1 + line.len() as u64 > self.max_bytes {
            let _ = writer.0.flush();
            let _ = std::fs::rename(&self.path, self.path.with_extension("jsonl.1"));
            match File::create(&self.path) {
                Ok(file) => *writer = (BufWriter::new(file), 0),
                Err(error) => log::warn!("zenoh-gateway: debug log rotation failed: {error}"),
            }
        }
        // flushed every line: the moments worth reading are the ones right before a crash or a kill
        if writer.0.write_all(line.as_bytes()).and_then(|()| writer.0.flush()).is_ok() {
            writer.1 += line.len() as u64;
        }
    }

    pub fn event(&self, peer: Option<u64>, name: &str, detail: Value) {
        self.write(json!({"kind": "event", "peer": peer, "name": name, "detail": detail}));
    }

    /// A one-off flag (a missed heartbeat): written every time.
    pub fn flag(&self, peer: Option<u64>, name: &str, detail: Value) {
        log::warn!("zenoh-gateway debug: peer {peer:?}: {name} {detail}");
        self.write(json!({"kind": "flag", "peer": peer, "name": name, "detail": detail}));
    }

    /// A condition that holds for a while (lag on a local network): flagged when it starts, `cleared` when it ends.
    pub fn condition(&self, peer: Option<u64>, name: &str, holds: bool, detail: Value) {
        let key = (peer, name.to_owned());
        let changed = if holds { self.raised.lock().insert(key) } else { self.raised.lock().remove(&key) };
        if changed && holds {
            self.flag(peer, name, detail);
        } else if changed {
            self.write(json!({"kind": "cleared", "peer": peer, "name": name, "detail": detail}));
        }
    }

    /// Forgets a gone peer's raised conditions.
    pub fn forget(&self, peer: u64) {
        self.raised.lock().retain(|(of, _)| *of != Some(peer));
    }
}

/// Whether a page at `address` is on a local network: loopback, private, link-local, or an mDNS name (a browser hides
/// its LAN address behind `<uuid>.local`).
pub fn is_local_network(address: &str) -> bool {
    match address.parse::<std::net::IpAddr>() {
        Ok(std::net::IpAddr::V4(ip)) => ip.is_loopback() || ip.is_private() || ip.is_link_local(),
        Ok(std::net::IpAddr::V6(ip)) => ip.is_loopback() || (ip.segments()[0] & 0xfe00) == 0xfc00 || (ip.segments()[0] & 0xffc0) == 0xfe80,
        Err(_) => address.ends_with(".local"),
    }
}

/// Per-second rates of counters, from the previous sample.
#[derive(Default)]
pub struct Rates {
    previous: HashMap<String, (f64, std::time::Instant)>,
}

impl Rates {
    /// `value`'s change per second since the last call with this `name` (None the first time).
    pub fn per_sec(&mut self, name: String, value: f64) -> Option<f64> {
        let now = std::time::Instant::now();
        let previous = self.previous.insert(name, (value, now));
        previous.map(|(before, at)| (value - before) / now.duration_since(at).as_secs_f64().max(1e-3))
    }

    /// Keeps only the names in `live` (gone channels' counters).
    pub fn retain(&mut self, live: &HashSet<String>) {
        self.previous.retain(|name, _| live.contains(name));
    }
}

/// Samples the host every [`SAMPLE_INTERVAL`] until `log` is the last reference: Wi-Fi, interfaces, UDP errors, load,
/// and a flag when this loop itself ran late (the runtime starved: every connection's sends waited too).
pub fn spawn_host_sampler(log: std::sync::Weak<DebugLog>) {
    let wifi: std::sync::Arc<Mutex<Value>> = Default::default();
    spawn_wifi_reader(log.clone(), wifi.clone());
    tokio::spawn(async move {
        let mut rates = Rates::default();
        let mut last = tokio::time::Instant::now();
        let mut ticker = tokio::time::interval(SAMPLE_INTERVAL);
        ticker.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Delay);
        loop {
            ticker.tick().await;
            let Some(log) = log.upgrade() else { break };
            let late_ms = (last.elapsed().as_secs_f64() - SAMPLE_INTERVAL.as_secs_f64()) * 1000.0;
            last = tokio::time::Instant::now();
            // a whole interval late: every task on the runtime waited that long (CPU starved, or a blocking call)
            log.condition(None, "gateway_stalled", late_ms > SAMPLE_INTERVAL.as_secs_f64() * 1000.0, json!({"lateMs": late_ms}));
            let wifi = wifi.lock().clone();
            if let Some(signal) = wifi["signalDbm"].as_f64() {
                log.condition(None, "weak_wifi", signal < log.thresholds.weak_wifi_dbm, json!({"signalDbm": signal}));
            }
            // (procfs reads are memory reads: no blocking pool needed)
            log.write(json!({"kind": "host", "wifi": wifi, "interfaces": interface_rates(&mut rates), "udpErrors": udp_errors(), "load1": load_average()}));
        }
    });
}

fn spawn_wifi_reader(log: std::sync::Weak<DebugLog>, wifi: std::sync::Arc<Mutex<Value>>) {
    tokio::spawn(async move {
        loop {
            if log.upgrade().is_none() {
                break;
            }
            // (macOS's system_profiler takes seconds: the latest reading is reused meanwhile)
            if let Some(reading) = read_wifi().await {
                *wifi.lock() = reading;
            }
            tokio::time::sleep(SAMPLE_INTERVAL).await;
        }
    });
}

async fn run(program: &str, args: &[&str]) -> Option<String> {
    let output =
        tokio::time::timeout(Duration::from_secs(15), tokio::process::Command::new(program).args(args).kill_on_drop(true).output())
            .await
            .ok()?
            .ok()?;
    output.status.success().then(|| String::from_utf8_lossy(&output.stdout).into_owned())
}

/// The first number in `text` after `label`.
fn number_after(text: &str, label: &str) -> Option<f64> {
    let rest = &text[text.find(label)? + label.len()..];
    let start = rest.find(|c: char| c.is_ascii_digit() || c == '-')?;
    let number: String = rest[start..].chars().take_while(|c| c.is_ascii_digit() || *c == '-' || *c == '.').collect();
    number.parse().ok()
}

async fn read_wifi() -> Option<Value> {
    if cfg!(target_os = "macos") {
        let text = run("system_profiler", &["SPAirPortDataType"]).await?;
        let current = &text[text.find("Current Network Information:")?..];
        let current = &current[..current.find("Other Local Wi-Fi Networks:").unwrap_or(current.len())];
        return Some(json!({
            "signalDbm": number_after(current, "Signal / Noise:"),
            "noiseDbm": current.find("dBm /").and_then(|at| number_after(&current[at..], "/")),
            "txRateMbps": number_after(current, "Transmit Rate:"),
            "channel": current.lines().find_map(|line| line.trim().strip_prefix("Channel: ")),
        }));
    }
    // Linux: /proc/net/wireless has every Wi-Fi interface's signal; `iw` adds its bit rates when installed
    let table = tokio::fs::read_to_string("/proc/net/wireless").await.ok()?;
    let line = table.lines().skip(2).next()?;
    let mut fields = line.split_whitespace();
    let interface = fields.next()?.trim_end_matches(':').to_owned();
    let numbers: Vec<f64> = fields.skip(1).take(3).filter_map(|field| field.trim_end_matches('.').parse().ok()).collect();
    let link = run("iw", &["dev", &interface, "link"]).await.unwrap_or_default();
    Some(json!({
        "interface": interface,
        "linkQuality": numbers.first(),
        "signalDbm": number_after(&link, "signal:").or(numbers.get(1).copied()),
        "noiseDbm": numbers.get(2).filter(|noise| **noise < 0.0),
        "txRateMbps": number_after(&link, "tx bitrate:"),
        "rxRateMbps": number_after(&link, "rx bitrate:"),
        "freqMhz": number_after(&link, "freq:"),
    }))
}

/// Every non-loopback interface's bytes/s and drops/errors per second (Linux; empty elsewhere).
fn interface_rates(rates: &mut Rates) -> Value {
    let Ok(table) = std::fs::read_to_string("/proc/net/dev") else { return json!([]) };
    let mut interfaces = Vec::new();
    for line in table.lines().skip(2) {
        let Some((name, counters)) = line.split_once(':') else { continue };
        let name = name.trim();
        let counters: Vec<f64> = counters.split_whitespace().filter_map(|field| field.parse().ok()).collect();
        if name == "lo" || counters.len() < 16 {
            continue;
        }
        // rx: bytes packets errs drop ..., tx (from index 8): bytes packets errs drop
        let mut rate = |what: &str, index: usize| rates.per_sec(format!("{name}/{what}"), counters[index]);
        let entry = json!({
            "name": name,
            "rxBytesPerSec": rate("rxBytes", 0), "txBytesPerSec": rate("txBytes", 8),
            "rxErrorsPerSec": rate("rxErrors", 2), "rxDropsPerSec": rate("rxDrops", 3),
            "txErrorsPerSec": rate("txErrors", 10), "txDropsPerSec": rate("txDrops", 11),
        });
        // an interface that carries nothing isn't worth a line every second
        if entry["rxBytesPerSec"].as_f64().unwrap_or(0.0) + entry["txBytesPerSec"].as_f64().unwrap_or(0.0) > 0.0 {
            interfaces.push(entry);
        }
    }
    json!(interfaces)
}

/// The kernel's UDP error counters (Linux, totals since boot): a full receive buffer drops WebRTC's packets.
fn udp_errors() -> Value {
    let Ok(table) = std::fs::read_to_string("/proc/net/snmp") else { return Value::Null };
    let mut udp = table.lines().filter(|line| line.starts_with("Udp:"));
    let (Some(names), Some(values)) = (udp.next(), udp.next()) else { return Value::Null };
    let wanted = ["InErrors", "RcvbufErrors", "SndbufErrors"];
    let fields: serde_json::Map<String, Value> = names
        .split_whitespace()
        .zip(values.split_whitespace())
        .filter(|(name, _)| wanted.contains(name))
        .map(|(name, value)| (name.to_owned(), json!(value.parse::<u64>().ok())))
        .collect();
    Value::Object(fields)
}

fn load_average() -> Option<f64> {
    std::fs::read_to_string("/proc/loadavg").ok()?.split_whitespace().next()?.parse().ok()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn local_networks() {
        for local in ["127.0.0.1", "192.168.1.4", "10.0.0.2", "172.16.4.4", "169.254.1.1", "fe80::1", "fd12::1", "::1", "1f2e.local"] {
            assert!(is_local_network(local), "{local}");
        }
        for remote in ["8.8.8.8", "100.94.226.121", "2001:db8::1", "example.com"] {
            assert!(!is_local_network(remote), "{remote}");
        }
    }

    #[test]
    fn numbers_after_labels() {
        assert_eq!(number_after("Signal / Noise: -37 dBm / -98 dBm", "Signal / Noise:"), Some(-37.0));
        assert_eq!(number_after("\tsignal: -52 dBm\n\ttx bitrate: 866.7 MBit/s", "tx bitrate:"), Some(866.7));
    }

    #[test]
    fn conditions_flag_once_and_clear() {
        let dir = std::env::temp_dir().join(format!("zgw-debug-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let log = DebugLog::open(&dir, 1 << 20, DebugThresholds::default()).unwrap();
        for holds in [true, true, false, false, true] {
            log.condition(Some(1), "local_lag", holds, json!({}));
        }
        let text = std::fs::read_to_string(log.path()).unwrap();
        let kinds: Vec<String> =
            text.lines().map(|line| serde_json::from_str::<Value>(line).unwrap()["kind"].as_str().unwrap().to_owned()).collect();
        assert_eq!(kinds, ["flag", "cleared", "flag"]);
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn rotates_at_its_size() {
        let dir = std::env::temp_dir().join(format!("zgw-debug-rot-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let log = DebugLog::open(&dir.join("log.jsonl"), 300, DebugThresholds::default()).unwrap();
        for index in 0..20 {
            log.event(None, "tick", json!(index));
        }
        assert!(std::fs::metadata(log.path()).unwrap().len() <= 300);
        assert!(dir.join("log.jsonl.1").exists());
        std::fs::remove_dir_all(dir).unwrap();
    }
}
