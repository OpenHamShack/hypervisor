//! The public KiwiSDR list, for the Receiver panel's pulldown.
//!
//! **Where it comes from.** kiwisdr.com/public is the receivers' own
//! registry, but it is an HTML page behind a "click to show" gate that
//! sends a key with the request, deliberately not for programs, so it is
//! not scraped here. The machine-readable copy everyone else uses is
//! `rx.linkfanel.net/kiwisdr_com.js`, regenerated from it every few
//! minutes for receiver map makers (its header says so): a JavaScript
//! array of one flat object of strings per receiver. That is what is
//! fetched, at run time only; nothing from it is built into the emulator,
//! and there is no fallback list (copying one in would go stale and would
//! be someone else's data). If it cannot be fetched and no copy is cached,
//! the list is empty with a reason, and the pulldown still has its last
//! line, a host:port typed by hand.
//!
//! **Caching.** Each successful fetch is saved (`CACHE_FILE` in the app's
//! data folder) with the time it was fetched, so the pulldown fills at once
//! on the next start, and works offline from the last list. A list older
//! than `STALE` is shown and refreshed in the background.
//!
//! **No location is assumed.** Without the user's locator the list is the
//! whole world, most free channels first (then best SNR); with one, nearest
//! first and the distance shown. `Region` (from each receiver's own
//! coordinates) lets the panel narrow either.
//!
//! Field meanings, from the list itself: `users`/`users_max` are channels
//! in use and available; `bands` is "lo-hi" Hz; `gps` is "(lat, lon)";
//! `snr` is two numbers the Kiwi measures (all of 0-30 MHz, then HF);
//! `loc` and `antenna` are the owner's words.

use crate::geo::{self, LatLon, Region};
use std::path::{Path, PathBuf};
use std::sync::mpsc;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

pub const URL: &str = "http://rx.linkfanel.net/kiwisdr_com.js";
pub const CACHE_FILE: &str = "kiwisdr-directory.json";
pub const STALE: Duration = Duration::from_secs(6 * 3600);

#[derive(Clone, Debug, PartialEq)]
pub struct Entry {
    /// The owner's title, e.g. "0-30 MHz SDR, Edinburgh, Scotland".
    pub name: String,
    /// The owner's place text.
    pub location: String,
    pub position: Option<LatLon>,
    pub grid: String,
    pub region: Option<Region>,
    /// From the user's locator; None when they have not given one.
    pub distance_km: Option<f64>,
    /// Coverage, clamped to 0-30 MHz.
    pub range_hz: (i64, i64),
    pub antenna: String,
    pub users: u32,
    pub users_max: u32,
    /// (0-30 MHz, HF) in dB, when listed.
    pub snr: Option<(i32, i32)>,
    pub host: String,
    pub port: u16,
    pub url: String,
    /// Hardware and notes ("KiwiSDR 2 v1.902 ... Limits"), for a tooltip.
    pub hardware: String,
}

impl Entry {
    pub fn free(&self) -> u32 {
        self.users_max.saturating_sub(self.users)
    }
    /// Every channel in use: grey it out.
    pub fn full(&self) -> bool {
        self.users_max == 0 || self.users >= self.users_max
    }
    /// The owner lists time or channel limits for guests.
    pub fn limited(&self) -> bool {
        self.hardware.contains("Limits")
    }
    /// Config for `kiwi::run`, tuned to `start_hz`.
    pub fn config(&self, start_hz: i64) -> super::Config {
        let mut c = super::Config::new(&self.host, self.port);
        c.name = if self.location.is_empty() { self.name.clone() } else { format!("{} ({})", self.name, self.location) };
        c.range_hz = Some(self.range_hz);
        c.start_hz = start_hz.clamp(self.range_hz.0, self.range_hz.1);
        c
    }
}

#[derive(Clone, Debug, Default)]
pub struct Directory {
    pub entries: Vec<Entry>,
    /// When the list was fetched (from the network or, for a cached list,
    /// originally).
    pub fetched: Option<SystemTime>,
    pub from_cache: bool,
    /// Receivers listed but left out (offline, https-only, no address).
    pub skipped: usize,
    /// Plain words: empty when all is well, else why the list is old or
    /// empty.
    pub note: String,
}

/// The JavaScript file's array, made strict JSON: it ends `},\n]`, and a
/// trailing comma is not JSON.
fn json_array(text: &str) -> Result<String, String> {
    let (a, b) = (text.find('['), text.rfind(']'));
    let (Some(a), Some(b)) = (a, b) else { return Err("the receiver list isn't in the expected form".into()) };
    if b < a {
        return Err("the receiver list isn't in the expected form".into());
    }
    let s = &text[a..=b];
    let mut out = String::with_capacity(s.len());
    let mut in_str = false;
    let mut esc = false;
    let chars: Vec<char> = s.chars().collect();
    for (i, &c) in chars.iter().enumerate() {
        if in_str {
            out.push(c);
            if esc {
                esc = false;
            } else if c == '\\' {
                esc = true;
            } else if c == '"' {
                in_str = false;
            }
            continue;
        }
        if c == '"' {
            in_str = true;
        } else if c == ',' && chars[i + 1..].iter().find(|c| !c.is_whitespace()).is_some_and(|c| *c == ']' || *c == '}') {
            continue;
        }
        out.push(c);
    }
    Ok(out)
}

fn host_port(url: &str) -> Option<(String, u16)> {
    let rest = url.trim().strip_prefix("http://")?;
    let hp = rest.split('/').next()?;
    match hp.rsplit_once(':') {
        Some((h, p)) => Some((h.to_string(), p.parse().ok()?)),
        None => Some((hp.to_string(), 80)),
    }
}

fn entry(v: &serde_json::Map<String, serde_json::Value>) -> Option<Entry> {
    let s = |k: &str| v.get(k).and_then(|x| x.as_str()).unwrap_or("").trim().to_string();
    if s("offline") == "yes" || (!s("status").is_empty() && s("status") != "active") {
        return None;
    }
    let url = s("url");
    let (host, port) = host_port(&url)?;
    let position = geo::place(&s("gps"));
    let range_hz = s("bands")
        .split_once('-')
        .and_then(|(a, b)| Some((a.trim().parse::<f64>().ok()? as i64, b.trim().parse::<f64>().ok()? as i64)))
        .map(|(a, b)| (a.clamp(0, super::TOP_HZ), b.clamp(0, super::TOP_HZ)))
        .filter(|(a, b)| a < b)
        .unwrap_or((0, super::TOP_HZ));
    let snr = s("snr").split_once(',').and_then(|(a, b)| Some((a.trim().parse().ok()?, b.trim().parse().ok()?)));
    Some(Entry {
        name: s("name"),
        location: s("loc"),
        region: position.map(geo::region),
        position,
        grid: s("grid"),
        distance_km: None,
        range_hz,
        antenna: s("antenna"),
        users: s("users").parse().unwrap_or(0),
        users_max: s("users_max").parse().unwrap_or(0),
        snr,
        host,
        port,
        url,
        hardware: s("sdr_hw"),
    })
}

/// The list's text (the .js file, or the cache's saved array) to entries,
/// plus how many were left out.
pub fn parse(text: &str) -> Result<(Vec<Entry>, usize), String> {
    let arr: Vec<serde_json::Value> =
        serde_json::from_str(&json_array(text)?).map_err(|e| format!("the receiver list is garbled ({e})"))?;
    let total = arr.len();
    let entries: Vec<Entry> = arr.iter().filter_map(|v| v.as_object().and_then(entry)).collect();
    let skipped = total - entries.len();
    Ok((entries, skipped))
}

/// Order for the pulldown. With a home position: nearest first (then most
/// free channels), with each entry's distance filled in. Without: most free
/// channels first, then best SNR, distances cleared.
pub fn sort(entries: &mut [Entry], home: Option<LatLon>) {
    for e in entries.iter_mut() {
        e.distance_km = match (home, e.position) {
            (Some(h), Some(p)) => Some(geo::distance_km(h, p)),
            _ => None,
        };
    }
    let snr = |e: &Entry| e.snr.map(|s| s.0.max(s.1)).unwrap_or(i32::MIN);
    entries.sort_by(|a, b| {
        let by_free = b.free().cmp(&a.free()).then(snr(b).cmp(&snr(a)));
        if home.is_some() {
            let d = |e: &Entry| e.distance_km.unwrap_or(f64::INFINITY);
            d(a).total_cmp(&d(b)).then(by_free)
        } else {
            by_free
        }
        .then_with(|| a.name.cmp(&b.name))
    });
}

/// What the panel's filter boxes narrow to: a continent, words in the
/// name/place/antenna, a frequency the receiver must cover, and whether
/// full ones are hidden. Order is kept.
pub fn filter<'a>(entries: &'a [Entry], region: Option<Region>, words: &str, covers_hz: Option<i64>, hide_full: bool) -> Vec<&'a Entry> {
    let words: Vec<String> = words.split_whitespace().map(|w| w.to_lowercase()).collect();
    entries
        .iter()
        .filter(|e| region.is_none_or(|r| e.region == Some(r)))
        .filter(|e| covers_hz.is_none_or(|hz| (e.range_hz.0..=e.range_hz.1).contains(&hz)))
        .filter(|e| !hide_full || !e.full())
        .filter(|e| {
            let hay = format!("{} {} {} {}", e.name, e.location, e.antenna, e.grid).to_lowercase();
            words.iter().all(|w| hay.contains(w))
        })
        .collect()
}

fn now_unix() -> u64 {
    SystemTime::now().duration_since(UNIX_EPOCH).map(|d| d.as_secs()).unwrap_or(0)
}

/// The saved list, if any.
pub fn load_cache(dir: &Path) -> Option<Directory> {
    let v: serde_json::Value = serde_json::from_slice(&std::fs::read(dir.join(CACHE_FILE)).ok()?).ok()?;
    let fetched = UNIX_EPOCH + Duration::from_secs(v.get("fetched_unix")?.as_u64()?);
    let list = serde_json::to_string(v.get("list")?).ok()?;
    let (entries, skipped) = parse(&list).ok()?;
    Some(Directory { entries, fetched: Some(fetched), from_cache: true, skipped, note: String::new() })
}

fn save_cache(dir: &Path, text: &str) -> std::io::Result<()> {
    let list: serde_json::Value = serde_json::from_str(&json_array(text).map_err(std::io::Error::other)?)?;
    let v = serde_json::json!({ "fetched_unix": now_unix(), "source": URL, "list": list });
    std::fs::create_dir_all(dir)?;
    // Write then rename, so a crash mid-write leaves the old list.
    let tmp = dir.join(format!("{CACHE_FILE}.part"));
    std::fs::write(&tmp, serde_json::to_vec(&v)?)?;
    std::fs::rename(tmp, dir.join(CACHE_FILE))
}

/// Fetch now (blocking, up to ~20 s), saving to `cache_dir` if given.
pub fn fetch_from(url: &str, cache_dir: Option<&Path>) -> Result<Directory, String> {
    let body = crate::http::get(url, Duration::from_secs(20)).map_err(|e| format!("Couldn't fetch the KiwiSDR list: {e}"))?;
    let text = String::from_utf8_lossy(&body);
    let (entries, skipped) = parse(&text)?;
    if entries.is_empty() {
        return Err("The KiwiSDR list came back empty".into());
    }
    if let Some(d) = cache_dir {
        let _ = save_cache(d, &text);
    }
    Ok(Directory { entries, fetched: Some(SystemTime::now()), from_cache: false, skipped, note: String::new() })
}

/// The directory for the pulldown: whatever is cached straight away, and a
/// fresh copy fetched on a background thread.
pub struct Fetch {
    cached: Option<Directory>,
    rx: Option<mpsc::Receiver<Result<Directory, String>>>,
    home: Option<LatLon>,
}

impl Fetch {
    /// The list to show now: the cache (sorted for `home`), or empty with a
    /// reason. Shows the cache's age in `note` when it is old.
    pub fn now(&self) -> Directory {
        match &self.cached {
            Some(d) => {
                let mut d = d.clone();
                sort(&mut d.entries, self.home);
                let age = d.fetched.and_then(|t| t.elapsed().ok()).unwrap_or_default();
                if age > STALE {
                    d.note = format!("Saved list from {} hours ago; updating", age.as_secs() / 3600);
                }
                d
            }
            None => Directory { note: "Fetching the KiwiSDR list".into(), ..Directory::default() },
        }
    }

    /// The fetched list once it has arrived (sorted), or the cache with a
    /// note if the fetch failed. None while still fetching.
    pub fn poll(&mut self) -> Option<Directory> {
        let r = self.rx.as_ref()?.try_recv().ok()?;
        self.rx = None;
        Some(match r {
            Ok(mut d) => {
                sort(&mut d.entries, self.home);
                self.cached = Some(d.clone());
                d
            }
            Err(e) => {
                let mut d = self.cached.clone().unwrap_or_default();
                sort(&mut d.entries, self.home);
                d.note = if d.entries.is_empty() {
                    format!("{e}. Enter a receiver's address by hand instead.")
                } else {
                    let h = d.fetched.and_then(|t| t.elapsed().ok()).map(|a| a.as_secs() / 3600).unwrap_or(0);
                    format!("{e}; showing the list saved {h} hours ago")
                };
                d
            }
        })
    }
}

/// Start fetching the public list (from `url`, normally [`URL`]): see
/// [`Fetch`]. `cache_dir` is the app's data folder; `home` the user's
/// position, if they gave a locator (never guessed).
pub fn start_fetch(url: &str, cache_dir: Option<PathBuf>, home: Option<LatLon>) -> Fetch {
    let cached = cache_dir.as_deref().and_then(load_cache);
    let (tx, rx) = mpsc::channel();
    let url = url.to_string();
    let spawned = std::thread::Builder::new().name("sdrsrc kiwi list".into()).spawn(move || {
        let _ = tx.send(fetch_from(&url, cache_dir.as_deref()));
    });
    Fetch { cached, rx: spawned.ok().map(|_| rx), home }
}

/// The pulldown's list: [`start_fetch`] from the public list.
pub fn kiwi_directory(cache_dir: Option<PathBuf>, home: Option<LatLon>) -> Fetch {
    start_fetch(URL, cache_dir, home)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::{Read, Write};

    /// The shape of the real list: a JS variable, flat string objects,
    /// a trailing comma. The receivers are invented.
    const LIST: &str = r#"// generated
var kiwisdr_com =
[
	{
		"name":"Alpha 0-30 MHz, Glasgow",
		"sdr_hw":"KiwiSDR 2 v1.902 ⏳ Limits",
		"bands":"0-32000000",
		"users":"2", "users_max":"8",
		"gps":"(55.86, -4.25)", "grid":"IO75ul",
		"loc":"Glasgow, \"Scotland\"",
		"antenna":"end-fed, 40 m", "snr":"22,25",
		"offline":"no", "status":"active",
		"url":"http://alpha.example:8073"
	},
	{
		"name":"Bravo, Sydney", "bands":"10000-30000000",
		"users":"0", "users_max":"4", "gps":"(-33.87, 151.21)",
		"loc":"Sydney", "antenna":"loop", "snr":"30,31",
		"offline":"no", "status":"active", "url":"http://12345.proxy.kiwisdr.com"
	},
	{
		"name":"Charlie, full", "bands":"0-30000000",
		"users":"4", "users_max":"4", "gps":"(51.5, -0.12)",
		"loc":"London", "snr":"40,40", "offline":"no", "status":"active",
		"url":"http://charlie.example:8074"
	},
	{ "name":"Down", "offline":"yes", "url":"http://down.example:8073" },
	{ "name":"Secure", "status":"active", "url":"https://tls.example" },
]
;"#;

    #[test]
    fn the_list_parses_skipping_what_cannot_be_used() {
        let (e, skipped) = parse(LIST).unwrap();
        assert_eq!((e.len(), skipped), (3, 2));
        let a = &e[0];
        assert_eq!((a.host.as_str(), a.port, a.users, a.users_max, a.free()), ("alpha.example", 8073, 2, 8, 6));
        assert_eq!(a.range_hz, (0, 30_000_000), "clamped to 0-30 MHz");
        assert_eq!(a.location, "Glasgow, \"Scotland\"");
        assert_eq!((a.snr, a.region, a.limited()), (Some((22, 25)), Some(Region::Europe), true));
        assert_eq!((e[1].host.as_str(), e[1].port, e[1].region), ("12345.proxy.kiwisdr.com", 80, Some(Region::Oceania)));
        assert!(e[2].full() && !e[0].full());
    }

    #[test]
    fn without_a_locator_the_world_is_sorted_by_free_channels_and_no_distance_shown() {
        let (mut e, _) = parse(LIST).unwrap();
        sort(&mut e, None);
        let names: Vec<_> = e.iter().map(|e| e.name.as_str()).collect();
        assert_eq!(names, ["Alpha 0-30 MHz, Glasgow", "Bravo, Sydney", "Charlie, full"]);
        assert!(e.iter().all(|e| e.distance_km.is_none()));
    }

    #[test]
    fn with_a_locator_nearest_comes_first_with_its_distance() {
        let (mut e, _) = parse(LIST).unwrap();
        sort(&mut e, geo::locator("JO01"));
        let names: Vec<_> = e.iter().map(|e| e.name.as_str()).collect();
        assert_eq!(names, ["Charlie, full", "Alpha 0-30 MHz, Glasgow", "Bravo, Sydney"]);
        assert!(e[0].distance_km.unwrap() < 100.0 && e[2].distance_km.unwrap() > 16_000.0);
    }

    #[test]
    fn filters_narrow_by_continent_words_frequency_and_fullness() {
        let (e, _) = parse(LIST).unwrap();
        assert_eq!(filter(&e, Some(Region::Europe), "", None, false).len(), 2);
        assert_eq!(filter(&e, Some(Region::Europe), "", None, true).len(), 1);
        assert_eq!(filter(&e, None, "LOOP", None, false)[0].name, "Bravo, Sydney");
        assert_eq!(filter(&e, None, "", Some(5_000), false).len(), 2, "Bravo starts at 10 kHz");
    }

    fn serve(body: &'static str, times: usize) -> String {
        let l = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let port = l.local_addr().unwrap().port();
        std::thread::spawn(move || {
            for _ in 0..times {
                let (mut s, _) = l.accept().unwrap();
                let mut b = [0u8; 2048];
                let _ = s.read(&mut b);
                let _ = write!(s, "HTTP/1.1 200 OK\r\nContent-Length: {}\r\n\r\n{body}", body.len());
            }
        });
        format!("http://127.0.0.1:{port}/kiwisdr_com.js")
    }

    fn scratch(n: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("sdrsrc-dir-{}-{n}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        d
    }

    fn arrive(f: &mut Fetch) -> Directory {
        let end = std::time::Instant::now() + Duration::from_secs(10);
        loop {
            if let Some(d) = f.poll() {
                return d;
            }
            assert!(std::time::Instant::now() < end);
            std::thread::sleep(Duration::from_millis(5));
        }
    }

    #[test]
    fn a_fetch_is_cached_and_the_cache_shows_at_once_next_time_even_offline() {
        let dir = scratch("cache");
        let mut f = start_fetch(&serve(LIST, 1), Some(dir.clone()), None);
        assert!(f.now().entries.is_empty(), "nothing cached yet");
        let d = arrive(&mut f);
        assert_eq!((d.entries.len(), d.from_cache, d.note.as_str()), (3, false, ""));

        // Offline now: an address nobody answers.
        let port = std::net::TcpListener::bind("127.0.0.1:0").unwrap().local_addr().unwrap().port();
        let mut g = start_fetch(&format!("http://127.0.0.1:{port}/x"), Some(dir.clone()), geo::locator("IO75"));
        let now = g.now();
        assert!(now.from_cache && now.entries.len() == 3);
        assert_eq!(now.entries[0].name, "Alpha 0-30 MHz, Glasgow", "sorted for the locator");
        let later = arrive(&mut g);
        assert_eq!(later.entries.len(), 3);
        assert!(later.note.contains("showing the list saved 0 hours ago"), "{}", later.note);
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn no_cache_and_no_network_is_an_empty_list_with_a_reason() {
        let port = std::net::TcpListener::bind("127.0.0.1:0").unwrap().local_addr().unwrap().port();
        let mut f = start_fetch(&format!("http://127.0.0.1:{port}/x"), Some(scratch("none")), None);
        let d = arrive(&mut f);
        assert!(d.entries.is_empty());
        assert!(d.note.starts_with("Couldn't fetch the KiwiSDR list: can't reach 127.0.0.1"), "{}", d.note);
        assert!(d.note.ends_with("Enter a receiver's address by hand instead."));
    }
}
