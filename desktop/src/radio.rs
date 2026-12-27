//! Card picker switching, shared by the desktop worker and protocol tests.
use crate::{
    client::{Client, Info},
    image::invalid,
};
use std::{
    io,
    time::{Duration, Instant},
};

pub fn supported(name: &str) -> bool {
    crate::rf::RADIOS.contains(&name)
}

pub fn name(info: &Info) -> String {
    let radio = info.radio.to_ascii_lowercase().replace('-', "");
    if radio == "picker" || known(&radio) {
        radio
    } else {
        info.tag
            .strip_prefix("card-")
            .filter(|r| known(r))
            .unwrap_or(&radio)
            .to_owned()
    }
}

fn is_timeout(e: &io::Error) -> bool {
    matches!(
        e.kind(),
        io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut
    )
}

fn wait(client: &Client, wanted: &str, end: Instant, delay: Duration) -> io::Result<Info> {
    let mut last = "the board has not answered".to_owned();
    let mut answered = false;
    while Instant::now() < end {
        match client.ask_until("info", end).and_then(Info::parse) {
            Ok(info) if name(&info) == wanted => return Ok(info),
            Ok(info) => {
                answered = true;
                last = format!("the board still reports {} (tag {})", info.radio, info.tag)
            }
            Err(e) if client.cancelled() => return Err(e),
            // A poll that times out has only run into the deadline: each
            // attempt's read timeout is cut to the time left, so the final
            // poll usually ends this way. Letting it overwrite an earlier
            // answer reported "Resource temporarily unavailable" instead of
            // which radio the board was actually running, the one thing the
            // user needs to know (seen on a loaded Mac, 25 Nov). Refusals and
            // garbled replies still replace it: they are news about the board.
            Err(e) if answered && is_timeout(&e) => {}
            Err(e) => last = e.to_string(),
        }
        client.pause(delay.min(end.saturating_duration_since(Instant::now())))?;
    }
    Err(invalid(format!("Timed out waiting for {wanted}: {last}")))
}

pub fn switch(
    client: &Client,
    wanted: &str,
    timeout: Duration,
    mut progress: impl FnMut(String),
) -> io::Result<Info> {
    if !supported(wanted) {
        return Err(invalid("Choose a supported radio image from the card"));
    }
    let current = Info::parse(client.ask_until("info", Instant::now() + timeout)?)?;
    if name(&current) != "picker" {
        progress("Saving settings and returning to the picker…".into());
        let end = Instant::now() + timeout;
        client.ask_until("pick picker", end)?;
        wait(client, "picker", end, client.retry_delay)?;
    }
    progress(format!(
        "Starting {wanted}; waiting for the radio to answer…"
    ));
    let end = Instant::now() + timeout;
    client.ask_until(&format!("pick {wanted}"), end)?;
    wait(client, wanted, end, client.retry_delay)
}

/// Recognized card image names share the radio catalogue used by the picker UI.
pub fn known(name: &str) -> bool {
    supported(name)
}
/// A failed listing is unknown, never evidence of an empty card. This cache is
/// scoped to one connection and retains only complete, CRC-checked successes.
#[derive(Default, Debug)]
pub struct CardRadios {
    pub names: Option<Vec<String>>,
    pub error: String,
}
impl CardRadios {
    pub fn accept(&mut self, result: Result<Vec<String>, String>) {
        match result {
            Ok(names) => { self.names = Some(names); self.error.clear(); }
            Err(error) => self.error = error,
        }
    }
}

#[derive(Debug)]
pub struct Tile {
    pub name: String,
    pub label: String,
    pub experimental: bool,
    pub on_card: bool,
    pub running: bool,
    pub launchable: bool,
    pub status: String,
}
impl Tile {
    pub fn all(card: Option<&[String]>, info: Option<&Info>) -> Vec<Self> {
        crate::rf::RADIOS
            .iter()
            .map(|&radio| {
                let on_card = card.is_some_and(|names| names.iter().any(|r| r == radio));
                let running = info.is_some_and(|i| name(i) == radio);
                let experimental = radio == "ic7610";
                let status = if let Some(info) = info.filter(|_| running) {
                    format!(
                        "Running · {} × {} LCD · {}",
                        info.lcd.width, info.lcd.height, info.tag
                    )
                } else if info.is_none() {
                    "Connect to inspect the card".into()
                } else if card.is_none() {
                    "Card contents unknown · refresh radios".into()
                } else if !on_card {
                    "Image missing from card".into()
                } else if experimental {
                    "Ready on card · Experimental".into()
                } else {
                    "Ready on card".into()
                };
                Self {
                    name: radio.into(),
                    label: format!(
                        "IC-{}{}",
                        &radio[2..],
                        if experimental { " · Experimental" } else { "" }
                    ),
                    experimental,
                    on_card,
                    running,
                    launchable: on_card && supported(radio) && !running,
                    status,
                }
            })
            .collect()
    }
    pub fn refresh(client: &Client) -> io::Result<Vec<Self>> {
        let card = client.radios()?;
        let info = client.info()?;
        Ok(Self::all(Some(&card), Some(&info)))
    }
}
