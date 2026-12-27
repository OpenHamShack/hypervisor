use crate::{
    client::{Client, Info},
    image::{self, Geometry, MAX_IMAGE},
};
use std::{
    fs::File,
    io::{self, Read},
    path::PathBuf,
    sync::mpsc::{self, Receiver, SyncSender},
    thread,
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};

pub struct Prepared {
    pub path: PathBuf,
    pub bytes: Vec<u8>,
    pub tag: String,
    pub replacing: String,
    pub checksum: u32,
}
pub enum Command {
    FeatureWatch(bool), RfSelect(String, crate::rf::Source), RfCalibrate(String, i32),
    HostGet,Host(String),
    IqList, IqPlay(String), IqStop,
    WifiWatch(bool),
    WifiScan,
    WifiAdd([u8;2], Vec<u8>, String),
    WifiForget(Vec<u8>),
    WifiApKey(String),
    Press(String),
    Turn(String, i32),
    Tap(Geometry, usize, usize),
    Prepare(PathBuf, String),
    Boot(Prepared),
    Radios,
    Pick(String),
    Layout(bool),
    Rsba1Login(String,String),
}
pub enum Event {
    ConnectionFailed(String),
    Panel(radio3d::leds::Leds, Instant),
    Gps(Result<crate::gps::Model, String>),
    Rf(Result<crate::rf::Model, String>),
    HostSettings(crate::settings::Snapshot),PinChanged(String),
    IqList(Vec<crate::iq::Recording>), IqStatus(String),
    Wifi(Result<crate::wifi::Snapshot, String>),
    WifiMessage(String),
    Info(Info),
    Frame(Geometry, Vec<u8>),
    // Debugging measurements stay separate from the LCD pixel event.
    LcdPoll(crate::capture::Poll),
    Log(Vec<u8>),
    Prepared(Result<Prepared, String>),
    Status(String),
    LcdError(String),
    LogError(String),
    BootFinished(Result<Info, String>),
    Radios(Result<Vec<String>, String>),
    PickFinished(Result<Info, String>),
}
pub struct Worker {
    client: Client,
    pub commands: SyncSender<Command>,
    pub events: Receiver<Event>,
}
impl Worker {
    pub fn start(client: Client) -> Self {
        let (tx, rx) = mpsc::sync_channel(16);
        let (out, events) = mpsc::sync_channel(8);
        let worker_client = client.clone();
        thread::spawn(move || run(worker_client, rx, out));
        Self {
            client,
            commands: tx,
            events,
        }
    }
    pub fn stop(&self) {
        self.client.cancel();
    }
}
impl Drop for Worker {
    fn drop(&mut self) {
        self.stop();
    }
}

fn prepare(path: PathBuf, replacing: String) -> io::Result<Prepared> {
    if !image::valid_tag(&replacing) {
        return Err(image::invalid("the current run has no usable tag"));
    }
    let file = File::open(&path)?;
    let mut bytes = Vec::new();
    file.take(MAX_IMAGE as u64 + 1).read_to_end(&mut bytes)?;
    let stamp = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_err(|e| image::invalid(e.to_string()))?
        .as_nanos();
    let tag = format!("desktop-{stamp}");
    let bytes = image::tagged(bytes, &tag)?;
    let checksum = image::crc32(&bytes);
    Ok(Prepared {
        path,
        bytes,
        tag,
        replacing,
        checksum,
    })
}

fn boot(client: &Client, image: &Prepared) -> io::Result<Info> {
    client.boot(&image.replacing, &image.bytes)?;
    let end = Instant::now() + Duration::from_secs(90);
    while Instant::now() < end {
        client.pause(Duration::from_secs(2))?;
        if let Ok(info) = client.info() {
            if info.tag == image.tag {
                return Ok(info);
            }
        }
    }
    Err(image::invalid(
        "upload accepted, but the new run did not answer within 90 seconds",
    ))
}

fn run(mut client: Client, commands: Receiver<Command>, out: SyncSender<Event>) {
    // Only this thread uses the control port, so LCD/log/info never compete
    // with an upload. Bounded queues prevent a hidden window growing memory.
    let mut info = match client.info() {
        Ok(info) => info,
        Err(e) => {
            let _ = out.send(Event::ConnectionFailed(crate::onboarding::connection_help(&e.to_string())));
            return;
        }
    };
    client.follow_debug(&info);
    let _ = out.send(Event::Info(info.clone()));
    let _ = out.send(Event::Radios(
        client
            .radios()
            .map_err(|e| format!("Could not list the card's radios: {e}")),
    ));
    let mut next_info = Instant::now() + Duration::from_secs(2);
    let mut next_panel = Instant::now();
    let mut next_frame = Instant::now();
    let mut next_log = Instant::now();
    let mut wifi_watch = false;
    let mut next_wifi = Instant::now();
    let mut feature_watch = false;
    let mut next_features = Instant::now();
    loop {
        if client.cancelled() {
            return;
        }
        match commands.recv_timeout(Duration::from_millis(20)) {
            Ok(command) => {
                let result = match command {
                    Command::FeatureWatch(on) => {feature_watch = on; next_features = Instant::now(); continue;}
                    Command::RfSelect(radio, source) => {
                        let result = crate::rf::Model::select(&client, &radio, &source).map(|message| {let _ = out.send(Event::Status(message));});
                        let _ = out.send(Event::Rf(crate::rf::Model::refresh(&client).map_err(|e|e.to_string())));
                        if let Err(e) = result {let _ = out.send(Event::Status(e.to_string()));}
                        continue;
                    }
                    Command::RfCalibrate(radio, value) => {
                        let message = crate::rf::Model::calibrate(&client, &radio, value).unwrap_or_else(|e|e.to_string());
                        let _ = out.send(Event::Status(message)); next_features = Instant::now(); continue;
                    }
                    Command::HostGet=>{match client.host_settings(){Ok(s)=>{let _=out.send(Event::HostSettings(s));},Err(e)=>{let _=out.send(Event::Status(e.to_string()));}}continue;},
                    Command::Host(mut command)=>{
                        let result=client.host_command(&command);
                        if result.is_ok(){if let Some(pin)=command.strip_prefix("access pin ").or_else(||command.strip_prefix("access token ")){client.set_pin(pin.to_owned());let _=out.send(Event::PinChanged(pin.into()));}else if command=="access open"||command.starts_with("access hosts "){client.set_pin(String::new());let _=out.send(Event::PinChanged(String::new()));}}
                        // The settings editor transfers ownership of secret commands.
                        unsafe{command.as_bytes_mut().fill(0);}
                        let _=out.send(Event::Status(result.unwrap_or_else(|e|e.to_string())));
                        if let Ok(s)=client.host_settings(){let _=out.send(Event::HostSettings(s));}continue;
                    },
                    Command::Layout(split) => client.set_layout(split).map(|new| {
                        info = new;
                        let _ = out.send(Event::Info(info.clone()));
                    }),
                    Command::Rsba1Login(user, mut password) => {
                        let result = client.set_rsba1_login(&user,&password);
                        password.clear();
                        let _ = out.send(Event::Status(match result {
                            Ok(()) => "RS-BA1 login saved; reconnect the radio client".into(),
                            Err(e) => e.to_string(),
                        }));
                        continue;
                    }
                    Command::IqList => {
                        match client.iq_list() {Ok(rows)=>{let _=out.send(Event::IqList(rows));},Err(e)=>{let _=out.send(Event::IqStatus(e.to_string()));}}
                        continue;
                    }
                    Command::IqPlay(path) => client.iq_play(&path),
                    Command::IqStop => client.iq_stop(),
                    Command::WifiWatch(on) => { wifi_watch = on; next_wifi = Instant::now(); continue; }
                    Command::WifiScan => client.wifi_scan(),
                    Command::WifiForget(ssid) => client.wifi_forget(&ssid),
                    Command::WifiAdd(country, ssid, key) => {
                        let result = client.wifi_add(country, &ssid, key.as_bytes());
                        let _ = out.send(Event::WifiMessage(match result { Ok(()) => "Network saved. The Pi will join a listed network it can hear; reconnect to its new address if this link closes.".into(), Err(e) => e.to_string() }));
                        next_wifi = Instant::now(); continue;
                    }
                    Command::WifiApKey(key) => {
                        let result = client.wifi_ap_key(key.as_bytes());
                        let _ = out.send(Event::WifiMessage(match result { Ok(()) => "Recovery AP key saved. Reconnect with the new key if the AP is running.".into(), Err(e) => e.to_string() }));
                        next_wifi = Instant::now(); continue;
                    }
                    Command::Press(name) => client.press(&info.radio, &name, 300),
                    Command::Turn(name, n) => client.turn(&info.radio, &name, n),
                    Command::Tap(g, x, y) => {
                        if info.lcd != g {
                            Err(image::invalid("LCD changed; tap ignored"))
                        } else if info.radio == "picker" {
                            client.picker_tap(g, x, y)
                        } else {
                            client.tap(g, x, y)
                        }
                    }
                    Command::Prepare(path, replacing) => {
                        let result = prepare(path, replacing).map_err(|e| e.to_string());
                        let _ = out.send(Event::Prepared(result));
                        continue;
                    }
                    Command::Radios => {
                        let _ = out.send(Event::Radios(
                            client
                                .radios()
                                .map_err(|e| format!("Could not list the card's radios: {e}")),
                        ));
                        continue;
                    }
                    Command::Pick(name) => {
                        let _ = out.send(Event::Panel(radio3d::leds::Leds::UNKNOWN, Instant::now()));
                        let result = crate::radio::switch(
                            &client,
                            &name,
                            Duration::from_secs(90),
                            |s| {
                                let _ = out.send(Event::Status(s));
                            },
                        )
                        .map_err(|e| e.to_string());
                        if let Ok(new) = &result {
                            info = new.clone();
                            let _ = out.send(Event::Radios(client.radios().map_err(|e|
                                format!("Could not list the card's radios: {e}"))));
                        }
                        let _ = out.send(Event::PickFinished(result));
                        next_info = Instant::now();
                        next_frame = Instant::now();
                        next_log = Instant::now();
                        continue;
                    }
                    Command::Boot(image) => {
                        let _ = out.send(Event::Panel(radio3d::leds::Leds::UNKNOWN, Instant::now()));
                        let result = boot(&client, &image).map_err(|e| e.to_string());
                        if let Ok(new) = &result {
                            info = new.clone();
                            let _ = out.send(Event::Radios(client.radios().map_err(|e|
                                format!("Could not list the card's radios: {e}"))));
                        }
                        let _ = out.send(Event::BootFinished(result));
                        next_info = Instant::now();
                        continue;
                    }
                };
                let message = match result {
                    Ok(()) => "Ready".to_owned(),
                    Err(e) => e.to_string(),
                };
                let _ = out.send(Event::Status(message));
            }
            Err(mpsc::RecvTimeoutError::Disconnected) => return,
            Err(mpsc::RecvTimeoutError::Timeout) => {}
        }
        if Instant::now() >= next_info {
            match client.info() {
                Ok(new) => {
                    let changed = new.radio != info.radio || new.tag != info.tag;
                    client.follow_debug(&new);
                    if changed {
                        let _ = out.send(Event::Radios(client.radios().map_err(|e|
                            format!("Could not list the card's radios: {e}"))));
                    }
                    info = new;
                    let _ = out.send(Event::Info(info.clone()));
                }
                Err(e) => {
                    let _ = out.send(Event::ConnectionFailed(crate::onboarding::connection_help(&e.to_string())));
                    return;
                }
            }
            if panel_radio(&info.radio) {
                let status=client.iq_status().unwrap_or_else(|e|e.to_string());
                let _=out.send(Event::IqStatus(status));
            }
            next_info = Instant::now() + Duration::from_secs(2);
        }
        if Instant::now() >= next_panel {
            if crate::radio::name(&info) == "ic7300" {
                let at = Instant::now();
                let leds = client.panel_leds().unwrap_or(radio3d::leds::Leds::UNKNOWN);
                let _ = out.send(Event::Panel(leds, at));
            }
            next_panel = Instant::now() + Duration::from_millis(250);
        }
        if feature_watch && Instant::now() >= next_features {
            let _ = out.send(Event::Rf(crate::rf::Model::refresh(&client).map_err(|e|e.to_string())));
            let _ = out.send(Event::Gps(crate::gps::Model::refresh(&client).map_err(|e|e.to_string())));
            next_features = Instant::now() + Duration::from_secs(2);
        }
        if wifi_watch && Instant::now() >= next_wifi {
            let _ = out.send(Event::Wifi(client.wifi_snapshot().map_err(|e| e.to_string())));
            next_wifi = Instant::now() + Duration::from_secs(2);
        }
        if Instant::now() >= next_frame {
            if info.lcd.byte_len().is_ok() {
                // Measure the real request, not spacing between UI events.
                let started = Instant::now();
                let result = client.lcd(info.lcd);
                let poll = crate::capture::Poll {
                    finished: Instant::now(),
                    elapsed: started.elapsed(),
                    bytes: if result.is_ok() {
                        info.lcd.byte_len().unwrap_or(0)
                    } else { 0 },
                    refused: result.as_ref().err()
                        .is_some_and(|e| e.kind() == io::ErrorKind::ConnectionRefused),
                };
                let _ = out.send(Event::LcdPoll(poll));
                match result {
                    Ok(rgb) => {
                        let _ = out.send(Event::Frame(info.lcd, rgb));
                    }
                    Err(e) => {
                        let _ = out.send(Event::LcdError(e.to_string()));
                    }
                }
            }
            next_frame = Instant::now() + Duration::from_millis(250);
        }
        if Instant::now() >= next_log {
            match client.log() {
                Ok(bytes) => {
                    let _ = out.send(Event::Log(bytes));
                }
                Err(e) => {
                    let _ = out.send(Event::LogError(e.to_string()));
                }
            }
            next_log = Instant::now() + Duration::from_secs(1);
        }
    }
}

fn panel_radio(radio: &str) -> bool { crate::panel::for_radio(radio).is_some() }
