//! Hardware binding for wifi_radio::Controller. Compiled only for wifi-radio.
use super::*;
use cyw43::station::Credential;
use crate::wifi_radio::{Controller, Driver, LINK};
use hv_core::wifi_radio::{Action, Ap, Credential as RadioCredential, State as RadioState};

impl Wifi {
    pub(in super::super) fn radio_requested(&self) -> bool {
        self.radio.request.action != Action::Fallback
            || LINK.request().is_some_and(|r| r.action != Action::Fallback)
    }
    pub(in super::super) fn radio_scan(&mut self) {
        if self.ap.running() {
            return;
        }
        let Some(s) = self.station.as_mut() else {
            return;
        };
        if self.scan_active && !s.scanning {
            self.scan_active = false;
            let mut scan = hv_core::wifi_radio::Scan::EMPTY;
            for (out, n) in scan.entries.iter_mut().zip(s.networks.iter().take(30)) {
                out[..n.ssid.len()].copy_from_slice(&n.ssid);
                out[32..38].copy_from_slice(&n.bssid);
                out[38] = n.ssid.len() as u8;
                out[39] = n.rssi.clamp(-128, 127) as i8 as u8;
                out[40..42].copy_from_slice(
                    &(match n.security {
                        cyw43::station::Security::Open => 0u16,
                        cyw43::station::Security::Wpa2 => 2,
                        _ => 1,
                    })
                    .to_le_bytes(),
                );
                out[42] = n.channel as u8;
                scan.count += 1;
            }
            LINK.scan_report(scan);
        } else if LINK.scan_wanted() && !s.scanning && !matches!(s.state, State::Joining) {
            if s.scan().is_err() {
                LINK.scan_report(hv_core::wifi_radio::Scan::EMPTY);
            } else {
                self.scan_active = true;
            }
        }
    }
    pub(super) fn radio_step(&mut self, now: u64) -> bool {
        let Some(request) = LINK.request() else {
            return false;
        };
        if request.action == Action::Fallback {
            if self.radio.request.action != Action::Fallback {
                if let Err(e) = Driver::stop(self).and_then(|_| {
                    self.station.as_mut().ok_or("wifi-radio: chip is unavailable")?.enable_apsta()
                }) {
                    self.fail(e, now);
                    return true;
                }
                self.radio = Controller::new();
                self.policy = Policy::new(now / 1000);
                self.generation = self.generation.wrapping_add(1);
                self.next_poll = now;
            }
            return false;
        }
        if now < self.next_poll {
            return true;
        }
        self.next_poll = now + POLL_US;
        let mut controller = core::mem::replace(&mut self.radio, Controller::new());
        let changed = controller.request != request;
        controller.step(self, request, now / 1000);
        if matches!(request.action, Action::Stop)
            && self.station.as_ref().is_some_and(|s| s.scanning)
        {
            self.poll(now);
        }
        if changed {
            let mode = match request.action {
                Action::Station { .. } => "station",
                Action::AccessPoint(_) => "AP",
                Action::Stop => "off",
                _ => "rejected",
            };
            print_line(format_args!("wifi-radio: {mode} requested by the radio"));
        }
        if let Some(e) = controller.error.take() {
            print_line(format_args!("{e}"));
        }
        self.radio = controller;
        true
    }
}
impl Driver for Wifi {
    fn stop(&mut self) -> Result<(), &'static str> {
        let Some(s) = self.station.as_mut() else {
            return Err("wifi-radio: chip is unavailable");
        };
        s.stop_ap()?;
        s.protocol.select_interface(0);
        self.mac = Some(s.mac);
        if self.ap.running() {
            if let Err(e) = self.ap.stop(&mut s.protocol) {
                wl_on(false);
                self.error = Some(e);
                return Err(e);
            }
            print_line(format_args!("wifi-radio: AP stopped"));
        }
        self.scan_active = false;
        if let Err(e) = s.forget() {
            wl_on(false);
            self.error = Some(e);
            return Err(e);
        }
        self.old = State::Idle;
        given::LINKED.store(false, Ordering::Relaxed);
        Ok(())
    }
    fn station(&mut self, c: RadioCredential) -> Result<(), &'static str> {
        let s = self
            .station
            .as_mut()
            .ok_or("wifi-radio: chip is unavailable")?;
        s.join(Credential::new(c.ssid(), c.key())?)
    }
    fn ap(&mut self, a: Ap) -> Result<(), &'static str> {
        let s = self
            .station
            .as_mut()
            .ok_or("wifi-radio: chip is unavailable")?;
        if s.protocol.chip.firmware()? != cyw43::chip::Firmware::Cyw43455 {
            return Err("wifi-radio: AP requires the Pi 4 CYW43455 STA+AP firmware");
        }
        let credential = Credential::new(a.credential.ssid(), a.credential.key())?;
        self.ap.start(
            &mut s.protocol,
            cyw43::ap::Config {
                credential: &credential,
                channel: a.channel,
                hidden: a.hidden,
                max_stations: a.max_stations,
            },
        )?;
        given::LINKED.store(true, Ordering::Relaxed);
        print_line(format_args!(
            "wifi-radio: WPA2 AP started, channel {}, max stations {}",
            a.channel, a.max_stations
        ));
        Ok(())
    }
    fn poll(&mut self) -> Result<RadioState, &'static str> {
        if self.ap.running() {
            let s = self
                .station
                .as_mut()
                .ok_or("wifi-radio: chip is unavailable")?;
            for _ in 0..16 {
                if !s.protocol.poll()? {
                    break;
                }
            }
            while s.protocol.event().is_some() {}
            self.frames_in = s.protocol.frames_read;
            return Ok(RadioState::Linked);
        }
        self.poll(micros());
        let s = self
            .station
            .as_ref()
            .ok_or("wifi-radio: chip polling failed")?;
        Ok(match s.state {
            State::Idle | State::Lost => RadioState::Idle,
            State::Joining => RadioState::Joining,
            State::Linked => RadioState::Linked,
            State::Failed => RadioState::Failed,
        })
    }
    fn rssi(&mut self) -> Result<i16, &'static str> {
        let s = self
            .station
            .as_mut()
            .ok_or("wifi-radio: chip is unavailable")?;
        let r = s.protocol.ioctl(127, false, &[0; 12], 12)?;
        Ok(cyw43::protocol::le32(&r, 0)? as i32 as i16)
    }
    fn stations(&mut self) -> Result<u8, &'static str> {
        let s = self
            .station
            .as_mut()
            .ok_or("wifi-radio: chip is unavailable")?;
        let r = s
            .protocol
            .ioctl(159, false, &10u32.to_le_bytes(), 4 + 6 * 10)?;
        Ok(cyw43::protocol::le32(&r, 0)?.min(10) as u8)
    }
}

pub(super) fn usable(w: &Wifi) -> bool {
    w.ap.running() || w.station.as_ref().is_some_and(|s| s.ap || s.state == State::Linked)
}
