// A model of an xHCI controller and the Pi 400's USB tree behind it,
// shared by the driver's tests (xhci.rs) and the kernel adapter's
// (hcd.rs) with include!, so both run against one model. What it
// models, and what it refuses, is in xhci.rs's header.
//
// hv's additions: `stream` puts an AKP03E-shaped device (0300:3002, a
// HID interface with interrupt IN and OUT, a report descriptor with a
// 1024-byte output report) where the keyboard is, interrupt OUT
// transfers are taken and kept (`out_reports`), reports are any length,
// and `unplug`/`plug` change the hub port as a hand would.
//
// And for the USB stick: `with_stick` puts a SuperSpeed mass storage
// device on USB 3 root port 2 (the Pi 4's blue socket), with bulk IN 1
// and bulk OUT 2 of 1024 bytes and their companions' bursts. Its bulk
// OUT transfers are kept (`stick_out`); its bulk INs are answered from
// `stick_in`, or stall when `stick_stall_in` is set, or wait for ever.


use vl805::{Bus, Clock};
#[allow(unused_imports)] // `usb::` and `xhci::` are used by some of the including tests only
use vl805::usb::{self, Setup, Speed};
#[allow(unused_imports)]
use vl805::xhci::{self, Memory, NoCache, Xhci, code, reg, trb};
use std::cell::{Cell, RefCell};
use std::collections::VecDeque;

const BASE: usize = vl805::pcie::CPU_WINDOW;
const CAPLENGTH: usize = 0x20;
const RTSOFF: usize = 0x1000;
const DBOFF: usize = 0x2000;
const EXT_CAPS: usize = 0x400;
const PORTS: usize = 5;
const MAX_SLOTS: u8 = 8;
const CTX: usize = 16; // 64-byte contexts

const HUB_PORTS: u8 = 4;
const KEYBOARD_PORT: u8 = 3;
/// wHubCharacteristics with TT think time code 3 (bits 6:5).
const HUB_CHARACTERISTICS: u16 = 0x00E9;

fn rd32(a: u64) -> u32 {
    unsafe { core::ptr::read_volatile(a as usize as *const u32) }
}
fn wr32(a: u64, v: u32) {
    unsafe { core::ptr::write_volatile(a as usize as *mut u32, v) }
}
fn rd64(a: u64) -> u64 {
    rd32(a) as u64 | (rd32(a + 4) as u64) << 32
}
fn read_trb(a: u64) -> [u32; 4] {
    [rd32(a), rd32(a + 4), rd32(a + 8), rd32(a + 12)]
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum DeviceId {
    Hub,
    Keyboard,
    Stick,
}

#[derive(Clone, Copy, Default)]
struct Endpoint {
    dequeue: u64,
    cycle: bool,
    halted: bool,
    mps: u32,
    /// The Interval field it was configured with (6.2.3.6).
    interval: u32,
}

#[derive(Clone, Default)]
struct Slot {
    enabled: bool,
    device: Option<DeviceId>,
    address: u8,
    output: u64,
    hub_ports: u8,
    hub_ttt: u32,
    is_hub: bool,
    eps: [Endpoint; 32],
}

/// The hub's state, as the hub class sees it.
#[derive(Clone, Default)]
struct HubState {
    configured: bool,
    powered: [bool; 5],
    reset_done: [bool; 5],
    enabled: [bool; 5],
    change: [u16; 5],
    status_extra: [u16; 5],
}

#[derive(Clone, Default)]
struct KeyboardState {
    requests: Vec<Setup>,
    configured: bool,
    protocol: u16,
}

/// RTL8152 register protocol (independent of the driver's helpers).
/// Byte enables, the OCP window, self-clearing resets and delayed list
/// readiness are modeled; no network or physical MMIO is used.
#[derive(Clone)]
struct RtlModel {
    registers: std::collections::HashMap<(u16, u16), u8>,
    requests: Vec<(Setup, Vec<u8>)>,
    list_wait: usize,
    mac_stuck: bool,
    phy_stuck: bool,
    mac_resets: usize,
}
impl RtlModel {
    fn new(version: u16) -> Self {
        let mut r = Self { registers: Default::default(), requests: Vec::new(), list_wait: 0, mac_stuck: false, phy_stuck: false, mac_resets: 0 };
        r.put16(0x100, 0xe612, version);
        r.put16(0x100, 0xe84e, 0x0200); // OOB link list ready
        r.put16(0x200, 0xe000, 0x0100); // ALDPS ready
        r.put16(0x200, 0xa402, 0x0024); // link and negotiation complete
        r.put16(0x200, 0xa40a, 0x05e1); // link partner, 100 full + pause
        for (i, b) in [2, 0xda, 0x81, 0x52, 0, 1].iter().enumerate() {
            r.registers.insert((0x100, 0xc000 + i as u16), *b);
        }
        r
    }
    fn get16(&self, block: u16, reg: u16) -> u16 {
        u16::from_le_bytes([*self.registers.get(&(block, reg)).unwrap_or(&0), *self.registers.get(&(block, reg + 1)).unwrap_or(&0)])
    }
    fn put16(&mut self, block: u16, reg: u16, v: u16) {
        for (i, b) in v.to_le_bytes().iter().enumerate() { self.registers.insert((block, reg + i as u16), *b); }
    }
    fn control(&mut self, s: Setup, out: &[u8]) -> Result<Vec<u8>, ()> {
        assert_eq!(s.request, 5);
        assert_eq!(s.value & 3, 0, "aligned Realtek register word");
        assert!(s.length == 4 || (s.value == 0xc000 && s.length == 8));
        self.requests.push((s, out.to_vec()));
        let mut block = s.index & 0x100;
        let mut reg = s.value;
        if block == 0x100 && reg & 0xf000 == 0xb000 {
            reg = self.get16(0x100, 0xe86c) | (reg & 0x0fff);
            block = 0x200;
        }
        if s.request_type == 0x40 {
            assert_eq!(out.len(), s.length as usize);
            for (i, b) in out.iter().enumerate() {
                if s.index & (1 << i) != 0 {
                    let addr = reg + i as u16;
                    let mut v = *b;
                    if block == 0x100 && addr == 0xe84f {
                        // LINK_LIST_READY is read-only, even while false
                        // during the model's delayed readiness window.
                        v = (v & !2) | (self.registers.get(&(block, addr)).copied().unwrap_or(0) & 2);
                    }
                    if block == 0x100 && addr == 0xe813 && v & 0x10 != 0 {
                        self.mac_resets += 1;
                        if !self.mac_stuck { v &= !0x10; }
                    }
                    if block == 0x200 && addr == 0xa401 && !self.phy_stuck { v &= !0x80; }
                    self.registers.insert((block, addr), v);
                }
            }
            return Ok(out.to_vec());
        }
        assert_eq!(s.request_type, 0xc0);
        assert_eq!(s.index & 0xff, 0, "reads have no byte enables");
        let mut bytes: Vec<_> = (0..s.length).map(|i| *self.registers.get(&(block, reg + i)).unwrap_or(&0)).collect();
        if block == 0x100 && reg == 0xe84c && self.list_wait != 0 {
            self.list_wait -= 1;
            bytes[3] &= !2;
        }
        Ok(bytes)
    }
}

struct State {
    #[cfg(feature="usb-gps")] cdc: Option<CdcModel>,
    #[cfg(feature = "usb-audio")] audio: Option<AudioModel>,
    #[cfg(feature = "usb-audio")] hold_commands: bool,
    #[cfg(feature = "usb-audio")] hold_controls: bool,
    usbcmd: u32,
    usbsts: u32,
    config: u32,
    crcr: u64,
    dcbaap: u64,
    erstsz: u32,
    erstba: u64,
    erdp: u64,
    erdp_writes: u32,
    portsc: [u32; PORTS + 1],
    cmd_dequeue: u64,
    cmd_cycle: bool,
    event_base: u64,
    event_size: u64,
    event_enqueue: u64,
    event_cycle: bool,
    slots: Vec<Slot>,
    next_address: u8,
    scratchpads: u32,
    cnr_reads: u32,
    hub: HubState,
    keyboard: KeyboardState,
    /// Whether the keyboard answers at all (a dead device, for the
    /// failure test).
    keyboard_present: bool,
    keyboard_port: u8,
    keyboard_on_root: bool,
    keyboard_speed: Speed,
    reports: VecDeque<Vec<u8>>,
    stream: bool,
    out_reports: Vec<Vec<u8>>,
    /// IN transfers waiting on a device: (slot, dci, TRB, buffer, length).
    pending_in: Vec<(usize, usize, u64, u64, u32)>,
    /// The keyboard has a second HID interface (media keys, endpoint 2
    /// IN), as the Pi 400's does; nothing ever arrives on it.
    keyboard_media: bool,
    log: Vec<String>,
    injected: VecDeque<[u32; 4]>,
    stick: bool,
    axge: bool,
    rtl8152: Option<RtlModel>,
    axge_registers: std::collections::HashMap<(u8,u16,u16), Vec<u8>>,
    axge_requests: Vec<(Setup, Vec<u8>)>,
    stick_out: Vec<Vec<u8>>,
    stick_in: VecDeque<Vec<u8>>,
    stick_stall_in: bool,
    /// Each bulk endpoint as configured: dci, type, burst, packet size.
    stick_eps: Vec<(usize, u32, u32, u32)>,
    stick_halts_cleared: Vec<u16>,
}

#[cfg(feature="usb-gps")]
struct CdcModel { vendor:u16, configuration:Vec<u8>, requests:Vec<(Setup,Vec<u8>)> }
#[cfg(feature="usb-gps")]
fn cdc_configuration()->Vec<u8> {
    // u-blox 7 shaped CDC-ACM function: control/notification interface 0,
    // data interface 1, EP1 bulk IN and EP2 bulk OUT. Facts, not a dump.
    vec![9,2,67,0,2,1,0,0x80,50,
        9,4,0,0,1,2,2,1,0,
        5,0x24,0,0x10,1, 5,0x24,1,0,1, 4,0x24,2,2, 5,0x24,6,0,1,
        7,5,0x83,3,8,0,16,
        9,4,1,0,2,0x0a,0,0,0, 7,5,0x81,2,64,0,0, 7,5,2,2,64,0,0]
}
#[cfg(feature="usb-gps")]
impl Fake {
    fn cdc(vendor:u16)->Self {
        let f=Self::new();let mut st=f.st.borrow_mut();st.keyboard_speed=Speed::Full;
        st.cdc=Some(CdcModel {vendor,configuration:cdc_configuration(),requests:Vec::new()});drop(st);f
    }
    fn cdc_control(&self,s:Setup,out:&[u8])->Result<Vec<u8>,()> {
        let mut st=self.st.borrow_mut();let c=st.cdc.as_mut().unwrap();
        c.requests.push((s,out.to_vec()));
        match (s.request_type,s.request) {
            (0x80,6) if s.value>>8==1=>{
                let mut d=[18,1,0,2,2,0,0,64,0,0,0xa7,1,0,1,1,2,0,1];
                d[8..10].copy_from_slice(&c.vendor.to_le_bytes());Ok(d[..(s.length as usize).min(18)].to_vec())
            }
            (0x80,6) if s.value>>8==2=>Ok(c.configuration[..(s.length as usize).min(c.configuration.len())].to_vec()),
            (0,9)=>{assert_eq!(s.value,1);Ok(vec![])},
            (0x21,0x20)=>{assert_eq!((s.index,s.length),(0,7));assert_eq!(&out[4..],&[0,0,8]);Ok(vec![])},
            (0x21,0x22)=>{assert_eq!((s.index,s.value),(0,0), "DTR and RTS must stay inactive");Ok(vec![])},
            _=>Err(())
        }
    }
}

struct Fake {
    st: RefCell<State>,
    now: Cell<u64>,
    clock_step: Cell<u64>,
}

impl Clock for Fake {
    fn micros(&self) -> u64 {
        self.now.set(self.now.get() + self.clock_step.get());
        self.now.get()
    }
}

impl Fake {
    fn new() -> Fake {
        let mut portsc = [0u32; PORTS + 1];
        portsc[1] = reg::PORT_CONNECTED | reg::PORT_CONNECT_CHANGE;
        Fake {
            st: RefCell::new(State {
                #[cfg(feature="usb-gps")] cdc: None,
                #[cfg(feature = "usb-audio")] audio: None,
                #[cfg(feature = "usb-audio")] hold_commands: false,
                #[cfg(feature = "usb-audio")] hold_controls: false,
                usbcmd: 0,
                usbsts: reg::STS_HALTED,
                config: 0,
                crcr: 0,
                dcbaap: 0,
                erstsz: 0,
                erstba: 0,
                erdp: 0,
                erdp_writes: 0,
                portsc,
                cmd_dequeue: 0,
                cmd_cycle: true,
                event_base: 0,
                event_size: 0,
                event_enqueue: 0,
                event_cycle: true,
                slots: vec![Slot::default(); MAX_SLOTS as usize + 1],
                next_address: 1,
                scratchpads: 4,
                cnr_reads: 0,
                hub: HubState::default(),
                keyboard: KeyboardState::default(),
                keyboard_present: true, keyboard_port: KEYBOARD_PORT,
                keyboard_on_root: false,
                keyboard_speed: Speed::Full,
                reports: VecDeque::new(),
                stream: false,
                out_reports: Vec::new(),
                pending_in: Vec::new(),
                keyboard_media: false,
                log: Vec::new(),
                injected: VecDeque::new(),
                stick: false,
                rtl8152: None,
                axge: false, axge_registers: Default::default(), axge_requests: Vec::new(),
                stick_out: Vec::new(),
                stick_in: VecDeque::new(),
                stick_stall_in: false,
                stick_eps: Vec::new(),
                stick_halts_cleared: Vec::new(),
            }),
            now: Cell::new(0),
            clock_step: Cell::new(100),
        }
    }

    fn log(&self, s: String) {
        self.st.borrow_mut().log.push(s);
    }

    /// A USB 3 stick in root port 2, connected at SuperSpeed.
    fn with_stick() -> Fake {
        let f = Fake::new();
        {
            let mut st = f.st.borrow_mut();
            st.stick = true;
            st.portsc[2] = reg::PORT_CONNECTED | reg::PORT_CONNECT_CHANGE;
        }
        f
    }

    /// The device on the hub's port is pulled out, or put back: the hub
    /// reports the connection change, as on a real one.
    fn unplug(&self) {
        let mut st = self.st.borrow_mut();
        let port=st.keyboard_port as usize; st.keyboard_present = false;
        st.hub.enabled[port] = false;
        st.hub.reset_done[port] = false;
        st.hub.change[port] |= usb::hub::CHANGE_CONNECTION;
        st.pending_in.clear();
    }

    fn plug(&self) {
        let mut st = self.st.borrow_mut();
        let port=st.keyboard_port as usize; st.keyboard_present = true;
        st.hub.change[port] |= usb::hub::CHANGE_CONNECTION;
    }

    /// A port status change event for `port`, as a device plugged in
    /// mid-command would raise (6.4.2.3).
    fn inject_port_change(&self, port: u8) {
        self.st.borrow_mut().injected.push_back([(port as u32) << 24, 0, (code::SUCCESS as u32) << 24, trb::control(trb::PORT_STATUS_CHANGE)]);
    }

    /// The keyboard sends a report: completes a waiting IN transfer now,
    /// or queues for the next.
    fn press(&self, report: &[u8]) {
        let pending = {
            let mut st = self.st.borrow_mut();
            st.reports.push_back(report.to_vec());
            let i = st.pending_in.iter().position(|p| p.1 == 3);
            i.map(|i| st.pending_in.remove(i))
        };
        if let Some((slot, dci, trb_addr, buf, len)) = pending {
            self.complete_in(slot, dci, trb_addr, buf, len);
        }
    }

    fn complete_in(&self, slot: usize, dci: usize, trb_addr: u64, buf: u64, len: u32) {
        let report = self.st.borrow_mut().reports.pop_front().unwrap();
        let n = (len as usize).min(report.len());
        for k in 0..n {
            unsafe { core::ptr::write_volatile((buf + k as u64) as usize as *mut u8, report[k]) };
        }
        let residual = len - n as u32;
        let c = if residual > 0 { code::SHORT_PACKET } else { code::SUCCESS };
        self.post_transfer_event(slot, dci, trb_addr, residual, c);
        let _ = self.st.borrow_mut().slots[slot].eps[dci].dequeue;
    }

    fn post_event(&self, w: [u32; 4]) {
        let mut st = self.st.borrow_mut();
        assert!(st.event_base != 0 && st.event_size != 0, "event ring not set up");
        let at = st.event_base + st.event_enqueue * 16;
        let cycle = st.event_cycle as u32;
        wr32(at, w[0]);
        wr32(at + 4, w[1]);
        wr32(at + 8, w[2]);
        wr32(at + 12, (w[3] & !1) | cycle);
        st.event_enqueue += 1;
        if st.event_enqueue == st.event_size {
            st.event_enqueue = 0;
            st.event_cycle = !st.event_cycle;
        }
    }

    fn post_completion(&self, trb_addr: u64, c: u8, slot: u8) {
        self.post_event([trb_addr as u32, (trb_addr >> 32) as u32, (c as u32) << 24, trb::control(trb::COMMAND_COMPLETION) | (slot as u32) << 24]);
    }

    fn post_transfer_event(&self, slot: usize, dci: usize, trb_addr: u64, residual: u32, c: u8) {
        self.post_event([
            trb_addr as u32,
            (trb_addr >> 32) as u32,
            (c as u32) << 24 | (residual & 0xff_ffff),
            trb::control(trb::TRANSFER_EVENT) | (dci as u32) << 16 | (slot as u32) << 24,
        ]);
    }

    /// Run the command ring from the dequeue pointer while TRBs are ours.
    fn run_commands(&self) {
        #[cfg(feature = "usb-audio")] if self.st.borrow().hold_commands { return; }
        loop {
            let (at, cycle) = {
                let st = self.st.borrow();
                (st.cmd_dequeue, st.cmd_cycle)
            };
            let w = read_trb(at);
            if (w[3] & 1 != 0) != cycle {
                return;
            }
            let ty = trb::ty(w[3]);
            if ty == trb::LINK {
                let mut st = self.st.borrow_mut();
                st.cmd_dequeue = w[0] as u64 | (w[1] as u64) << 32;
                if w[3] & trb::TOGGLE_CYCLE != 0 {
                    st.cmd_cycle = !st.cmd_cycle;
                }
                continue;
            }
            self.st.borrow_mut().cmd_dequeue = at + 16;
            let slot = (w[3] >> 24) as usize;
            let param = w[0] as u64 | (w[1] as u64) << 32;
            match ty {
                trb::NOOP_COMMAND => self.post_completion(at, code::SUCCESS, 0),
                trb::ENABLE_SLOT => {
                    let mut st = self.st.borrow_mut();
                    let free = (1..=MAX_SLOTS as usize).find(|&s| !st.slots[s].enabled);
                    match free {
                        Some(s) => {
                            st.slots[s] = Slot { enabled: true, ..Slot::default() };
                            drop(st);
                            self.log(format!("enable slot -> {s}"));
                            self.post_completion(at, code::SUCCESS, s as u8);
                        }
                        None => {
                            drop(st);
                            self.post_completion(at, code::NO_SLOTS, 0);
                        }
                    }
                }
                trb::ADDRESS_DEVICE => {
                    let c = self.address_device(slot, param, w[3] & trb::BSR != 0);
                    self.post_completion(at, c, slot as u8);
                }
                trb::CONFIGURE_ENDPOINT => {
                    let c = self.configure_endpoint(slot, param);
                    self.post_completion(at, c, slot as u8);
                }
                trb::EVALUATE_CONTEXT => {
                    let c = self.evaluate_context(slot, param);
                    self.post_completion(at, c, slot as u8);
                }
                trb::RESET_ENDPOINT => {
                    let dci = ((w[3] >> 16) & 0x1f) as usize;
                    let mut st = self.st.borrow_mut();
                    let c = if st.slots[slot].eps[dci].halted {
                        st.slots[slot].eps[dci].halted = false;
                        code::SUCCESS
                    } else {
                        code::CONTEXT_STATE
                    };
                    drop(st);
                    self.log(format!("reset endpoint slot {slot} dci {dci}"));
                    self.post_completion(at, c, slot as u8);
                }
                trb::DISABLE_SLOT => {
                    let mut st = self.st.borrow_mut();
                    let c = if slot >= 1 && slot <= MAX_SLOTS as usize && st.slots[slot].enabled {
                        // 4.6.4: the slot's endpoints stop; nothing
                        // pending on them completes.
                        st.slots[slot] = Slot::default();
                        st.pending_in.retain(|p| p.0 != slot);
                        #[cfg(feature = "usb-audio")] if let Some(a) = st.audio.as_mut() { a.pending.retain(|p| p.slot != slot); }
                        code::SUCCESS
                    } else {
                        code::SLOT_NOT_ENABLED
                    };
                    drop(st);
                    self.log(format!("disable slot {slot}"));
                    self.post_completion(at, c, slot as u8);
                }
                trb::STOP_ENDPOINT => {
                    let dci = ((w[3] >> 16) & 0x1f) as usize;
                    let stopped = {
                        let mut st = self.st.borrow_mut();
                        let i = st.pending_in.iter().position(|p| p.0 == slot && p.1 == dci);
                        i.map(|i| st.pending_in.remove(i))
                    };
                    // 4.6.9: the transfer in progress completes as Stopped.
                    if let Some((_, _, t, _, len)) = stopped {
                        self.post_transfer_event(slot, dci, t, len, 26);
                    }
                    self.log(format!("stop endpoint slot {slot} dci {dci}"));
                    self.post_completion(at, code::SUCCESS, slot as u8);
                }
                trb::SET_TR_DEQUEUE => {
                    let dci = ((w[3] >> 16) & 0x1f) as usize;
                    let mut st = self.st.borrow_mut();
                    st.slots[slot].eps[dci].dequeue = param & !0xf;
                    // The TRB the dequeue pointer moved past is abandoned.
                    st.pending_in.retain(|p| !(p.0 == slot && p.1 == dci));
                    st.slots[slot].eps[dci].cycle = param & 1 != 0;
                    drop(st);
                    self.log(format!("set tr dequeue slot {slot} dci {dci}"));
                    self.post_completion(at, code::SUCCESS, slot as u8);
                }
                other => panic!("unexpected command TRB type {other}"),
            }
        }
    }

    /// Which device sits where the slot context says, per the tree.
    fn locate(&self, route: u32, root_port: u32, speed: u32, parent_slot: usize, parent_port: u32, ttt: u32) -> Result<DeviceId, u8> {
        let st = self.st.borrow();
        if root_port == 2 && st.stick {
            return if route == 0 && speed == Speed::Super as u32 && parent_slot == 0 { Ok(DeviceId::Stick) } else { Err(code::TRANSACTION) };
        }
        if root_port != 1 {
            return Err(code::TRANSACTION);
        }
        if st.keyboard_on_root {
            return if route == 0 && speed == st.keyboard_speed as u32 { Ok(if st.axge || st.rtl8152.is_some() { DeviceId::Stick } else { DeviceId::Keyboard }) } else { Err(code::TRANSACTION) };
        }
        if route == 0 {
            return if speed == Speed::High as u32 { Ok(DeviceId::Hub) } else { Err(code::TRANSACTION) };
        }
        // Behind the hub: the hub's slot must be configured as a hub and
        // the child's TT fields must name it (4.5.2, 6.2.2).
        let hub_slot = (1..=MAX_SLOTS as usize).find(|&s| st.slots[s].device == Some(DeviceId::Hub));
        let Some(hs) = hub_slot else { return Err(code::TRANSACTION) };
        if !st.slots[hs].is_hub || st.slots[hs].hub_ports != HUB_PORTS {
            return Err(code::PARAMETER);
        }
        if route != st.keyboard_port as u32 || !st.keyboard_present {
            return Err(code::TRANSACTION);
        }
        if !st.hub.enabled[st.keyboard_port as usize] {
            return Err(code::TRANSACTION);
        }
        if speed != st.keyboard_speed as u32 {
            return Err(code::TRANSACTION);
        }
        // 6.2.2: TTT is the hub's field; a child carrying one is a
        // Parameter Error (the VL805 said so on the board, 12 Nov).
        if (if st.keyboard_speed == Speed::High { parent_slot != 0 || parent_port != 0 } else { parent_slot != hs || parent_port != st.keyboard_port as u32 }) || ttt != 0 {
            return Err(code::PARAMETER);
        }
        Ok(if st.axge || st.rtl8152.is_some() { DeviceId::Stick } else { DeviceId::Keyboard })
    }

    fn address_device(&self, slot: usize, input: u64, bsr: bool) -> u8 {
        assert!(!bsr, "the driver lets the controller send SET_ADDRESS");
        let add = rd32(input + 4);
        if add & 0b11 != 0b11 {
            return code::PARAMETER;
        }
        let s = input + (CTX * 4) as u64;
        let (dw0, dw1, dw2) = (rd32(s), rd32(s + 4), rd32(s + 8));
        let route = dw0 & 0xf_ffff;
        let speed = (dw0 >> 20) & 0xf;
        let entries = dw0 >> 27;
        let root_port = (dw1 >> 16) & 0xff;
        let (parent_slot, parent_port, ttt) = ((dw2 & 0xff) as usize, (dw2 >> 8) & 0xff, (dw2 >> 16) & 3);
        if entries < 1 {
            return code::PARAMETER;
        }
        let e = input + (2 * CTX * 4) as u64;
        let ep_ty = (rd32(e + 4) >> 3) & 7;
        let mps = rd32(e + 4) >> 16;
        let deq = rd64(e + 8);
        if ep_ty != 4 || deq & !0xf == 0 {
            return code::PARAMETER;
        }
        let dev = match self.locate(route, root_port, speed, parent_slot, parent_port, ttt) {
            Ok(d) => d,
            Err(c) => return c,
        };
        let expect_mps = Speed::from_id(speed).unwrap().default_mps0() as u32;
        if mps != expect_mps {
            return code::PARAMETER;
        }
        let mut st = self.st.borrow_mut();
        let dcbaa = st.dcbaap;
        let output = rd64(dcbaa + slot as u64 * 8);
        if output == 0 {
            return code::PARAMETER;
        }
        let address = st.next_address;
        st.next_address += 1;
        let sl = &mut st.slots[slot];
        sl.device = Some(dev);
        sl.address = address;
        sl.output = output;
        sl.eps[1] = Endpoint { dequeue: deq & !0xf, cycle: deq & 1 != 0, halted: false, mps, interval: 0 };
        // Output slot context: what we were given, with the address and
        // the Addressed state; endpoint 0 in the Running state.
        wr32(output, dw0);
        wr32(output + 4, dw1);
        wr32(output + 8, dw2);
        wr32(output + 12, address as u32 | 2 << 27);
        for k in 0..8 {
            wr32(output + (CTX * 4) as u64 + k * 4, rd32(e + k * 4));
        }
        wr32(output + (CTX * 4) as u64, 1);
        drop(st);
        self.log(format!("address device slot {slot} -> {dev:?} route {route:#x} speed {speed} parent {parent_slot}/{parent_port} ttt {ttt}"));
        code::SUCCESS
    }

    fn configure_endpoint(&self, slot: usize, input: u64) -> u8 {
        let (drop_flags, add) = (rd32(input), rd32(input + 4));
        if drop_flags != 0 {
            return code::PARAMETER;
        }
        let mut st = self.st.borrow_mut();
        if !st.slots[slot].enabled || st.slots[slot].device.is_none() {
            return code::SLOT_NOT_ENABLED;
        }
        let output = st.slots[slot].output;
        if add & 1 != 0 {
            let s = input + (CTX * 4) as u64;
            let (dw0, dw1, dw2) = (rd32(s), rd32(s + 4), rd32(s + 8));
            let sl = &mut st.slots[slot];
            sl.is_hub = dw0 & (1 << 26) != 0;
            sl.hub_ports = (dw1 >> 24) as u8;
            sl.hub_ttt = (dw2 >> 16) & 3;
            if sl.is_hub && sl.device != Some(DeviceId::Hub) {
                return code::PARAMETER;
            }
            wr32(output, dw0);
            wr32(output + 4, dw1);
            wr32(output + 8, dw2);
        }
        let mut configured = Vec::new();
        for dci in 2..32usize {
            if add & (1 << dci) == 0 {
                continue;
            }
            let e = input + ((dci + 1) * CTX * 4) as u64;
            let (dw0, dw1) = (rd32(e), rd32(e + 4));
            let deq = rd64(e + 8);
            let ty = (dw1 >> 3) & 7;
            if deq & !0xf == 0 || ty == 0 {
                return code::PARAMETER;
            }
            if st.slots[slot].device == Some(DeviceId::Stick) {
                assert!(ty == 2 || ty == 6, "the stick's endpoints are bulk");
                assert_eq!((dw0 >> 16) & 0xff, 0, "a bulk endpoint has no interval");
                let burst = (dw1 >> 8) & 0xff;
                st.stick_eps.push((dci, ty, burst, dw1 >> 16));
            } else {
                #[cfg(feature="usb-gps")] let cdc=st.cdc.is_some();
                #[cfg(not(feature="usb-gps"))] let cdc=false;
                if cdc {assert_eq!(ty,if dci==7 {7} else {6},"CDC status interrupt IN or data bulk IN");} else {
                    #[cfg(feature="usb-audio")]
                    if st.audio.is_some() {
                    st.audio.as_mut().unwrap().order.push("configure");
                        assert!(ty==1||ty==5,"audio uses Isoch OUT or clock feedback IN");
                        assert_eq!(dw1&(3<<1),0,"isochronous endpoints have no retries");
                        assert_eq!((dw1>>8)&255,0);
                        assert_eq!(rd32(e+16)>>16,dw1>>16,"Max ESIT Payload");
                        assert!((3..=6).contains(&((dw0>>16)&255)));
                        assert!(dci==2||(dci==5&&st.audio.as_ref().unwrap().feedback),"no capture context");
                    } else {assert!(ty==7||ty==3,"interrupt IN or OUT");}
                    #[cfg(not(feature="usb-audio"))] assert!(ty==7||ty==3,"interrupt IN or OUT");
                }
            }
            if st.slots[slot].eps[dci].dequeue != 0 && rd32(input) & (1 << dci) == 0 {
                // 6.2.5.1: adding an endpoint that is already there
                // without dropping it first.
                return code::PARAMETER;
            }
            st.slots[slot].eps[dci] = Endpoint { dequeue: deq & !0xf, cycle: deq & 1 != 0, halted: false, mps: dw1 >> 16, interval: (dw0 >> 16) & 0xff };
            for k in 0..8 {
                wr32(output + (dci * CTX * 4) as u64 + k * 4, rd32(e + k * 4));
            }
            wr32(output + (dci * CTX * 4) as u64, (dw0 & !7) | 1); // Running, controller-owned

            wr32(output + (dci * CTX * 4) as u64, 1);
            configured.push(dci);
        }
        let (is_hub, ports, ttt) = (st.slots[slot].is_hub, st.slots[slot].hub_ports, st.slots[slot].hub_ttt);
        drop(st);
        self.log(format!("configure endpoint slot {slot} add {add:#x} eps {configured:?} hub {is_hub} ports {ports} ttt {ttt}"));
        code::SUCCESS
    }

    fn evaluate_context(&self, slot: usize, input: u64) -> u8 {
        let add = rd32(input + 4);
        if add & (1 << 1) == 0 {
            return code::PARAMETER;
        }
        let e = input + (2 * CTX * 4) as u64;
        let mps = rd32(e + 4) >> 16;
        let mut st = self.st.borrow_mut();
        let output = st.slots[slot].output;
        st.slots[slot].eps[1].mps = mps;
        let at = output + (CTX * 4) as u64 + 4;
        wr32(at, (rd32(at) & 0xffff) | mps << 16);
        drop(st);
        self.log(format!("evaluate context slot {slot} mps0 {mps}"));
        code::SUCCESS
    }

    /// The transfer ring of `slot`/`dci` rung: consume what is there.
    fn run_transfers(&self, slot: usize, dci: usize) {
        #[cfg(feature = "usb-audio")] if dci == 1 && self.st.borrow().hold_controls { return; }
        let dev = self.st.borrow().slots[slot].device;
        let Some(dev) = dev else { return };
        loop {
            let (at, cycle, halted) = {
                let st = self.st.borrow();
                let ep = &st.slots[slot].eps[dci];
                (ep.dequeue, ep.cycle, ep.halted)
            };
            if halted {
                return;
            }
            #[cfg(feature = "usb-audio")]
            let w = self.audio_read_trb(slot, dci, at);
            #[cfg(not(feature = "usb-audio"))]
            let w = read_trb(at);
            if (w[3] & 1 != 0) != cycle {
                return;
            }
            let ty = trb::ty(w[3]);
            if ty == trb::LINK {
                let mut st = self.st.borrow_mut();
                let ep = &mut st.slots[slot].eps[dci];
                ep.dequeue = w[0] as u64 | (w[1] as u64) << 32;
                if w[3] & trb::TOGGLE_CYCLE != 0 {
                    ep.cycle = !ep.cycle;
                }
                continue;
            }
            match ty {
                #[cfg(feature = "usb-audio")] trb::ISOCH => self.queue_audio(slot,dci,at,w),
                trb::SETUP => {
                    assert!(w[3] & trb::IMMEDIATE_DATA != 0, "setup stage carries its packet inline");
                    let sb = [w[0].to_le_bytes(), w[1].to_le_bytes()].concat();
                    let setup = Setup::new(sb[0], sb[1], u16::from_le_bytes([sb[2], sb[3]]), u16::from_le_bytes([sb[4], sb[5]]), u16::from_le_bytes([sb[6], sb[7]]));
                    // The stages are TDs of their own (4.11.2.2), so a
                    // link TRB may fall between them: follow it, and the
                    // cycle state with it.
                    let mut cycle_now = cycle;
                    let step = |a: u64, c: &mut bool| -> u64 {
                        let w = read_trb(a);
                        if trb::ty(w[3]) == trb::LINK {
                            if w[3] & trb::TOGGLE_CYCLE != 0 {
                                *c = !*c;
                            }
                            w[0] as u64 | (w[1] as u64) << 32
                        } else {
                            a
                        }
                    };
                    let mut next = step(at + 16, &mut cycle_now);
                    let mut data_trb = None;
                    let mut w2 = read_trb(next);
                    if trb::ty(w2[3]) == trb::DATA {
                        data_trb = Some((next, w2));
                        next = step(next + 16, &mut cycle_now);
                        w2 = read_trb(next);
                    }
                    assert_eq!(trb::ty(w2[3]), trb::STATUS, "a status stage follows");
                    assert_eq!(w2[3] & 1 != 0, cycle_now, "the status stage is the controller's to take");
                    let status_trb = next;
                    {
                        let mut st = self.st.borrow_mut();
                        let ep = &mut st.slots[slot].eps[dci];
                        ep.dequeue = next + 16;
                        ep.cycle = cycle_now;
                    }
                    // The device answers.
                    let mut out = Vec::new();
                    if let Some((_, d)) = data_trb
                        && w[3] & trb::TRT_IN != trb::TRT_IN {
                        let buf = d[0] as u64 | (d[1] as u64) << 32;
                        let len = d[2] & 0x1_ffff;
                        for k in 0..len as u64 {
                            out.push(unsafe { core::ptr::read_volatile((buf + k) as usize as *const u8) });
                        }
                    }
                    let answer = self.device_control(dev, slot, setup, &out);
                    match answer {
                        Err(()) => {
                            self.st.borrow_mut().slots[slot].eps[dci].halted = true;
                            let target = data_trb.map_or(status_trb, |(a, _)| a);
                            self.post_transfer_event(slot, dci, target, 0, code::STALL);
                            return;
                        }
                        Ok(bytes) => {
                            if let Some((dt, d)) = data_trb {
                                let buf = d[0] as u64 | (d[1] as u64) << 32;
                                let len = d[2] & 0x1_ffff;
                                let n = (bytes.len() as u32).min(len);
                                if d[3] & trb::DIR_IN != 0 {
                                    for k in 0..n as u64 {
                                        unsafe { core::ptr::write_volatile((buf + k) as usize as *mut u8, bytes[k as usize]) };
                                    }
                                }
                                let residual = len - n;
                                let c = if residual > 0 { code::SHORT_PACKET } else { code::SUCCESS };
                                assert!(d[3] & trb::INTERRUPT_ON_SHORT != 0 || residual == 0, "short data without ISP would give no event");
                                if d[3] & (trb::INTERRUPT_ON_COMPLETION | trb::INTERRUPT_ON_SHORT) != 0 {
                                    self.post_transfer_event(slot, dci, dt, residual, c);
                                }
                            }
                            assert!(w2[3] & trb::INTERRUPT_ON_COMPLETION != 0, "status stage must raise an event");
                            self.post_transfer_event(slot, dci, status_trb, 0, code::SUCCESS);
                        }
                    }
                }
                trb::NORMAL => {
                    let mut st0 = self.st.borrow_mut();
                    if st0.slots[slot].eps[dci].dequeue == 0 {
                        drop(st0);
                        panic!("a transfer on slot {slot} dci {dci}, never configured");
                    }
                    if st0.pending_in.iter().any(|p| p.0 == slot && p.1 == dci) {
                        drop(st0);
                        panic!("two INs queued at once on slot {slot} dci {dci}");
                    }
                    // Only the keyboard's endpoint 1 ever has anything to
                    // say; the hub's status endpoint and the media keys'
                    // stay pending.
                    st0.slots[slot].eps[dci].dequeue = at + 16;
                    let buf = w[0] as u64 | (w[1] as u64) << 32;
                    let len = w[2] & 0x1_ffff;
                    if dev == DeviceId::Stick {
                        assert!(len <= 65536, "one TRB moves at most 64 KB");
                        assert_eq!(buf >> 16, (buf + len.max(1) as u64 - 1) >> 16, "a TRB's buffer crosses a 64 KB boundary");
                        if dci.is_multiple_of(2) {
                            let data: Vec<u8> = (0..len as u64).map(|k| unsafe { core::ptr::read_volatile((buf + k) as usize as *const u8) }).collect();
                            st0.stick_out.push(data);
                            drop(st0);
                            self.post_transfer_event(slot, dci, at, 0, code::SUCCESS);
                        } else if let Some(d) = st0.stick_in.pop_front() {
                            drop(st0);
                            let n = d.len().min(len as usize);
                            for k in 0..n {
                                unsafe { core::ptr::write_volatile((buf + k as u64) as usize as *mut u8, d[k]) };
                            }
                            let residual = len - n as u32;
                            assert!(residual == 0 || w[3] & trb::INTERRUPT_ON_SHORT != 0, "a short IN needs ISP");
                            self.post_transfer_event(slot, dci, at, residual, if residual > 0 { code::SHORT_PACKET } else { code::SUCCESS });
                        } else if st0.stick_stall_in {
                            st0.stick_stall_in = false;
                            st0.slots[slot].eps[dci].halted = true;
                            drop(st0);
                            self.post_transfer_event(slot, dci, at, len, code::STALL);
                            return;
                        } else {
                            st0.pending_in.push((slot, dci, at, buf, len));
                        }
                        continue;
                    }
                    if dci.is_multiple_of(2) {
                        // An OUT: the device takes it at once.
                        let data: Vec<u8> = (0..len as u64).map(|k| unsafe { core::ptr::read_volatile((buf + k) as usize as *const u8) }).collect();
                        st0.out_reports.push(data);
                        drop(st0);
                        assert!(w[3] & trb::INTERRUPT_ON_COMPLETION != 0);
                        self.post_transfer_event(slot, dci, at, 0, code::SUCCESS);
                        continue;
                    }
                    if !(dev == DeviceId::Keyboard && dci == 3) {
                        st0.pending_in.push((slot, dci, at, buf, len));
                        continue;
                    }
                    drop(st0);
                    let buf = w[0] as u64 | (w[1] as u64) << 32;
                    let len = w[2] & 0x1_ffff;
                    self.st.borrow_mut().slots[slot].eps[dci].dequeue = at + 16;
                    let has_report = !self.st.borrow().reports.is_empty();
                    if has_report {
                        self.complete_in(slot, dci, at, buf, len);
                    } else {
                        let mut st = self.st.borrow_mut();
                        st.pending_in.push((slot, dci, at, buf, len));
                    }
                }
                other => panic!("unexpected transfer TRB type {other} on slot {slot} dci {dci}"),
            }
        }
    }

    fn device_control(&self, dev: DeviceId, slot: usize, s: Setup, out: &[u8]) -> Result<Vec<u8>, ()> {
        let axge = self.st.borrow().axge;
        let rtl8152 = self.st.borrow().rtl8152.is_some();
        self.log(format!("slot {slot} {dev:?}: {:02x} {:02x} value {:#06x} index {} len {}", s.request_type, s.request, s.value, s.index, s.length));
        match dev {
            DeviceId::Hub => self.hub_control(s),
            DeviceId::Keyboard => {
                #[cfg(feature="usb-gps")] if self.st.borrow().cdc.is_some() {return self.cdc_control(s,out);}
                #[cfg(feature = "usb-audio")] if self.st.borrow().audio.is_some() { return self.audio_control(s,out); }
                self.keyboard_control(s)
            },
            DeviceId::Stick => if rtl8152 && s.request_type & 0x40 != 0 { self.st.borrow_mut().rtl8152.as_mut().unwrap().control(s, out) } else if axge && s.request_type & 0x40 != 0 { self.axge_control(s, out) } else { self.stick_control(s) },
        }
    }

    fn stick_control(&self, s: Setup) -> Result<Vec<u8>, ()> {
        let mut st = self.st.borrow_mut();
        match (s.request_type, s.request) {
            (0x80, usb::req::GET_DESCRIPTOR) => match (s.value >> 8) as u8 {
                usb::req::DEVICE => {
                    let mut d = stick_device_descriptor();
                    if st.axge { if !st.stick { d[7] = 64; d[2..4].copy_from_slice(&[0,2]); } d[4] = 0xff; d[8..14].copy_from_slice(&[0x95,0x0b,0x90,0x17,0,2]); }
                    if st.rtl8152.is_some() {
                        d[2..4].copy_from_slice(&[0, 2]);
                        d[4] = 0xff;
                        d[7] = 64;
                        d[8..12].copy_from_slice(&[0xda, 0x0b, 0x52, 0x81]);
                    }
                    Ok(d[..(s.length as usize).min(18)].to_vec())
                },
                usb::req::CONFIGURATION => {
                    let mut c = stick_configuration();
                    if st.axge { c[14..17].copy_from_slice(&[0xff,0xff,0]); }
                    if st.rtl8152.is_some() {
                        let mps: u16 = if st.keyboard_speed == Speed::Full { 64 } else { 512 };
                        c = vec![9, 2, 32, 0, 1, 1, 0, 0x80, 50, 9, 4, 0, 0, 2, 0xff, 0xff, 0, 0,
                            7, 5, 0x81, 2, mps as u8, (mps >> 8) as u8, 0,
                            7, 5, 0x02, 2, mps as u8, (mps >> 8) as u8, 0];
                    }
                    Ok(c[..(s.length as usize).min(c.len())].to_vec())
                }
                _ => Err(()),
            },
            (0x00, usb::req::SET_CONFIGURATION) => Ok(Vec::new()),
            // CLEAR_FEATURE(ENDPOINT_HALT) to an endpoint.
            (0x02, usb::req::CLEAR_FEATURE) if s.value == 0 => {
                st.stick_halts_cleared.push(s.index);
                Ok(Vec::new())
            }
            // Bulk-Only Mass Storage Reset, Get Max LUN.
            (0x21, 0xFF) => Ok(Vec::new()),
            (0xA1, 0xFE) => Ok(vec![0]),
            _ => Err(()),
        }
    }

    fn hub_control(&self, s: Setup) -> Result<Vec<u8>, ()> {
        let mut st = self.st.borrow_mut();
        match (s.request_type, s.request) {
            (0x80, usb::req::GET_DESCRIPTOR) => match (s.value >> 8) as u8 {
                usb::req::DEVICE => Ok(hub_device_descriptor()[..(s.length as usize).min(18)].to_vec()),
                usb::req::CONFIGURATION => Ok(hub_configuration()[..(s.length as usize).min(hub_configuration().len())].to_vec()),
                _ => Err(()),
            },
            (0x00, usb::req::SET_CONFIGURATION) => {
                st.hub.configured = s.value == 1;
                Ok(vec![])
            }
            (0xA0, usb::req::GET_DESCRIPTOR) if st.hub.configured => {
                let d = [9u8, 0x29, HUB_PORTS, HUB_CHARACTERISTICS as u8, (HUB_CHARACTERISTICS >> 8) as u8, 50, 100, 0x00, 0xff];
                Ok(d[..(s.length as usize).min(9)].to_vec())
            }
            (0x23, usb::req::SET_FEATURE) if st.hub.configured => {
                let port = s.index as usize;
                if port == 0 || port > HUB_PORTS as usize {
                    return Err(());
                }
                match s.value {
                    usb::hub::PORT_POWER => st.hub.powered[port] = true,
                    usb::hub::PORT_RESET => {
                        if !st.hub.powered[port] || !(port == st.keyboard_port as usize && st.keyboard_present) {
                            return Err(());
                        }
                        st.hub.reset_done[port] = true;
                        st.hub.enabled[port] = true;
                        st.hub.change[port] |= usb::hub::CHANGE_RESET;
                    }
                    _ => return Err(()),
                }
                Ok(vec![])
            }
            (0x23, usb::req::CLEAR_FEATURE) if st.hub.configured => {
                let port = s.index as usize;
                match s.value {
                    usb::hub::C_PORT_CONNECTION => st.hub.change[port] &= !usb::hub::CHANGE_CONNECTION,
                    usb::hub::C_PORT_RESET => st.hub.change[port] &= !usb::hub::CHANGE_RESET,
                    17..=19 => st.hub.change[port] &= !(1 << (s.value - 16)),
                    2 => { st.hub.status_extra[port] &= !4; st.hub.change[port] |= 4; }
                    _ => return Err(()),
                }
                Ok(vec![])
            }
            (0xA3, usb::req::GET_STATUS) if st.hub.configured => {
                let port = s.index as usize;
                if port == 0 || port > HUB_PORTS as usize {
                    return Err(());
                }
                let mut status = st.hub.status_extra[port];
                if st.hub.powered[port] {
                    status |= usb::hub::STATUS_POWER;
                }
                let mut change = st.hub.change[port];
                if port == st.keyboard_port as usize && st.keyboard_present && st.hub.powered[port] {
                    status |= usb::hub::STATUS_CONNECTION;
                    change |= usb::hub::CHANGE_CONNECTION & !st.hub.change[port] & if st.hub.reset_done[port] { 0 } else { usb::hub::CHANGE_CONNECTION };
                    if st.hub.enabled[port] {
                        status |= usb::hub::STATUS_ENABLE;
                    }
                    if st.keyboard_speed == Speed::High { status |= usb::hub::STATUS_HIGH_SPEED; }
                    if st.keyboard_speed == Speed::Low {
                        status |= usb::hub::STATUS_LOW_SPEED;
                    }
                }
                Ok(vec![status as u8, (status >> 8) as u8, change as u8, (change >> 8) as u8])
            }
            _ => Err(()),
        }
    }

    fn keyboard_control(&self, s: Setup) -> Result<Vec<u8>, ()> {
        let mut st = self.st.borrow_mut();
        st.keyboard.requests.push(s);
        let mps0 = if st.keyboard_speed == Speed::Full { 64 } else { 8 };
        match (s.request_type, s.request) {
            (0x80, usb::req::GET_DESCRIPTOR) => match (s.value >> 8) as u8 {
                usb::req::DEVICE if st.stream => Ok(stream_device_descriptor(mps0)[..(s.length as usize).min(18)].to_vec()),
                usb::req::DEVICE => Ok(keyboard_device_descriptor(mps0)[..(s.length as usize).min(18)].to_vec()),
                usb::req::CONFIGURATION => {
                    let c = if st.stream { stream_configuration() } else { keyboard_configuration(st.keyboard_media) };
                    Ok(c[..(s.length as usize).min(c.len())].to_vec())
                }
                _ => Err(()),
            },
            (0x00, usb::req::SET_CONFIGURATION) => {
                st.keyboard.configured = s.value == 1;
                Ok(vec![])
            }
            (0x21, usb::req::HID_SET_PROTOCOL) if st.keyboard.configured && s.index == 0 => {
                st.keyboard.protocol = s.value;
                Ok(vec![])
            }
            (0x81, usb::req::GET_DESCRIPTOR) if st.stream && s.value == 0x2200 && s.index == 0 => {
                let d = stream_report_descriptor();
                Ok(d[..(s.length as usize).min(d.len())].to_vec())
            }
            // This keyboard does not do Set_Idle: a STALL, to exercise the
            // endpoint's recovery.
            (0x21, usb::req::HID_SET_IDLE) => Err(()),
            _ => Err(()),
        }
    }
}

/// A USB 3.0 stick: bMaxPacketSize0 9 (2^9 = 512 at SuperSpeed).
fn stick_device_descriptor() -> [u8; 18] {
    [18, 1, 0x00, 0x03, 0, 0, 0, 9, 0x81, 0x07, 0x81, 0x55, 0x00, 0x01, 1, 2, 3, 1]
}

fn stick_configuration() -> Vec<u8> {
    let mut v = vec![9, 2, 0, 0, 1, 1, 0, 0x80, 50];
    v.extend_from_slice(&[9, 4, 0, 0, 2, 8, 6, 0x50, 0]);
    v.extend_from_slice(&[7, 5, 0x81, 2, 0x00, 0x04, 0]);
    v.extend_from_slice(&[6, 0x30, 15, 0, 0, 0]);
    v.extend_from_slice(&[7, 5, 0x02, 2, 0x00, 0x04, 0]);
    v.extend_from_slice(&[6, 0x30, 15, 0, 0, 0]);
    let total = v.len() as u16;
    v[2..4].copy_from_slice(&total.to_le_bytes());
    v
}

fn hub_device_descriptor() -> [u8; 18] {
    [18, 1, 0x00, 0x02, 9, 0, 1, 64, 0x09, 0x21, 0x31, 0x34, 0x23, 0x04, 0, 0, 0, 1]
}

fn hub_configuration() -> Vec<u8> {
    let mut v = vec![9, 2, 25, 0, 1, 1, 0, 0xE0, 0];
    v.extend_from_slice(&[9, 4, 0, 0, 1, 9, 0, 0, 0]);
    v.extend_from_slice(&[7, 5, 0x81, 3, 1, 0, 12]);
    v
}

fn stream_device_descriptor(mps0: u8) -> [u8; 18] {
    [18, 1, 0x00, 0x02, 0, 0, 0, mps0, 0x00, 0x03, 0x02, 0x30, 0x01, 0x01, 1, 2, 3, 1]
}

/// The stream controller: one vendor HID interface, interrupt IN 1 and
/// interrupt OUT 2, its HID descriptor naming a 34-byte report descriptor.
fn stream_configuration() -> Vec<u8> {
    let mut v = vec![9, 2, 0, 0, 1, 1, 0, 0x80, 250];
    v.extend_from_slice(&[9, 4, 0, 0, 2, 3, 0, 0, 0]);
    v.extend_from_slice(&[9, 0x21, 0x11, 0x01, 0, 1, 0x22, stream_report_descriptor().len() as u8, 0]);
    v.extend_from_slice(&[7, 5, 0x81, 3, 64, 0, 1]);
    v.extend_from_slice(&[7, 5, 0x02, 3, 64, 0, 1]);
    let total = v.len() as u16;
    v[2..4].copy_from_slice(&total.to_le_bytes());
    v
}

/// 512-byte input, 1024-byte output, 8-bit fields.
fn stream_report_descriptor() -> Vec<u8> {
    vec![0x06, 0x00, 0xff, 0x09, 0x01, 0xa1, 0x01, 0x09, 0x02, 0x15, 0x00, 0x26, 0xff, 0x00, 0x75, 0x08, 0x96, 0x00, 0x02, 0x81, 0x02, 0x09, 0x03, 0x15, 0x00, 0x26, 0xff, 0x00, 0x96, 0x00, 0x04, 0x91, 0x02, 0xc0]
}

fn keyboard_device_descriptor(mps0: u8) -> [u8; 18] {
    [18, 1, 0x10, 0x01, 0, 0, 0, mps0, 0xd9, 0x04, 0x07, 0x00, 0x01, 0x01, 1, 2, 0, 1]
}

/// Interface 0: HID boot keyboard, with the HID descriptor between the
/// interface and its endpoint, as real keyboards have it.
/// With `media`, interface 1 too: a HID interface that is not a boot
/// device, with its own interrupt IN endpoint 2, as the Pi 400's
/// keyboard has for its media keys.
fn keyboard_configuration(media: bool) -> Vec<u8> {
    let mut v = vec![9, 2, 34, 0, if media { 2 } else { 1 }, 1, 0, 0xA0, 50];
    v.extend_from_slice(&[9, 4, 0, 0, 1, 3, 1, 1, 0]);
    v.extend_from_slice(&[9, 0x21, 0x11, 0x01, 0, 1, 0x22, 65, 0]);
    v.extend_from_slice(&[7, 5, 0x81, 3, 8, 0, 10]);
    if media {
        v.extend_from_slice(&[9, 4, 1, 0, 1, 3, 0, 0, 0]);
        v.extend_from_slice(&[9, 0x21, 0x11, 0x01, 0, 1, 0x22, 50, 0]);
        v.extend_from_slice(&[7, 5, 0x82, 3, 8, 0, 10]);
    }
    let total = v.len() as u16;
    v[2..4].copy_from_slice(&total.to_le_bytes());
    v
}

impl Bus for Fake {
    fn read(&self, addr: usize) -> u32 {
        let mut st = self.st.borrow_mut();
        let off = addr - BASE;
        match off {
            0x00 => CAPLENGTH as u32 | 0x0100 << 16,
            0x04 => MAX_SLOTS as u32 | 1 << 8 | (PORTS as u32) << 24,
            0x08 => (st.scratchpads & 0x1f) << 27 | ((st.scratchpads >> 5) & 0x1f) << 21,
            0x0C => 0,
            0x10 => 1 << 2 | ((EXT_CAPS as u32) >> 2) << 16,
            0x14 => DBOFF as u32,
            0x18 => RTSOFF as u32,
            // Supported protocols: USB 2 port 1; USB 3 ports 2-5.
            0x400 => 2 | 0x04 << 8 | 0x02 << 24,
            0x404 => u32::from_le_bytes(*b"USB "),
            0x408 => 1 | 1 << 8,
            0x40C => 0,
            0x410 => 2 | 0x03 << 24,
            0x414 => u32::from_le_bytes(*b"USB "),
            0x418 => 2 | 4 << 8,
            0x41C => 0,
            o if (CAPLENGTH..RTSOFF).contains(&o) => match o - CAPLENGTH {
                reg::USBCMD => st.usbcmd,
                reg::USBSTS => {
                    if st.cnr_reads > 0 {
                        st.cnr_reads -= 1;
                        st.usbsts | reg::STS_NOT_READY
                    } else {
                        st.usbsts
                    }
                }
                reg::PAGESIZE => 1,
                0x18 => st.crcr as u32 & 0x8,
                0x1C => 0,
                0x30 => st.dcbaap as u32,
                0x34 => (st.dcbaap >> 32) as u32,
                reg::CONFIG => st.config,
                p if p >= reg::PORTSC => {
                    let port = (p - reg::PORTSC) / reg::PORT_STRIDE + 1;
                    assert!((1..=PORTS).contains(&port), "port {port}");
                    assert_eq!((p - reg::PORTSC) % reg::PORT_STRIDE, 0);
                    st.portsc[port]
                }
                other => panic!("read of unknown operational register {other:#x}"),
            },
            o if (RTSOFF..DBOFF).contains(&o) => match o - RTSOFF {
                // Microframes, 14 bits (5.5.1), from the model's clock.
                reg::MFINDEX => ((self.now.get() / 125) & 0x3fff) as u32,
                reg::IMAN => 0,
                reg::IMOD => 0,
                reg::ERSTSZ => st.erstsz,
                0x30 => st.erstba as u32,
                0x34 => (st.erstba >> 32) as u32,
                0x38 => st.erdp as u32,
                0x3C => (st.erdp >> 32) as u32,
                other => panic!("read of unknown runtime register {other:#x}"),
            },
            other => panic!("read of unknown register {other:#x}"),
        }
    }

    fn write(&self, addr: usize, v: u32) {
        let off = addr - BASE;
        if (CAPLENGTH..RTSOFF).contains(&off) {
            let mut st = self.st.borrow_mut();
            match off - CAPLENGTH {
                reg::USBCMD => {
                    if v & reg::CMD_RESET != 0 {
                        // 4.2: reset clears the operational registers and
                        // the controller takes a while to be ready.
                        let scratch = st.scratchpads;
                        let keep_portsc = st.portsc;
                        let log = std::mem::take(&mut st.log);
                        let (kp, ks, kon, kr, km) = (st.keyboard_present, st.keyboard_speed, st.keyboard_on_root, st.reports.clone(), st.keyboard_media);
                        let stream = st.stream;
                        #[cfg(feature = "usb-audio")] let audio = st.audio.take();
                        #[cfg(feature="usb-gps")] let cdc=st.cdc.take();
                        let rtl8152 = st.rtl8152.take();
                        let stick = st.stick; let axge = st.axge; let keyboard_port = st.keyboard_port;
                        *st = Fake::new().st.into_inner();
                        st.rtl8152 = rtl8152;
                        st.stick = stick; st.axge = axge; st.keyboard_port = keyboard_port;
                        st.scratchpads = scratch;
                        st.portsc = keep_portsc;
                        st.log = log;
                        st.keyboard_present = kp;
                        st.keyboard_speed = ks;
                        st.keyboard_on_root = kon;
                        st.reports = kr;
                        st.keyboard_media = km;
                        st.stream = stream;
                        #[cfg(feature = "usb-audio")] { st.audio = audio; }
                        #[cfg(feature="usb-gps")] {st.cdc=cdc;}
                        st.cnr_reads = 3;
                        st.log.push("reset".into());
                        return;
                    }
                    assert!(st.usbcmd & reg::CMD_RUN != 0 || v & reg::CMD_RUN == 0 || (st.dcbaap != 0 && st.crcr != 0 && st.erstba != 0),
                        "run before the rings were set up");
                    if v & reg::CMD_RUN != 0 && st.usbcmd & reg::CMD_RUN == 0 {
                        st.cmd_dequeue = st.crcr & !0x3f;
                        st.cmd_cycle = st.crcr & 1 != 0;
                        st.usbsts &= !reg::STS_HALTED;
                        st.log.push("run".into());
                    }
                    if v & reg::CMD_RUN == 0 {
                        st.usbsts |= reg::STS_HALTED;
                    }
                    st.usbcmd = v;
                }
                reg::USBSTS => st.usbsts &= !(v & 0x41c),
                reg::CONFIG => st.config = v,
                0x18 => st.crcr = (st.crcr & !0xffff_ffff) | v as u64,
                0x1C => st.crcr = (st.crcr & 0xffff_ffff) | (v as u64) << 32,
                0x30 => st.dcbaap = (st.dcbaap & !0xffff_ffff) | v as u64,
                0x34 => st.dcbaap = (st.dcbaap & 0xffff_ffff) | (v as u64) << 32,
                p if p >= reg::PORTSC => {
                    let port = (p - reg::PORTSC) / reg::PORT_STRIDE + 1;
                    let old = st.portsc[port];
                    assert_eq!(v & reg::PORT_ENABLED, 0, "writing PED would disable the port");
                    let mut new = (old & !reg::PORT_KEEP) | (v & reg::PORT_KEEP);
                    new &= !(v & reg::PORT_CHANGES);
                    if v & reg::PORT_RESET != 0 {
                        assert!(old & reg::PORT_POWER != 0, "reset of an unpowered port");
                        if old & reg::PORT_CONNECTED != 0 {
                            let speed = if port >= 2 {
                                Speed::Super as u32
                            } else if st.keyboard_on_root {
                                st.keyboard_speed as u32
                            } else {
                                Speed::High as u32
                            };
                            new |= reg::PORT_ENABLED | reg::PORT_RESET_CHANGE | speed << reg::PORT_SPEED_SHIFT;
                            st.log.push(format!("port {port} reset"));
                        }
                    }
                    st.portsc[port] = new;
                }
                other => panic!("write of unknown operational register {other:#x} = {v:#x}"),
            }
            return;
        }
        if (RTSOFF..DBOFF).contains(&off) {
            let mut st = self.st.borrow_mut();
            match off - RTSOFF {
                reg::IMAN | reg::IMOD => {}
                reg::ERSTSZ => st.erstsz = v,
                0x30 => st.erstba = (st.erstba & !0xffff_ffff) | v as u64,
                0x34 => {
                    st.erstba = (st.erstba & 0xffff_ffff) | (v as u64) << 32;
                    assert_eq!(st.erstsz, 1, "ERSTSZ before ERSTBA");
                    assert_ne!(st.erdp, 0, "ERDP before ERSTBA");
                    let base = rd64(st.erstba);
                    let size = rd32(st.erstba + 8) as u64;
                    assert_eq!(base & 0x3f, 0, "event ring 64-byte aligned");
                    assert!(size >= 16);
                    st.event_base = base;
                    st.event_size = size;
                    st.event_enqueue = 0;
                    st.event_cycle = true;
                }
                0x38 => {
                    st.erdp = (st.erdp & !0xffff_ffff) | (v & !0xf) as u64;
                    st.erdp_writes += 1;
                }
                0x3C => st.erdp = (st.erdp & 0xffff_ffff) | (v as u64) << 32,
                other => panic!("write of unknown runtime register {other:#x}"),
            }
            return;
        }
        if (DBOFF..DBOFF + 0x400).contains(&off) {
            let slot = (off - DBOFF) / 4;
            {
                let st = self.st.borrow();
                assert!(st.usbcmd & reg::CMD_RUN != 0, "doorbell while halted");
            }
            if slot == 0 {
                assert_eq!(v, 0);
                // Events the test injected land before the command's.
                loop {
                    let e = self.st.borrow_mut().injected.pop_front();
                    match e {
                        Some(e) => self.post_event(e),
                        None => break,
                    }
                }
                self.run_commands();
            } else {
                let dci = v as usize;
                assert!((1..32).contains(&dci));
                self.run_transfers(slot, dci);
            }
            return;
        }
        panic!("write of unknown register {off:#x} = {v:#x}");
    }
}

fn memory() -> Box<Memory> {
    Box::new(Memory::new())
}

impl Fake {
    fn with_axge() -> Self {
        let f = Self::with_stick(); f.st.borrow_mut().axge = true; f
    }
    fn axge_control(&self, s: Setup, out: &[u8]) -> Result<Vec<u8>, ()> {
        let mut st = self.st.borrow_mut(); st.axge_requests.push((s, out.to_vec()));
        let key = (s.request,s.value,s.index);
        if s.request_type == 0x40 {
            let mut value = out.to_vec();
            if s.request == 2 && s.index == 0 && value.len() == 2 { value[1] &= 0x7f; }
            st.axge_registers.insert(key, value); return Ok(out.to_vec());
        }
        if let Some(v) = st.axge_registers.get(&key) { return Ok(v.clone()); }
        Ok(match key {
            (1,0x10,6) => vec![2,0x95,0x17,0x90,0,1],
            (1,2,1) => vec![if st.stick {4} else {2}],
            (2,3,1) => 0x24u16.to_le_bytes().to_vec(),
            (2,3,5) => 0x05e1u16.to_le_bytes().to_vec(),
            (2,3,10) => 0x0800u16.to_le_bytes().to_vec(),
            _ => vec![0; s.length as usize],
        })
    }
}

impl Fake {
    fn axge_on_hub(port: u8) -> Self {
        let f = Self::new(); { let mut st=f.st.borrow_mut(); st.axge=true;st.keyboard_speed=Speed::High;st.keyboard_port=port; } f
    }
}

impl Fake {
    fn rtl8152_on_hub(port: u8, version: u16, speed: Speed) -> Self {
        let f = Self::new();
        { let mut st = f.st.borrow_mut();
          st.rtl8152 = Some(RtlModel::new(version));
          st.keyboard_speed = speed;
          st.keyboard_port = port;
        }
        f
    }
    fn with_rtl8152(version: u16) -> Self {
        let f = Self::rtl8152_on_hub(1, version, Speed::High);
        f.st.borrow_mut().keyboard_on_root = true;
        f
    }
}

#[cfg(feature = "usb-audio")]
include!("audio_model.rs");
