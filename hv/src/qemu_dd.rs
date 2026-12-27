//! QEMU pipe backend for the real Board RF/CI-V/Ethernet boundaries.
//! No guest RAM writes, packet decoder calls or interrupt injection.
use super::*;
#[path = "qemu_dd_protocol.rs"]
mod protocol;

#[cfg(any(feature = "net", feature = "rendering"))]
compile_error!("qemu-dd needs standalone QEMU without other link owners");

// Generated solely from the public fixture encoder by tools/dd/qemu.py.
static RECORDINGS: &[u8] = include_bytes!(env!("ICOM_DD_RX_FIXTURE"));
pub struct Console {
    bytes: [u8; 64], len: usize, overflow: bool,
    recording: Option<(usize, usize, u64)>,
}
impl Console {
    pub const fn new() -> Self { Self { bytes: [0; 64], len: 0, overflow: false, recording: None } }
}
pub fn byte(vm: &mut Vm, b: u8) {
    let c = &mut vm.dd_console;
    if b != b'\n' {
        if c.len < c.bytes.len() { c.bytes[c.len] = b; c.len += 1; }
        else { c.overflow = true; }
        if !c.overflow && c.len % 8 == 0 { println!("DD-RX {}", c.len); }
        return;
    }
    let bytes = c.bytes;
    let len = c.len;
    let overflow = c.overflow;
    c.len = 0; c.overflow = false;
    let cmd = core::str::from_utf8(&bytes[..len]).ok().filter(|_| !overflow).and_then(protocol::parse);
    let ctx = Ctx { now_ns: guest_ns(vm, now()) };
    match cmd {
        Some(protocol::Command::Read(op)) => civ(vm, &[op]),
        // Public CI-V receive tuning: 1260 MHz and DD. No PTT command.
        Some(protocol::Command::Frequency) => civ(vm, &[5, 0, 0, 0, 0x60, 0x12]),
        Some(protocol::Command::Mode) => civ(vm, &[6, 0x22]),
        Some(protocol::Command::Cable) => { vm.board.rf_connect(); vm.board.lan_partner(true); }
        Some(protocol::Command::Receive(index)) => {
            if vm.dd_console.recording.is_some() { println!("DD-ERR busy"); return; }
            let mut off = 0;
            for _ in 0..index {
                let len = u32::from_le_bytes(RECORDINGS[off..off+4].try_into().unwrap()) as usize;
                off += 4 + len;
            }
            let len = u32::from_le_bytes(RECORDINGS[off..off+4].try_into().unwrap()) as usize;
            vm.dd_console.recording = Some((off+4, off+4+len, ctx.now_ns));
        }
        Some(protocol::Command::Status) => {
            use hv_core::mmio::Device;
            let scr = vm.board.soc.dev.scif[6].read(&ctx, 8, 2);
            println!("DD-STATUS ns {} scr {:x} pending {} bytes {} gates {:x} dsp {} busy {} link {} mdio_r {} mdio_w {} eth {}",
                ctx.now_ns, scr, vm.board.soc.dev.scif[6].rx_backlog(),
                vm.board.parts.fpga.dd.bytes, vm.board.parts.fpga.audio_gate, vm.board.parts.dsp.frames_in, vm.dd_console.recording.is_some() as u8, vm.board.parts.phy.regs.link_up() as u8, vm.board.stats.mdio_frames.0, vm.board.stats.mdio_frames.1, vm.board.soc.dev.ether.tx_frames);
        }
        Some(protocol::Command::Lcd) => dump_lcd(vm, 0),
        None => { println!("DD-ERR command"); return; }
    }
    println!("DD-OK");
}
fn civ(vm: &mut Vm, payload: &[u8]) {
    let mut frame = [0xfe, 0xfe, 0xa2, 0xe0, 0, 0, 0, 0, 0, 0, 0];
    frame[4..4+payload.len()].copy_from_slice(payload);
    frame[4+payload.len()] = 0xfd;
    let frame = &frame[..5+payload.len()];
    if vm.board.civ_room() < frame.len() { println!("DD-ERR CI-V full"); }
    else { vm.board.civ_feed(frame); }
}
pub fn drain(vm: &mut Vm) {
    let mut line = parts::fpctl::Reply::new();
    for _ in 0..128 {
        let Some(b) = vm.board.civ_take() else { break };
        let _ = write!(line, "{b:02x}");
    }
    if line.as_str().len() > 2 { println!("DD-CIV {}", &line.as_str()[2..]); }
    let mut frame = [0; 1536];
    for _ in 0..4 {
        let n = vm.board.lan_take(&mut frame);
        if n == 0 { break; }
        let mut encoded = [0; 3090];
        let n = parts::rflink::ethernet_line(&frame[..n], &mut encoded).unwrap();
        println!("DD-LAN {}", core::str::from_utf8(&encoded[..n-1]).unwrap());
    }
}

/// Feed 64 complex samples each 125 us of radio time, without UART gaps.
/// The recording takes the same RF framing, FPGA slicer and paced SCIF as
/// USB/network playback. Scheduling never calls a firmware routine.
pub fn next_event_ns(vm: &Vm) -> Option<u64> {
    vm.dd_console.recording.map(|(_, _, ns)| ns)
}
pub fn service(vm: &mut Vm, ctx: &Ctx) {
    let Some((off, end, due)) = vm.dd_console.recording else { return; };
    if ctx.now_ns < due { return; }
    let count = (end - off).min(64 * 4);
    let mut wire = [0; 28 + 64 * 4];
    wire[..4].copy_from_slice(b"RFI\0");
    wire[4..8].copy_from_slice(&((20 + count) as u32).to_le_bytes());
    wire[8..12].copy_from_slice(&512_000u32.to_le_bytes());
    wire[12..20].copy_from_slice(&1_260_000_000i64.to_le_bytes());
    wire[20..28].copy_from_slice(&1_260_000_000i64.to_le_bytes());
    wire[28..28+count].copy_from_slice(&RECORDINGS[off..off+count]);
    vm.board.rf_feed(ctx, &wire[..28+count], &mut guest_ram());
    vm.dd_console.recording = if off + count == end { None }
        else { Some((off+count, end, due + (count/4) as u64 * 1_000_000_000 / 512_000)) };
}
