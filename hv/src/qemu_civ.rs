//! Test transport only: the production Board and pointer Fpctl consume all
//! bytes. Firmware alone builds broadcasts, replies, and single-wire echo.
use super::*;
#[path = "qemu_civ_protocol.rs"]
mod protocol;

// No other producer of input::QUEUE or consumer of Board's CI-V stream.
#[cfg(any(feature = "net", feature = "rendering"))]
compile_error!("qemu-civ needs a standalone QEMU image without network/rendering");

pub struct Console { bytes: [u8; 96], len: usize, overflow: bool }
impl Console {
    pub const fn new() -> Self { Self { bytes: [0; 96], len: 0, overflow: false } }
}

pub fn byte(vm: &mut Vm, b: u8) {
    let c = &mut vm.civ_console;
    if b == b'\r' { return; }
    if b != b'\n' {
        if c.len < c.bytes.len() { c.bytes[c.len] = b; c.len += 1; }
        else { c.overflow = true; }
        return;
    }
    let bytes = c.bytes;
    let len = c.len;
    let overflow = c.overflow;
    c.len = 0; c.overflow = false;
    let command = core::str::from_utf8(&bytes[..len]).ok()
        .filter(|_| !overflow)
        .and_then(|s| protocol::parse(s, radio::LCD_WIDTH, radio::LCD_HEIGHT));
    match command {
        Some(protocol::Command::Ping) => println!("IHV-OK ping"),
        Some(protocol::Command::Input(line)) => {
            if !input::QUEUE.push(line.as_bytes()) { println!("IHV-ERR input queue full"); }
        }
        Some(protocol::Command::Read(cmd)) => {
            #[cfg(feature = "ic7300")] let civ = 0x94;
            #[cfg(feature = "ic9700")] let civ = 0xa2;
            #[cfg(feature = "ic705")] let civ = 0xa4;
            #[cfg(feature = "ic7610")] let civ = 0x98;
            let frame = [0xfe, 0xfe, civ, 0xe0, cmd, 0xfd];
            // Model identity has a fixed read-only subcommand, never supplied
            // by the caller. The console still cannot send arbitrary CI-V.
            let identity = [0xfe, 0xfe, civ, 0xe0, 0x19, 0x00, 0xfd];
            let frame: &[u8] = if cmd == 0x19 { &identity } else { &frame };
            // All or nothing; never leave half a command in the input FIFO.
            if vm.board.civ_room() < frame.len() { println!("IHV-ERR CI-V full"); }
            else { vm.board.civ_feed(frame); println!("IHV-OK read"); }
        }
        None => println!("IHV-ERR command"),
    }
}

pub fn drain(vm: &mut Vm) {
    let mut line = parts::fpctl::Reply::new();
    // Reply::new starts with "ok". The prefix lets the runner distinguish
    // these raw Board bytes from the ordinary diagnostic console output.
    let mut n = 0;
    while n < 128 {
        let Some(b) = vm.board.civ_take() else { break };
        #[cfg(feature = "ic7300-release-test")]
        {
            // Observe genuine firmware output only; no reply is synthesized.
            vm.release_civ = (vm.release_civ << 8) | u64::from(b);
            if vm.release_civ == u64::from_be_bytes([0xfe, 0xfe, 0xe0, 0x94, 0x19, 0x00, 0x94, 0xfd]) {
                vm.release_identified = true;
            }
        }
        let _ = write!(line, " {b:02x}");
        n += 1;
    }
    if n > 0 { println!("IHV-CIV {}", line.as_str()); }
}
