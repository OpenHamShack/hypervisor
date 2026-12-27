#[allow(dead_code, unexpected_cfgs)] // hv's module, built here without hv's features
#[path = "../../../hv/src/qemu_ohs.rs"]
mod bridge;
use bcm2710_net::links::Link;
use bridge::{Pump, Serial};
use std::collections::VecDeque;
struct Uart {
    input: VecDeque<u8>,
    output: Vec<u8>,
    room: usize,
}
impl Serial for Uart {
    fn receive(&mut self) -> Option<u8> {
        self.input.pop_front()
    }
    fn send(&mut self, b: u8) -> bool {
        if self.room == 0 {
            return false;
        }
        self.room -= 1;
        self.output.push(b);
        true
    }
}
#[test]
fn serial_backpressure_preserves_every_byte_and_stream_isolation() {
    let mut uart = Uart {
        input: b"RF\0\xfftext".iter().copied().collect(),
        output: vec![],
        room: 0,
    };
    let link: Link<4, 16> = Link::new();
    let other: Link<4, 16> = Link::new();
    let mut pump = Pump::new();
    link.from_radio.push(b"tune\n\0\xff");
    let mut got = vec![];
    for _ in 0..10 {
        pump.poll(&mut uart, &link);
        uart.room = 1;
        let mut bytes = [0; 4];
        let n = link.to_radio.pop(&mut bytes);
        got.extend_from_slice(&bytes[..n]);
    }
    assert_eq!(got, b"RF\0\xfftext");
    assert_eq!(uart.output, b"tune\n\0\xff");
    assert_eq!(other.to_radio.len(), 0);
    assert_eq!(other.from_radio.len(), 0);
}

#[test]
fn drains_full_fifos_and_bounds_work_without_losing_backpressure() {
    let expected: Vec<_> = (0..10_000).map(|i| i as u8).collect();
    let mut uart = Uart { input: expected.iter().copied().collect(), output: vec![], room: 0 };
    let link: Link<8192, 16> = Link::new();
    let mut pump = Pump::new();
    pump.poll(&mut uart, &link);
    assert_eq!(link.to_radio.len(), 4096, "bounded IRQ work");
    pump.poll(&mut uart, &link);
    assert_eq!(link.to_radio.len(), 8192);
    pump.poll(&mut uart, &link);
    assert_eq!(uart.input.len(), 1808, "full ring leaves UART untouched");
    let mut got = vec![0; 8192];
    link.to_radio.pop(&mut got);
    pump.poll(&mut uart, &link);
    let mut tail = vec![0; 1808];
    link.to_radio.pop(&mut tail);
    got.extend(tail);
    assert_eq!(got, expected);
}

#[test]
fn one_fifo_snapshot_leaves_later_bytes_for_the_next_irq() {
    struct Fifo(Uart);
    impl Serial for Fifo {
        fn receive(&mut self) -> Option<u8> { self.0.receive() }
        fn send(&mut self, b: u8) -> bool { self.0.send(b) }
        fn receive_batch(&mut self, out: &mut [u8]) -> usize {
            let n = out.len().min(16).min(self.0.input.len());
            for byte in &mut out[..n] { *byte = self.0.receive().unwrap(); }
            n
        }
    }
    let mut uart = Fifo(Uart { input: (0..80).collect(), output: vec![], room: 0 });
    let link: Link<128, 16> = Link::new();
    let mut pump = Pump::new();
    pump.poll(&mut uart, &link);
    assert_eq!(link.to_radio.len(), 16);
    assert_eq!(uart.0.input.len(), 64);
    for _ in 0..4 { pump.poll(&mut uart, &link); }
    let mut got = [0; 80];
    assert_eq!(link.to_radio.pop(&mut got), 80);
    assert_eq!(got, core::array::from_fn(|i| i as u8));
    assert_eq!(pump.max_batch, 16);
}
