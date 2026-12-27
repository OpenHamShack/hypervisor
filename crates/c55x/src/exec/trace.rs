/// Events intentionally contain no operand, RAM or I/O values. Instruction
/// names are public manual form identifiers. No events are emitted for opaque
/// packets, including packets whose lookahead or companion crosses a boundary.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    Instruction {
        pc: u32,
        syntax: &'static str,
    },
    Io {
        pc: u32,
        port: u16,
        write: bool,
        failed: bool,
    },
    Interrupt {
        pc: u32,
        vector: u8,
    },
}
/// Keeps the first N events by default, or the last N with `Trace::tail`.
/// Counts omitted events in either mode; N=0 disables storage.
pub struct Trace<const N: usize> {
    events: [Option<Event>; N],
    start: usize,
    len: usize,
    dropped: u64,
    tail: bool,
}
impl<const N: usize> Default for Trace<N> {
    fn default() -> Self {
        Self {
            events: [None; N],
            start: 0,
            len: 0,
            dropped: 0,
            tail: false,
        }
    }
}
impl<const N: usize> Trace<N> {
    /// Retain the events immediately preceding a fault, in execution order.
    pub fn tail() -> Self {
        Self {
            tail: true,
            ..Self::default()
        }
    }
    pub fn events(&self) -> impl Iterator<Item = &Event> {
        self.events[self.start..]
            .iter()
            .chain(self.events[..self.start].iter())
            .take(self.len)
            .flatten()
    }
    pub fn dropped(&self) -> u64 {
        self.dropped
    }
    pub fn clear(&mut self) {
        self.events.fill(None);
        self.start = 0;
        self.len = 0;
        self.dropped = 0;
    }
    pub(crate) fn push(&mut self, e: Event) {
        if self.len < N {
            self.events[self.len] = Some(e);
            self.len += 1;
        } else {
            self.dropped = self.dropped.saturating_add(1);
            if self.tail && N != 0 {
                self.events[self.start] = Some(e);
                self.start = (self.start + 1) % N;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn event(pc: u32) -> Event {
        Event::Instruction { pc, syntax: "NOP" }
    }

    #[test]
    fn tail_retains_fault_predecessors_in_execution_order() {
        let mut trace = Trace::<3>::tail();
        // Several wraps, including a backwards transfer. Order is temporal.
        for pc in [0x200, 0x201, 0x202, 0x100, 0x101, 0x200, 0x201, 0x202] {
            trace.push(event(pc));
        }
        assert!(
            trace
                .events()
                .copied()
                .eq([event(0x200), event(0x201), event(0x202)])
        );
        assert_eq!(trace.dropped(), 5);
        trace.clear();
        trace.push(event(0x300));
        assert_eq!(trace.events().copied().next(), Some(event(0x300)));
        assert_eq!(trace.events().count(), 1);
        assert_eq!(trace.dropped(), 0);
        for pc in 0x301..0x305 {
            trace.push(event(pc));
        }
        assert!(
            trace
                .events()
                .copied()
                .eq([event(0x302), event(0x303), event(0x304)])
        );
    }

    #[test]
    fn default_still_retains_the_start_and_zero_capacity_counts_omissions() {
        let mut first = Trace::<1>::default();
        let mut off = Trace::<0>::tail();
        for pc in 0x200..0x205 {
            first.push(event(pc));
            off.push(event(pc));
        }
        assert_eq!(first.events().copied().next(), Some(event(0x200)));
        assert_eq!(first.dropped(), 4);
        assert_eq!(off.events().count(), 0);
        assert_eq!(off.dropped(), 5);
        off.clear();
        assert_eq!(off.dropped(), 0);
    }
}
