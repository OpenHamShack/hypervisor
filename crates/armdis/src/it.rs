// DDI 0406C.d A2.5.2 and A8.8.55: retain the architectural shift register,
// including AL blocks, whose active state cannot be inferred from cond alone.
#[derive(Clone, Copy)]
pub(crate) struct State(u8);

impl State {
    pub(crate) const fn new() -> Self {
        Self(0)
    }

    pub(crate) fn from_half(half: u16) -> Option<Self> {
        let cond = (half >> 4) & 15;
        let mask = half & 15;
        if half & 0xff00 != 0xbf00
            || mask == 0
            || cond == 15
            || (cond == 14 && mask.count_ones() != 1)
        {
            return None;
        }
        Some(Self(half as u8))
    }

    pub(crate) fn active(self) -> bool {
        self.0 & 15 != 0
    }

    pub(crate) fn last(self) -> bool {
        self.0 & 15 == 8
    }

    pub(crate) fn cond(self) -> u8 {
        if self.active() { self.0 >> 4 } else { 14 }
    }

    pub(crate) fn advance(&mut self) {
        self.0 = if self.0 & 7 == 0 {
            0
        } else {
            (self.0 & 0xe0) | ((self.0 << 1) & 0x1f)
        };
    }
}
