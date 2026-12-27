//! The speaker to HDMI audio: not on the Pi 400 yet.
//!
//! The Zero's player (bcm2710::hdmi_audio) drives the BCM2835-family HDMI
//! block's MAI from core 2; the BCM2711's HDMI is a different block, and
//! porting it is not part of the first Pi 400 milestones. hv shares one
//! speaker ring type between hosts, so it is defined here, and `start`
//! says plainly that there is no player.

pub const RATE: u32 = 48_000;
pub const RING: usize = 4096;
pub type SpeakerRing = hv_core::pcm::Ring<RING>;

#[derive(Debug)]
pub struct NotPorted;

pub fn start(_ring: &'static SpeakerRing) -> Result<(), NotPorted> {
    Err(NotPorted)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unsupported_player_reports_failure_without_consuming_receive_pcm() {
        let ring = Box::leak(Box::new(SpeakerRing::new()));
        let sink: &dyn hv_core::pcm::PcmSink = ring;
        assert_eq!(sink.push(&[100, -200, 300]), 3);
        assert!(matches!(start(ring), Err(NotPorted)));
        let mut out = [0; 3];
        assert_eq!(ring.pop(&mut out), 3);
        assert_eq!(out, [100, -200, 300]);
    }
}
