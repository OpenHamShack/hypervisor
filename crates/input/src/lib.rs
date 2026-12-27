//! Pointer input for the 3D radio, from a point on the HDMI output to an
//! fpctl command line on core 0.
//!
//! ```text
//! source (scripted demo, or USB HID on core 3, via share::POINTER)
//!    -> core 1, once a frame: pick::ray through the frame's camera,
//!       gesture::Gestures picks the control and turns the motion into
//!       fpctl lines, and keeps what the renderer shows (keys down,
//!       knob angles)
//!    -> QUEUE (single producer, single consumer, lock-free)
//!    -> core 0's housekeeping tick: Fpctl::input, as any fpctl client
//! ```
//!
//! Why the gestures run on core 1 rather than where the pointer comes
//! from: picking needs the camera the frame was drawn with, and the
//! renderer is the one that has it. Core 0 sees only text lines, the same
//! ones a network client sends, so the radio cannot tell a mouse from a
//! script from a socket, and core 0 does nothing per pointer event but
//! parse a line at its own tick.

#![cfg_attr(not(test), no_std)]

// The AKP03E stream controller's events and each radio's table for it.
pub mod deck;
// The stream controller's lit keys: their states read over CI-V on core 0.
pub mod civ;
pub mod flat;
pub mod fwpage;
pub mod gesture;
pub mod math;
pub mod pick;
pub mod pointer;
pub mod share;
pub mod spsc;
pub mod tiles;

/// The command lines from core 1's gestures to core 0's fpctl.
pub static QUEUE: spsc::Queue<64> = spsc::Queue::new();

/// The stream controller's fpctl lines, from its driver on core 3 to core
/// 0's housekeeping tick (deck.rs). A queue of its own because QUEUE has
/// exactly one producer, core 1.
pub static DECK: spsc::Queue<64> = spsc::Queue::new();

pub mod keyboard;
pub mod settings;
