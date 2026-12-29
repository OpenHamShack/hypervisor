//! Device-independent emulator session, policy and persisted preferences.
//! The binary supplies the window and CPAL output constructor. Keeping that
//! boundary explicit lets tests run real sessions without opening a device.
pub mod audio_buffer;
pub mod cli;
pub mod ic7610;
pub mod keyboard;
pub mod lcd;
pub mod pace;
pub mod radio;
pub mod settings;
pub mod touch;
pub mod worker;
