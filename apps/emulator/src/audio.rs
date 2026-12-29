//! CPAL 0.15.3, matching desktop/audio-output's CoreAudio backend. Opened
//! only by the worker when unmuted in Real-time; tests never open a device.
use crate::audio_buffer::Buffer;
use cpal::{
    FromSample, SampleFormat, SizedSample, Stream, StreamConfig,
    traits::{DeviceTrait, HostTrait, StreamTrait},
};
use std::sync::{Arc, Mutex};

type Shared = Arc<Mutex<Buffer>>;

pub struct Output {
    _stream: Stream,
}
impl Output {
    pub fn open(shared: Shared) -> Result<Self, String> {
        let device = cpal::default_host()
            .default_output_device()
            .ok_or("No default speaker device")?;
        let supported = device.default_output_config().map_err(|e| e.to_string())?;
        let config = supported.config();
        if config.channels == 0 || config.sample_rate.0 == 0 {
            return Err("Invalid speaker device configuration".into());
        }
        let stream = match supported.sample_format() {
            SampleFormat::F32 => stream::<f32>(&device, &config, shared),
            SampleFormat::F64 => stream::<f64>(&device, &config, shared),
            SampleFormat::I8 => stream::<i8>(&device, &config, shared),
            SampleFormat::I16 => stream::<i16>(&device, &config, shared),
            SampleFormat::I32 => stream::<i32>(&device, &config, shared),
            SampleFormat::I64 => stream::<i64>(&device, &config, shared),
            SampleFormat::U8 => stream::<u8>(&device, &config, shared),
            SampleFormat::U16 => stream::<u16>(&device, &config, shared),
            SampleFormat::U32 => stream::<u32>(&device, &config, shared),
            SampleFormat::U64 => stream::<u64>(&device, &config, shared),
            format => return Err(format!("Unsupported speaker sample format: {format:?}")),
        }?;
        stream.play().map_err(|e| e.to_string())?;
        Ok(Self { _stream: stream })
    }
}
fn stream<T: SizedSample + FromSample<f32>>(
    device: &cpal::Device,
    config: &StreamConfig,
    shared: Shared,
) -> Result<Stream, String> {
    let errors = shared.clone();
    let (channels, rate) = (config.channels as usize, config.sample_rate.0);
    device
        .build_output_stream(
            config,
            move |out: &mut [T], _| {
                // Never block a device callback behind the producer. A contended
                // callback outputs digital silence, including unsigned formats.
                out.fill(T::from_sample_(0.0));
                if let Ok(mut buffer) = shared.try_lock() {
                    for frame in out.chunks_exact_mut(channels) {
                        frame.fill(T::from_sample_(buffer.sample(rate)));
                    }
                }
            },
            move |error| errors.lock().unwrap().error = Some(format!("Speaker: {error}")),
            None,
        )
        .map_err(|e| e.to_string())
}
