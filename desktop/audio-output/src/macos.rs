// SPDX-License-Identifier: MIT
//! CPAL's CoreAudio backend; the public PCM contract stays 48 kHz stereo i16.
use super::{Device, queue::Sink};
use cpal::{
    FromSample, SampleFormat, SampleRate, SizedSample, Stream, StreamConfig,
    traits::{DeviceTrait, HostTrait, StreamTrait},
};
use std::{io, sync::Arc};

pub fn devices() -> io::Result<Vec<Device>> {
    let mut out = vec![Device {
        id: "default".into(),
        name: "System default".into(),
    }];
    for device in cpal::default_host()
        .output_devices()
        .map_err(io::Error::other)?
    {
        let name = device.name().map_err(io::Error::other)?;
        // Use names rather than enumeration indexes: removing a device must
        // not silently select a different output on the next open.
        out.push(Device {
            id: format!("coreaudio:{name}"),
            name,
        });
    }
    Ok(out)
}

pub struct Output {
    _stream: Stream,
    sink: Arc<Sink>,
}
impl Output {
    pub fn open(id: &str) -> io::Result<Self> {
        let host = cpal::default_host();
        let device = if id == "default" {
            host.default_output_device()
        } else {
            let name = id
                .strip_prefix("coreaudio:")
                .ok_or_else(|| io::Error::other("invalid CoreAudio device"))?;
            host.output_devices()
                .map_err(io::Error::other)?
                .find(|d| d.name().is_ok_and(|n| n == name))
        }
        .ok_or_else(|| io::Error::other("selected CoreAudio output is unavailable"))?;
        let supported = device
            .supported_output_configs()
            .map_err(io::Error::other)?
            .find(|c| {
                c.channels() == 2
                    && c.min_sample_rate().0 <= 48_000
                    && c.max_sample_rate().0 >= 48_000
                    && matches!(
                        c.sample_format(),
                        SampleFormat::F32
                            | SampleFormat::I16
                            | SampleFormat::U16
                            | SampleFormat::F64
                    )
            })
            .ok_or_else(|| io::Error::other("output does not support 48 kHz stereo"))?
            .with_sample_rate(SampleRate(48_000));
        let config = supported.config();
        let sink = Arc::new(Sink::default());
        let stream = match supported.sample_format() {
            SampleFormat::F32 => stream::<f32>(&device, &config, sink.clone()),
            SampleFormat::I16 => stream::<i16>(&device, &config, sink.clone()),
            SampleFormat::U16 => stream::<u16>(&device, &config, sink.clone()),
            SampleFormat::F64 => stream::<f64>(&device, &config, sink.clone()),
            _ => unreachable!(),
        }?;
        stream.play().map_err(io::Error::other)?;
        Ok(Self {
            _stream: stream,
            sink,
        })
    }
    pub fn write(&mut self, pcm: &[i16]) -> io::Result<()> {
        self.sink.write(pcm)
    }
    pub fn underruns(&self) -> u64 {
        self.sink.underruns()
    }
}
fn stream<T: SizedSample + FromSample<i16>>(
    device: &cpal::Device,
    config: &StreamConfig,
    sink: Arc<Sink>,
) -> io::Result<Stream> {
    let errors = sink.clone();
    device
        .build_output_stream(
            config,
            move |out: &mut [T], _| sink.render(out, T::from_sample_),
            move |e| errors.fail(format!("CoreAudio: {e}")),
            None,
        )
        .map_err(io::Error::other)
}
