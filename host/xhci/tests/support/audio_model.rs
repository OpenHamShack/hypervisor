// Synthetic UAC1 speaker + microphone. Facts from audio10/frmts10 and
// xHCI, not a dump of vendor or radio firmware. DMA is read at service
// time, not at the doorbell, to catch premature buffer reuse.
// Separate device-visible memory for the noncoherent regression. Only a
// completed clean publishes CPU writes to this image; service reads it later.
#[derive(Default)]
struct AudioDmaImage {
    buffers: std::collections::HashMap<usize, Vec<u8>>,
    maintenance: Vec<(bool, usize, usize)>, // clean?, address, length
}
struct AudioDma(std::rc::Rc<RefCell<AudioDmaImage>>);
impl xhci::Dma for AudioDma {
    fn clean(&self, address: usize, len: usize) {
        let mut image = self.0.borrow_mut();
        image.maintenance.push((true, address, len));
        if len == 1024 && address % 1024 == 0 {
            let bytes = (0..len).map(|i| unsafe { core::ptr::read_volatile((address+i) as *const u8) }).collect();
            image.buffers.insert(address, bytes);
        }
    }
    fn invalidate(&self, address: usize, len: usize) {
        let mut image = self.0.borrow_mut();
        image.maintenance.push((false, address, len));
        if let Some(bytes) = image.buffers.get(&address).filter(|b| b.len() == len) {
            for (i, b) in bytes.iter().enumerate() {
                unsafe { core::ptr::write_volatile((address+i) as *mut u8, *b); }
            }
        }
    }
}
struct AudioTd {
    slot: usize,
    dci: usize,
    trb: u64,
    buffer: u64,
    len: usize,
    due: u64,
}
struct AudioModel {
    vendor: u16,
    product: u16,
    product_name: Option<Vec<u8>>,
    serial: Option<Vec<u8>>,
    serial_unreadable: bool,
    dma_image: Option<std::rc::Rc<RefCell<AudioDmaImage>>>,
    configuration: Vec<u8>,
    requests: Vec<(Setup, Vec<u8>)>,
    rate: u32,
    feedback: bool,
    feedback_q16: Option<u32>,
    high_speed: bool,
    pending: Vec<AudioTd>,
    packets: Vec<(u16, Vec<u8>)>,
    frames: Vec<u16>,
    configured: bool,
    alternate: u16,
    mute_stall: bool,
    mute: [u8; 3],
    volume: [i16; 3],
    volume_min: i16,
    volume_max: i16,
    volume_res: i16,
    unsupported_range: bool,
    prefetch_link: bool,
    segment_trbs: usize,
    cached_links: std::collections::HashMap<u64, [u32; 4]>,
    order: Vec<&'static str>,
    asap_seen: usize,
}
fn audio_configuration(hz: u32, channels: u8, capture: bool, feedback: bool) -> Vec<u8> {
    let mut d = vec![9, 2, 0, 0, if capture { 3 } else { 2 }, 1, 0, 0x80, 50];
    d.extend([9, 4, 0, 0, 0, 1, 1, 0, 0]);
    let ac = d.len();
    d.extend([10, 0x24, 1, 0, 1, 0, 0, 2, 1, 2]);
    d.extend([12, 0x24, 2, 1, 1, 1, 0, channels, 3, 0, 0, 0]); // USB streaming input
    d.extend([10, 0x24, 6, 2, 1, 1, 3, 3, 3, 0]); // playback mute/volume
    d.extend([9, 0x24, 3, 3, 1, 3, 0, 2, 0]); // speaker output
    d.extend([12, 0x24, 2, 4, 1, 2, 0, 1, 0, 0, 0, 0]); // microphone input
    d.extend([9, 0x24, 6, 5, 4, 1, 3, 3, 0]);
    d.extend([9, 0x24, 3, 6, 1, 1, 0, 5, 0]); // USB capture output
    let n = (d.len() - ac) as u16;
    d[ac + 5..ac + 7].copy_from_slice(&n.to_le_bytes());
    if capture {
        d.extend([9, 4, 2, 0, 0, 1, 2, 0, 0]);
        d.extend([9, 4, 2, 1, 1, 1, 2, 0, 0]);
        d.extend([7, 0x24, 1, 6, 1, 1, 0]);
        d.extend([11, 0x24, 2, 1, 1, 2, 16, 1, 0x80, 0xbb, 0]);
        d.extend([9, 5, 0x83, 5, 100, 0, 1, 0, 0]);
        d.extend([7, 0x25, 1, 1, 0, 0, 0]);
    }
    d.extend([9, 4, 1, 0, 0, 1, 2, 0, 0]);
    d.extend([9, 4, 1, 1, if feedback { 2 } else { 1 }, 1, 2, 0, 0]);
    d.extend([7, 0x24, 1, 1, 1, 1, 0]);
    d.extend([
        11,
        0x24,
        2,
        1,
        channels,
        2,
        16,
        1,
        hz as u8,
        (hz >> 8) as u8,
        (hz >> 16) as u8,
    ]);
    let mps = (hz.div_ceil(1000) + 1) * channels as u32 * 2;
    d.extend([
        9,
        5,
        1,
        if feedback { 5 } else { 9 },
        mps as u8,
        (mps >> 8) as u8,
        1,
        0,
        if feedback { 0x82 } else { 0 },
    ]);
    d.extend([7, 0x25, 1, 1, 0, 0, 0]);
    if feedback {
        d.extend([9, 5, 0x82, 0x01, 3, 0, 1, 4, 0]);
    }
    let len = d.len() as u16;
    d[2..4].copy_from_slice(&len.to_le_bytes());
    d
}
impl Fake {
    fn audio(hz: u32, channels: u8, capture: bool, feedback: bool) -> Self {
        let f = Self::new();
        f.st.borrow_mut().audio = Some(AudioModel {
            vendor: 0x0d8c,
            product: 0x000c,
            product_name: None,
            serial: None,
            serial_unreadable: false,
            dma_image: None,
            configuration: audio_configuration(hz, channels, capture, feedback),
            requests: Vec::new(),
            rate: hz,
            feedback,
            feedback_q16: None,
            high_speed: false,
            pending: Vec::new(),
            packets: Vec::new(),
            frames: Vec::new(),
            configured: false,
            alternate: 0,
            mute_stall: false,
            mute: [1; 3],
            volume: [-24 * 256; 3],
            volume_min: -48 * 256,
            volume_max: 0,
            volume_res: 256,
            unsupported_range: false,
            prefetch_link: false,
            segment_trbs: 32,
            cached_links: Default::default(),
            order: Vec::new(),
            asap_seen: 0,
        });
        f
    }
    fn audio_control(&self, s: Setup, out: &[u8]) -> Result<Vec<u8>, ()> {
        let mut st = self.st.borrow_mut();
        let a = st.audio.as_mut().unwrap();
        a.requests.push((s, out.to_vec()));
        match (s.request_type, s.request) {
            (0x80, 6) if s.value >> 8 == 1 => {
                let mut d = [
                    18, 1, 0x10, 1, 0, 0, 0, 64, 0x8c, 0x0d, 0x0c, 0, 0, 1, 0, 0, 0, 1,
                ];
                d[8..10].copy_from_slice(&a.vendor.to_le_bytes());
                d[10..12].copy_from_slice(&a.product.to_le_bytes());
                d[15] = if a.product_name.is_some() {1} else {0};
                d[16] = if a.serial.is_some() || a.serial_unreadable {2} else {0};
                Ok(d[..(s.length as usize).min(18)].to_vec())
            }
            (0x80, 6) if s.value >> 8 == 3 => {
                if s.value as u8 == 0 { return Ok(vec![4,3,9,4]); }
                assert_eq!(s.index,0x409);
                let text = match s.value as u8 {
                    1 => a.product_name.as_ref(),
                    2 if !a.serial_unreadable => a.serial.as_ref(),
                    _ => None,
                }.ok_or(())?;
                let mut d = vec![(text.len()+2) as u8,3];
                d.extend_from_slice(text);
                Ok(d[..(s.length as usize).min(d.len())].to_vec())
            }
            (0x80, 6) if s.value >> 8 == 2 => {
                Ok(a.configuration[..(s.length as usize).min(a.configuration.len())].to_vec())
            }
            (0, 9) => {
                assert_eq!(s.value, 1);
                a.configured = true;
                Ok(vec![])
            }
            (1, 11) => {
                assert!(a.configured);
                assert_eq!(s.index, 1, "never open microphone interface 2");
                assert_eq!(s.value, 1);
                a.order.push("set-interface");
                a.alternate = s.value;
                Ok(vec![])
            }
            (0x22, 1) => {
                assert_eq!((s.value, s.index, s.length), (0x100, 1, 3));
                assert_eq!(
                    out,
                    [a.rate as u8, (a.rate >> 8) as u8, (a.rate >> 16) as u8]
                );
                Ok(out.to_vec())
            }
            (0xa1, request @ (0x81..=0x84)) => {
                assert_eq!(s.index, 0x200, "only playback Feature Unit 2");
                let channel = (s.value & 255) as usize;
                assert!(channel <= 2, "advertised playback channel only");
                if s.value >> 8 == 1 {
                    assert_eq!((request, s.length), (0x81, 1), "mute has no range requests");
                    if a.mute_stall { Err(()) } else { Ok(vec![a.mute[channel]]) }
                } else {
                    assert_eq!((s.value >> 8, s.length), (2, 2));
                    if a.unsupported_range && request != 0x81 { return Err(()); }
                    let value = match request {
                        0x81 => a.volume[channel], 0x82 => a.volume_min,
                        0x83 => a.volume_max, _ => a.volume_res,
                    };
                    Ok(value.to_le_bytes().to_vec())
                }
            }
            (0x21, 1) => {
                assert_eq!(s.index, 0x200, "only playback Feature Unit 2, never capture FU 5");
                let channel = (s.value & 255) as usize;
                assert!(channel <= 2);
                if s.value >> 8 == 1 {
                    assert_eq!(s.length, 1);
                    assert!(out[0] <= 1);
                    a.mute[channel] = out[0];
                } else {
                    assert_eq!((s.value >> 8, s.length), (2, 2));
                    let value = i16::from_le_bytes([out[0], out[1]]);
                    assert!((a.volume_min..=a.volume_max).contains(&value), "volume in advertised range");
                    assert_eq!((value as i32 - a.volume_min as i32) % a.volume_res as i32, 0);
                    a.volume[channel] = value;
                }
                Ok(out.to_vec())
            }
            _ => panic!("unexpected UAC1 request {s:?}"),
        }
    }
    fn queue_audio(&self, slot: usize, dci: usize, at: u64, w: [u32; 4]) {
        let mut st = self.st.borrow_mut();
        let ep = st.slots[slot].eps[dci];
        assert!(dci == 2 || dci == 5, "no microphone transfers");
        assert_ne!(w[3] & (1 << 5), 0, "IOC on every TD");
        assert_eq!(
            w[3] & ((3 << 7) | (15 << 16)),
            0,
            "single packet"
        );
        let buffer = w[0] as u64 | (w[1] as u64) << 32;
        let len = (w[2] & 0x1ffff) as usize;
        assert!(len <= ep.mps as usize);
        assert_eq!(
            buffer >> 16,
            (buffer + len.max(1) as u64 - 1) >> 16,
            "64 KB boundary"
        );
        let frame = ((w[3] >> 20) & 2047) as u16;
        let now = self.now.get() / 1000;
        let asap = w[3] & (1 << 31) != 0;
        let delta = if asap { assert_eq!(frame, 0, "ASAP carries no Frame ID"); 1 }
            else { frame.wrapping_sub((now & 2047) as u16) & 2047 };
        // Fake HCSPARAMS2 advertises IST=0. The implementation must still
        // leave more than one microframe for fetch uncertainty.
        assert!(delta >= 1 && delta < 1024, "TD must be in the future");
        let a = st.audio.as_mut().unwrap();
        assert!(a.configured && a.alternate == 1);
        if asap { a.asap_seen += 1; }
        if dci == 2 {
            a.frames.push(frame);
        }
        if dci == 2 {
            if let Some(image) = &a.dma_image {
                let image = image.borrow();
                let data_clean = image.maintenance.iter().rposition(|&(clean, addr, n)| clean && addr == buffer as usize && n == 1024).expect("OUT buffer must be cleaned");
                let trb_clean = image.maintenance.iter().rposition(|&(clean, addr, n)| clean && addr == at as usize && n == 16).expect("TRB must be cleaned before doorbell");
                assert!(data_clean < trb_clean, "payload publication precedes TRB publication");
            }
        }
        a.pending.push(AudioTd {
            slot,
            dci,
            trb: at,
            buffer,
            len,
            due: now + delta as u64,
        });
        st.slots[slot].eps[dci].dequeue = at + 16;
    }
    fn audio_read_trb(&self, slot: usize, dci: usize, at: u64) -> [u32; 4] {
        let mut st = self.st.borrow_mut();
        if dci == 1 || st.slots[slot].device != Some(DeviceId::Keyboard) { return read_trb(at); }
        let Some(a) = st.audio.as_mut() else { return read_trb(at); };
        if !a.prefetch_link { return read_trb(at); }
        let base = at & !511;
        let link = base + (a.segment_trbs as u64 - 1) * 16;
        // One speculative 64-byte read ahead of the last data group.
        if at >= link - 7 * 16 && at < link {
            a.cached_links.entry(link).or_insert_with(|| read_trb(link));
        }
        if at == link {
            let cached = a.cached_links.get(&at).copied().unwrap_or_else(|| read_trb(at));
            if trb::ty(cached[3]) == trb::LINK { a.cached_links.remove(&at); }
            return cached;
        }
        read_trb(at)
    }
    fn audio_tick(&self, ms: u64) {
        self.now.set(self.now.get() + ms * 1000);
        let due = self.now.get() / 1000;
        let mut finished = Vec::new();
        {
            let mut st = self.st.borrow_mut();
            if !st.keyboard_present {
                return;
            }
            let a = st.audio.as_mut().unwrap();
            let mut i = 0;
            while i < a.pending.len() {
                if a.pending[i].due > due {
                    i += 1;
                    continue;
                }
                let td = a.pending.remove(i);
                if td.dci == 2 {
                    let data = if let Some(image) = &a.dma_image {
                        image.borrow().buffers.get(&(td.buffer as usize)).expect("cleaned DMA buffer")[..td.len].to_vec()
                    } else {
                        (0..td.len).map(|k| unsafe {
                            core::ptr::read_volatile((td.buffer + k as u64) as *const u8)
                        }).collect()
                    };
                    a.packets.push(((td.due & 2047) as u16, data));
                } else {
                    let q16 = a.feedback_q16.unwrap_or((a.rate as u64 * 65536 / 1000) as u32);
                    let wire = if a.high_speed { q16 / 8 } else { q16 / 4 };
                    let bytes = wire.to_le_bytes();
                    for k in 0..td.len {
                        unsafe {
                            core::ptr::write_volatile((td.buffer + k as u64) as *mut u8, bytes[k]);
                        }
                    }
                }
                finished.push(td);
            }
        }
        for (index, td) in finished.iter().enumerate() {
            self.post_transfer_event(td.slot, td.dci, td.trb, 0, code::SUCCESS);
            if !self
                .st
                .borrow()
                .audio
                .as_ref()
                .unwrap()
                .pending
                .iter()
                .any(|p| p.slot == td.slot && p.dci == td.dci)
                && !finished[index + 1..]
                    .iter()
                    .any(|p| p.slot == td.slot && p.dci == td.dci)
            {
                self.post_transfer_event(td.slot, td.dci, 0, 0, 14);
            }
        }
    }
}
