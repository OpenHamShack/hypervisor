//! Synthetic data only. Shared NOR semantics: Winbond W25Q32JV sections
//! 8.2.1-4, 8.2.13-17, 8.2.27-28; no board identity is inferred.
use c55x::{
    exec::{Bus, BusError},
    peripherals::C5517,
    spi::{
        Transfer,
        flash::{Flash, ReadSpan, Sector},
    },
};

fn shift(
    flash: &mut Flash<'_>,
    output: u32,
    bits: u8,
    first: bool,
    last: bool,
) -> Result<u32, BusError> {
    flash.transfer(&Transfer {
        select: 0,
        bits,
        output: output << (32 - bits),
        first,
        last,
    })
}

#[test]
fn read_header_and_payload_across_arbitrary_character_boundaries() {
    let data: Vec<u8> = (0..256).map(|n| (n * 17) as u8).collect();
    // Every character size, with command/address/data boundaries inside
    // characters. Output is left aligned, received bits right aligned.
    for width in 1..=32 {
        let wire: [u8; 8] = [0x03, 0, 0, 0x35, 0xff, 0xff, 0xff, 0xff];
        let mut f = Flash::new(&data, 0).unwrap();
        let mut received = 0u64;
        let mut pos = 0;
        while pos < 64 {
            let bits = width.min(64 - pos);
            let mut out = 0;
            for bit in pos..pos + bits {
                out = (out << 1) | u32::from((wire[bit as usize / 8] >> (7 - bit % 8)) & 1);
            }
            let input = shift(&mut f, out, bits, pos == 0, pos + bits == 64).unwrap();
            received = (received << bits) | u64::from(input);
            pos += bits;
        }
        assert_eq!(
            received as u32,
            u32::from_be_bytes(data[0x35..0x39].try_into().unwrap())
        );
        assert_eq!(
            f.read_span(),
            Some(ReadSpan {
                address: 0x35,
                bytes: 4
            })
        );
        assert_eq!((f.transactions, f.reads), (1, 4));
    }
}

#[test]
fn fast_read_consumes_one_dummy_byte_and_new_cs_restarts_the_command() {
    let data = [0x52, 0x18, 0xc3, 0xe7];
    let mut f = Flash::new(&data, 0).unwrap();
    shift(&mut f, 0x0b000001, 32, true, false).unwrap();
    assert_eq!(
        shift(&mut f, 0x731234, 24, false, true).unwrap() & 0xffff,
        0x18c3
    );
    // A new CS after a partial command discards the old shift state.
    shift(&mut f, 0, 3, true, false).unwrap();
    shift(&mut f, 0x03000000, 32, true, false).unwrap();
    assert_eq!(shift(&mut f, 0, 8, false, true).unwrap(), 0x52);
    assert_eq!(shift(&mut f, 0, 8, false, true), Err(BusError::NotReady));
}

#[test]
fn missing_backing_and_unsupported_commands_do_not_manufacture_data() {
    assert!(Flash::new(&[], 0).is_err());
    assert!(Flash::new(&[0], 4).is_err());
    for (command, error) in [
        (0x02, BusError::ReadOnly),
        (0x20, BusError::ReadOnly),
        (0x9f, BusError::Unsupported),
        (0x7e, BusError::Unsupported),
    ] {
        let mut f = Flash::new(&[0; 4], 0).unwrap();
        assert_eq!(shift(&mut f, command, 8, true, true), Err(error));
    }
    let mut f = Flash::new(&[0x12, 0x34], 0).unwrap();
    shift(&mut f, 0x03000001, 32, true, false).unwrap();
    assert_eq!(shift(&mut f, 0, 8, false, false).unwrap(), 0x34);
    assert_eq!(shift(&mut f, 0, 8, false, true), Err(BusError::Unmapped));
    assert_eq!(f.reads, 1);
    assert_eq!(
        f.transfer(&Transfer {
            select: 1,
            bits: 8,
            output: 0,
            first: true,
            last: true
        }),
        Err(BusError::Unsupported)
    );
}

#[test]
fn controller_frame_and_reset_drive_target_chip_select() {
    let mut bus = C5517::<0>::default();
    let mut f = Flash::new(&[0x56, 0xab, 0x19], 0).unwrap();
    bus.write(0x3001, 0x8000).unwrap();
    bus.write(0x3004, 1).unwrap(); // Header and data, 32 bits each.
    bus.write(0x3008, 0).unwrap();
    bus.write(0x3009, 0x0300).unwrap();
    bus.write(0x3005, (31 << 3) | 2).unwrap();
    let t = bus.spi.take_transfer().unwrap();
    let input = f.transfer(&t).unwrap();
    bus.spi.complete(input).unwrap();
    // Abort before data; the next controller transaction must start afresh.
    bus.write(0x3001, 0x4000).unwrap();
    bus.write(0x3001, 0x8000).unwrap();
    bus.write(0x3004, 1).unwrap();
    bus.write(0x3008, 1).unwrap();
    bus.write(0x3009, 0x0300).unwrap();
    bus.write(0x3005, (31 << 3) | 2).unwrap();
    let t = bus.spi.take_transfer().unwrap();
    assert!(t.first);
    let input = f.transfer(&t).unwrap();
    bus.spi.complete(input).unwrap();
    bus.write(0x3005, (15 << 3) | 1).unwrap();
    let t = bus.spi.take_transfer().unwrap();
    assert!(!t.first && t.last);
    let input = f.transfer(&t).unwrap();
    bus.spi.complete(input).unwrap();
    assert_eq!(bus.read(0x3008).unwrap(), 0xab19);
    assert_eq!(bus.read(0x3006).unwrap(), 6);
    assert_eq!(
        f.read_span(),
        Some(ReadSpan {
            address: 1,
            bytes: 2
        })
    );
}

fn frame(f: &mut Flash<'_>, bytes: &[u8]) -> Result<Vec<u8>, BusError> {
    bytes
        .iter()
        .enumerate()
        .map(|(n, &b)| shift(f, u32::from(b), 8, n == 0, n + 1 == bytes.len()).map(|v| v as u8))
        .collect()
}
fn command(f: &mut Flash<'_>, opcode: u8) {
    frame(f, &[opcode]).unwrap();
}
fn header(op: u8, address: u32) -> Vec<u8> {
    vec![
        op,
        (address >> 16) as u8,
        (address >> 8) as u8,
        address as u8,
    ]
}
fn program(f: &mut Flash<'_>, address: u32, data: &[u8]) -> Result<(), BusError> {
    let mut wire = header(0x02, address);
    wire.extend_from_slice(data);
    frame(f, &wire).map(|_| ())
}
fn read(f: &mut Flash<'_>, address: u32, count: usize) -> Vec<u8> {
    let mut wire = header(0x03, address);
    wire.resize(count + 4, 0);
    frame(f, &wire).unwrap()[4..].to_vec()
}
fn status(f: &mut Flash<'_>) -> u8 {
    frame(f, &[0x05, 0]).unwrap()[1]
}

#[test]
fn write_latch_requires_complete_cs_and_is_consumed_by_each_write() {
    let data = vec![0xff; 4096];
    let mut arena = vec![Sector::EMPTY; 1];
    let mut f = Flash::with_overlay(&data, 0, &mut arena).unwrap();
    assert_eq!(status(&mut f), 0);
    shift(&mut f, 0x06, 8, true, false).unwrap();
    assert_eq!(f.status(), 0); // WREN has not seen CS rising.
    f.deselect();
    assert_eq!(f.status(), 0);
    command(&mut f, 0x06);
    assert_eq!(status(&mut f), 2);
    command(&mut f, 0x04);
    assert_eq!(status(&mut f), 0);
    assert_eq!(program(&mut f, 0, &[0x55]), Err(BusError::ReadOnly));
    command(&mut f, 0x06);
    program(&mut f, 0, &[0x55]).unwrap();
    assert_eq!(status(&mut f), 3); // WIP and WEL stay set until completion.
    assert_eq!(frame(&mut f, &[0x06]), Err(BusError::NotReady));
    for _ in 0..20 {
        assert_eq!(status(&mut f), 3);
    } // Polling cannot finish it.
    f.tick(31);
    assert_eq!(status(&mut f), 3);
    f.tick(1);
    assert_eq!(status(&mut f), 0);
    assert_eq!(read(&mut f, 0, 1), [0x55]);
    assert_eq!(program(&mut f, 1, &[0]), Err(BusError::ReadOnly));
    command(&mut f, 0x06);
    frame(&mut f, &[0x01, 0]).unwrap();
    assert_eq!(status(&mut f), 3);
    f.tick(16);
    assert_eq!(status(&mut f), 0);
    command(&mut f, 0x06);
    assert_eq!(frame(&mut f, &[0x01, 0x80]), Err(BusError::Unsupported));
    assert_eq!(f.status(), 2); // Unknown protection layout never succeeds.
}

#[test]
fn page_latch_wraps_and_only_completion_changes_one_bits_to_zero() {
    let data = vec![0xff; 8192];
    let mut arena = vec![Sector::EMPTY; 2];
    let mut f = Flash::with_overlay(&data, 0, &mut arena).unwrap();
    command(&mut f, 0x06);
    // Last 256 bytes overwrite the wrapped page latch before NOR programming.
    let mut payload = vec![0; 256];
    payload.extend_from_slice(&[0xf0, 0x0f, 0xaa, 0x55]);
    program(&mut f, 0x1fe, &payload).unwrap();
    assert_eq!(f.programs, 1);
    assert_eq!(f.overlay_sectors(), 1);
    f.tick(u32::MAX);
    assert_eq!(read(&mut f, 0x1fe, 4), [0xf0, 0x0f, 0xff, 0xff]);
    assert_eq!(read(&mut f, 0x100, 3), [0xaa, 0x55, 0]);
    assert_eq!(read(&mut f, 0xff, 1), [0xff]);
    command(&mut f, 0x06);
    program(&mut f, 0x1fe, &[0x3f, 0xf3]).unwrap();
    f.tick(32);
    assert_eq!(read(&mut f, 0x1fe, 2), [0x30, 3]);
    assert!(data.iter().all(|&b| b == 0xff));
}

#[test]
fn erase_aligns_sector_and_both_block_sizes_without_touching_neighbors() {
    for (op, size) in [(0x20, 4096), (0x52, 32768), (0xd8, 65536)] {
        let data = vec![0; 3 * 65536];
        let mut arena = vec![Sector::EMPTY; 16];
        let mut f = Flash::with_overlay(&data, 0, &mut arena).unwrap();
        command(&mut f, 0x06);
        frame(&mut f, &header(op, size + 0x123)).unwrap();
        assert_eq!(status(&mut f), 3);
        f.tick(255);
        assert_eq!(status(&mut f), 3);
        f.tick(1);
        assert_eq!(read(&mut f, size - 1, 2), [0, 0xff]);
        assert!(read(&mut f, size, size as usize).iter().all(|&v| v == 0xff));
        assert_eq!(read(&mut f, 2 * size - 1, 2), [0xff, 0]);
        // Program and erase the same overlay sector again.
        command(&mut f, 0x06);
        program(&mut f, size + 4, &[0x35]).unwrap();
        f.tick(32);
        assert_eq!(read(&mut f, size + 4, 1), [0x35]);
        command(&mut f, 0x06);
        frame(&mut f, &header(op, size)).unwrap();
        f.tick(256);
        assert_eq!(read(&mut f, size + 4, 1), [0xff]);
        assert!(data.iter().all(|&v| v == 0));
    }
    for op in [0x60, 0xc7] {
        let data = vec![0; 8192];
        let mut arena = vec![Sector::EMPTY; 2];
        let mut f = Flash::with_overlay(&data, 0, &mut arena).unwrap();
        command(&mut f, 0x06);
        command(&mut f, op);
        assert_eq!(status(&mut f), 3);
        f.tick(1024);
        assert!(read(&mut f, 0, 8192).iter().all(|&v| v == 0xff));
    }
}

#[test]
fn malformed_aborted_and_exhausted_writes_leave_backing_and_latch_intact() {
    let data = vec![0x96; 65536];
    let mut arena = vec![Sector::EMPTY; 1];
    let mut f = Flash::with_overlay(&data, 0, &mut arena).unwrap();
    command(&mut f, 0x06);
    assert_eq!(frame(&mut f, &[0x02, 0, 0]), Err(BusError::Unsupported));
    assert_eq!(f.status(), 2);
    assert_eq!(program(&mut f, 0, &[]), Err(BusError::Unsupported));
    // An abort with staged data must not program anything.
    shift(&mut f, 0x02000000, 32, true, false).unwrap();
    shift(&mut f, 0, 8, false, false).unwrap();
    f.deselect();
    f.tick(1000);
    assert_eq!(read(&mut f, 0, 1), [0x96]);
    assert_eq!(frame(&mut f, &header(0xd8, 0)), Err(BusError::QueueFull));
    assert_eq!(f.overlay_sectors(), 0); // Preflight is atomic.
    assert_eq!(f.status(), 2);
    assert_eq!(program(&mut f, 65536, &[0]), Err(BusError::Unmapped));
    assert_eq!(frame(&mut f, &[0x06, 0]), Err(BusError::Unsupported));
    assert_eq!(f.status(), 2);
    assert_eq!(
        shift(&mut f, 0x06, 7, true, true),
        Err(BusError::Unsupported)
    );
    assert_eq!(frame(&mut f, &[0x7d]), Err(BusError::Unsupported));
    assert_eq!(f.command_span().unwrap().opcode, 0x7d);
    assert_eq!(read(&mut f, 0, 1), [0x96]);
}

#[test]
fn id_and_sfdp_require_explicit_part_data_and_exact_dummy_clocks() {
    let mut f = Flash::new(&[0xff], 0).unwrap();
    for op in [0x9f, 0x5a] {
        assert_eq!(frame(&mut f, &[op]), Err(BusError::Unsupported));
    }
    let id = [0x42, 0x17, 0x19]; // Deliberately synthetic identity.
    let sfdp = [b'S', b'F', b'D', b'P', 9, 8, 7, 6];
    f.identity(&id, &sfdp);
    assert_eq!(frame(&mut f, &[0x9f, 0, 0, 0]).unwrap()[1..], id);
    assert_eq!(
        frame(&mut f, &[0x5a, 0, 0, 2, 0x12, 0, 0, 0]).unwrap()[5..],
        sfdp[2..5]
    );
    assert_eq!(frame(&mut f, &[0x9f, 0, 0, 0, 0]), Err(BusError::Unmapped));
}

#[test]
fn backing_file_is_opened_read_only_and_overlay_is_discardable() {
    use std::{fs, io::Write};
    let path = std::env::temp_dir().join(format!("c55x-flash-{}.bin", std::process::id()));
    let original = vec![0x5a; 8192];
    let mut file = fs::OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(&path)
        .unwrap();
    file.write_all(&original).unwrap();
    drop(file);
    let backing = fs::read(&path).unwrap(); // Flash receives only an immutable slice.
    let mut arena = vec![Sector::EMPTY; 2];
    {
        let mut f = Flash::with_overlay(&backing, 0, &mut arena).unwrap();
        command(&mut f, 0x06);
        program(&mut f, 0, &[0]).unwrap();
        f.tick(32);
        assert_eq!(read(&mut f, 0, 1), [0]);
        command(&mut f, 0x06);
        frame(&mut f, &header(0x20, 0)).unwrap();
        f.tick(256);
        assert_eq!(read(&mut f, 0, 1), [0xff]);
    }
    assert_eq!(fs::read(&path).unwrap(), original);
    let mut restarted = Flash::with_overlay(&backing, 0, &mut arena).unwrap();
    assert_eq!(read(&mut restarted, 0, 1), [0x5a]);
    fs::remove_file(path).unwrap();
}

#[test]
fn program_accepts_every_character_width_and_status_latches_each_output_byte() {
    let backing = vec![0xff; 4096];
    for width in 1u8..=32 {
        let mut arena = vec![Sector::EMPTY; 1];
        let mut f = Flash::with_overlay(&backing, 0, &mut arena).unwrap();
        command(&mut f, 0x06);
        let wire: [u8; 8] = [0x02, 0, 0, 0xfe, 0x12, 0x34, 0x56, 0x78];
        let mut pos = 0u8;
        while pos < 64 {
            let bits = width.min(64 - pos);
            let mut output = 0;
            for bit in pos..pos + bits {
                output = (output << 1) | u32::from((wire[bit as usize / 8] >> (7 - bit % 8)) & 1);
            }
            shift(&mut f, output, bits, pos == 0, pos + bits == 64).unwrap();
            pos += bits;
        }
        assert_eq!(f.status(), 3);
        shift(&mut f, 0x05, 8, true, false).unwrap();
        assert_eq!(shift(&mut f, 0, 4, false, false).unwrap(), 0);
        f.tick(32); // Finish halfway through the shifted status byte.
        assert_eq!(shift(&mut f, 0, 4, false, false).unwrap(), 3);
        assert_eq!(shift(&mut f, 0, 8, false, true).unwrap(), 0);
        assert_eq!(read(&mut f, 0xfe, 2), [0x12, 0x34]);
        assert_eq!(read(&mut f, 0, 2), [0x56, 0x78]);
    }
}
