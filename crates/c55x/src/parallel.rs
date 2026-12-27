//! Packed soft-dual layout, inferred from TI dis55 and checked against the
//! operand/parallel rules in SPRU374G / SPRU375G sections 2.4 and table 6-2.
//! Prefix 8h plus the first opcode's high nibble; address bits, then the
//! first opcode's low nibble and the second opcode. Remaining operand bytes
//! follow in operation order. No firmware-specific patterns or operands.
use crate::{DecodeError, Instruction, Packet, Qualifier, decode_instruction};

pub(super) fn decode_soft(bytes: &[u8]) -> Result<Packet, DecodeError> {
    if bytes.len() < 4 {
        return Err(DecodeError::Truncated { needed: 4 });
    }
    let mut a = [0; 8];
    a[0] = (bytes[0] << 4) | (bytes[2] & 15);
    a[1] = 1; // Substitute a non-extended Smem while matching the base form.
    let n = (bytes.len() - 4).min(6);
    a[2..2 + n].copy_from_slice(&bytes[4..4 + n]);
    let mut first = decode_instruction(&a, false)?;
    if first.address().is_none() || !memory_eligible(first) {
        return Err(DecodeError::InvalidParallel);
    }
    let tail = 2 + first.len as usize;
    if bytes.len() < tail {
        return Err(DecodeError::Truncated { needed: tail });
    }
    let mut b = [0; 8];
    let second = if bytes[3] >= 0xa0 {
        // Two memory operands: XXXMMM YYYMMM, followed by the opcode nibble.
        let x = bytes[1] >> 2;
        let y = ((bytes[1] & 3) << 4) | (bytes[2] >> 4);
        a[1] = smem(x);
        first = decode_instruction(&a[..first.len as usize], false)?;
        first.dual = Some(x);
        b[0] = bytes[3];
        b[1] = smem(y);
        let n = (bytes.len() - tail).min(6);
        b[2..2 + n].copy_from_slice(&bytes[tail..tail + n]);
        let mut i = decode_instruction(&b, false)?;
        if i.address().is_none() || !memory_eligible(i) {
            return Err(DecodeError::InvalidParallel);
        }
        i.dual = Some(y);
        i
    } else if bytes[3] & 0xf0 == 0x10 && bytes[3] & 7 <= 6 {
        // MAR: the full Smem byte survives. Its companion's destination
        // occupies the spare nibble; the MAR selector moves to opcode byte 3.
        if crate::address_extension_len(bytes[1]) != 0 {
            return Err(DecodeError::InvalidParallel);
        }
        a[1] = bytes[1];
        first = decode_instruction(&a[..first.len as usize], false)?;
        if first.address_extension().is_some() {
            return Err(DecodeError::InvalidParallel);
        }
        if bytes.len() < tail + 1 {
            return Err(DecodeError::Truncated { needed: tail + 1 });
        }
        b[0] = 0x14;
        b[1] = bytes[tail];
        b[2] = (bytes[2] & 0xf0) | (bytes[3] & 15);
        decode_instruction(&b[..3], false)?
    } else {
        return Err(DecodeError::InvalidParallel);
    };
    let len = first.len + second.len;
    if len as usize > crate::MAX_PACKET_BYTES {
        return Err(DecodeError::TooLong);
    }
    if bytes.len() < len as usize {
        return Err(DecodeError::Truncated {
            needed: len as usize,
        });
    }
    let mut second = second;
    second.parallel = true;
    Ok(Packet {
        first,
        second: Some(second),
        len,
        soft_dual: true,
    })
}

fn smem(xy: u8) -> u8 {
    (xy >> 3) << 5 | [1, 3, 5, 7, 0x13, 9, 0x15, 0xb][(xy & 7) as usize]
}

fn memory_eligible(i: Instruction) -> bool {
    let s = i.form.syntax();
    i.qualifier == Qualifier::None
        && !s.contains("byte(")
        && !s.contains("Baddr")
        && !matches!(
            i.mnemonic().as_str(),
            "BCLR" | "BSET" | "BNOT" | "BTSTCLR" | "BTSTSET" | "BTSTNOT"
        )
}
