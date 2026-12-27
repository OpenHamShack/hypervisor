//! Tiny synthetic assembler helpers; operands are chosen by each test.
pub fn memory_pair(first: &[u8], x: u8, second: &[u8], y: u8) -> Vec<u8> {
    let addresses = (u16::from(x) << 6) | u16::from(y);
    let mut result = vec![
        0x80 | first[0] >> 4,
        (addresses >> 4) as u8,
        ((addresses as u8 & 15) << 4) | (first[0] & 15),
        second[0],
    ];
    result.extend_from_slice(&first[2..]);
    result.extend_from_slice(&second[2..]);
    result
}

pub fn memory_mar(first: &[u8], destination: u8, selector: u8, argument: u8) -> Vec<u8> {
    let mut result = vec![
        0x80 | first[0] >> 4,
        first[1],
        destination << 4 | (first[0] & 15),
        0x10 | selector,
    ];
    result.extend_from_slice(&first[2..]);
    result.push(argument);
    result
}
