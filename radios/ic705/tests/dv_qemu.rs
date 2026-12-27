//! Private native-data/LCD evidence; see the unverified UI cap in the plan.
mod support {
    pub mod dv;
}
use std::{
    io::Write,
    process::{Command, Stdio},
};

#[test]
#[ignore = "requires private firmware and a running hv QEMU target on loopback (notes/ic705-dv.md); native popup/history oracle still pending"]
fn qemu_synthetic_gmsk_dv_native_data_evidence() {
    let python = std::env::var_os("ICOM705_PYTHON").unwrap_or_else(|| "python3".into());
    let mut child = Command::new(python)
        .arg(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/dv_qemu.py"))
        .stdin(Stdio::piped())
        .spawn()
        .expect("launch loopback QEMU evidence collector");
    let mut input = child.stdin.take().unwrap();
    for loss in [false, true] {
        let wire = support::dv::wire(&support::dv::fixture::acceptance_iq(loss)).concat();
        input.write_all(&(wire.len() as u32).to_le_bytes()).unwrap();
        input.write_all(&wire).unwrap();
    }
    drop(input);
    assert!(child.wait().unwrap().success());
}
