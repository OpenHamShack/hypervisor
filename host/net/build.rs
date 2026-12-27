fn main() {
    for name in [
        "ICOM_HV_UPDATE_KEY",
        "ICOM_HV_UPDATE_GENERATION",
        "ICOM_HV_UPDATE_RELEASE",
    ] {
        println!("cargo:rerun-if-env-changed={name}");
    }
    let number = |name| {
        std::env::var(name)
            .map(|v| {
                v.parse::<u64>()
                    .expect("update identity must be decimal u64")
            })
            .unwrap_or(0)
    };
    let generation = number("ICOM_HV_UPDATE_GENERATION");
    let release = number("ICOM_HV_UPDATE_RELEASE");
    assert!(
        release == 0 || generation != 0,
        "a release needs a compatibility generation"
    );
    let key = std::env::var("ICOM_HV_UPDATE_KEY").unwrap_or_else(|_| "00".repeat(32));
    assert!(
        key.len() == 64 && key.bytes().all(|b| b.is_ascii_hexdigit()),
        "update key must be 64 hex digits"
    );
    let key: Vec<u8> = (0..32)
        .map(|i| u8::from_str_radix(&key[i * 2..i * 2 + 2], 16).unwrap())
        .collect();
    let identity = format!("IHVGEN01{generation:016x}{release:016x}");
    let generated = format!(
        "pub const GENERATION: u64 = {generation};\npub const RELEASE: u64 = {release};\npub const KEY: [u8;32] = {key:?};\n#[used]\npub static IDENTITY: [u8;40] = *b\"{identity}\";\n"
    );
    std::fs::write(
        std::path::Path::new(&std::env::var("OUT_DIR").unwrap()).join("update_identity.rs"),
        generated,
    )
    .unwrap();
}
