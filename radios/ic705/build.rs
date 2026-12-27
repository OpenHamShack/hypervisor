#[path = "src/gnss/position.rs"]
mod position;

fn main() {
    println!("cargo:rerun-if-env-changed=IC705_GNSS_POSITION");
    println!("cargo:rerun-if-changed=src/gnss/position.rs");
    if let Ok(value) = std::env::var("IC705_GNSS_POSITION") {
        assert!(
            position::Position::parse(&value).is_some(),
            "IC705_GNSS_POSITION must be latitude,longitude in decimal degrees (up to six fractional digits; latitude ±90, longitude ±180)"
        );
    }
}
