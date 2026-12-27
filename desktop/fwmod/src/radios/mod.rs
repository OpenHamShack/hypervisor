//! Register a new codec here; the core and operation schema remain unchanged.
pub mod demo;
pub mod ic705;
pub mod ic7300;
pub mod ic7610;
pub mod ic9700;
use crate::{Code, Result, codec::ContainerCodec, err};
use std::sync::Arc;
pub fn codecs() -> Vec<Arc<dyn ContainerCodec>> {
    vec![
        Arc::new(ic7300::IC7300),
        Arc::new(ic705::IC705),
        Arc::new(ic7610::IC7610),
        Arc::new(ic9700::IC9700),
        Arc::new(demo::Demo),
    ]
}
pub fn get_codec(name: &str) -> Result<Arc<dyn ContainerCodec>> {
    let mut found = codecs().into_iter().filter(|c| c.name() == name);
    let codec = found
        .next()
        .ok_or_else(|| err(Code::E_CODEC, format!("no registered codec {name}")))?;
    if found.next().is_some() {
        return Err(err(
            Code::E_CODEC,
            format!("ambiguous registered codec {name}"),
        ));
    }
    Ok(codec)
}
