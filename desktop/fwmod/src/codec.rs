//! The §15 interface. All container formats, transforms and budgets are codec-owned.
use crate::{Build, Code, Profile, Recipe, Result, err, json::Value};
use std::{
    collections::BTreeMap,
    ops::{Index, IndexMut, Range},
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ByteOrder {
    Little,
    Big,
}
#[derive(Clone, Debug, PartialEq)]
pub struct Space {
    pub data: Vec<u8>,
    pub base: usize,
    pub write_start: usize,
    pub limit: usize,
    pub domain: String,
    pub grow: bool,
    pub byteorder: ByteOrder,
}
impl Space {
    pub fn range(&self, addr: usize, n: usize, writable: bool) -> Result<Range<usize>> {
        let end = addr
            .checked_add(n)
            .ok_or_else(|| err(Code::E_BOUNDS, "address overflow"))?;
        if addr
            < if writable {
                self.write_start
            } else {
                self.base
            }
            || end > self.limit.min(self.base.saturating_add(self.data.len()))
        {
            return Err(err(Code::E_BOUNDS, "range outside address space"));
        }
        Ok(addr - self.base..end - self.base)
    }
}
#[derive(Clone, Debug, PartialEq)]
pub struct SealDomain {
    pub name: String,
    pub start: usize,
    pub end: usize,
    pub digest_offset: usize,
    pub algorithm: String,
    pub editable: bool,
}
#[derive(Clone, Debug, PartialEq)]
pub struct Image {
    pub spaces: BTreeMap<String, Space>,
    pub domains: Vec<SealDomain>,
    pub metadata: Value,
}
impl Image {
    pub fn space(&self, name: &str) -> Result<&Space> {
        self.spaces
            .get(name)
            .ok_or_else(|| err(Code::E_BOUNDS, format!("unknown address space {name}")))
    }
    pub fn read(&self, name: &str, addr: usize, n: usize) -> Result<&[u8]> {
        let s = self.space(name)?;
        Ok(&s.data[s.range(addr, n, false)?])
    }
}
impl Index<&str> for Image {
    type Output = Space;
    fn index(&self, name: &str) -> &Space {
        &self.spaces[name]
    }
}
impl IndexMut<&str> for Image {
    fn index_mut(&mut self, name: &str) -> &mut Space {
        self.spaces.get_mut(name).expect("known space")
    }
}
pub struct Media {
    pub sd_directory: &'static str,
    pub pi_name: &'static str,
    pub flash_space: &'static str,
    pub loader_len: usize,
    pub flash_address: usize,
}
/// Metadata only: querying choices must never generate or enable restricted TX.
pub struct RecipeChoice {
    pub id: String,
    pub feature: String,
    pub params: Value,
    pub title: String,
    pub summary: String,
    pub group: String,
    pub warnings: Vec<String>,
}
/// The front end must offer only operations the radio strategy has proved.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BuildMode {
    Recipes,
    StockRepack,
    Disabled(&'static str),
}
pub trait ContainerCodec: Send + Sync {
    fn name(&self) -> &str;
    fn model(&self) -> &str;
    fn build_mode(&self) -> BuildMode {
        BuildMode::Recipes
    }
    fn probe(&self, stock: &[u8]) -> bool;
    fn decode(&self, stock: &[u8]) -> Result<Image>;
    fn release(&self, stock: &[u8], image: &Image) -> Result<String>;
    fn validate_table(&self, profile: &Profile, image: Option<&Image>) -> Result<()>;
    fn generate(&self, _build: &Build, feature: &str, _params: &Value) -> Result<Recipe> {
        Err(err(Code::E_NO_TABLE, format!("no generator for {feature}")))
    }
    fn encode(&self, stock: &[u8], image: &Image) -> Result<Vec<u8>>;
    fn verify(&self, stock: &[u8], output: &[u8], image: &Image) -> Result<()>;
    fn budget(&self, stock: &[u8], output: &[u8], image: &Image) -> Result<Value>;
    fn summary(&self, output: &[u8], image: &Image) -> Result<Value>;
    fn choices(&self, _profile: &Profile) -> Result<Vec<RecipeChoice>> {
        Ok(Vec::new())
    }
    fn media(&self) -> Result<Media> {
        Err(err(Code::E_NO_TABLE, "no media export hook for this radio"))
    }
}
pub fn word(data: &[u8], off: usize) -> Result<usize> {
    let end = off
        .checked_add(4)
        .ok_or_else(|| err(Code::E_BOUNDS, "offset overflow"))?;
    let b = data
        .get(off..end)
        .ok_or_else(|| err(Code::E_BOUNDS, "truncated word"))?;
    Ok(u32::from_le_bytes(b.try_into().unwrap()) as usize)
}
