//! zboot's allocation-free FAT32 reader (`abi`, the companion bare-metal
//! OS's own zbootab code), and `Card`, which opens it on a `BlockDevice`. The
//! slot code finds the state file's two sectors through it, exactly as
//! zboot and boot0 do, so the records are written where they read them.
use crate::BlockDevice;
#[path = "zbootab.rs"]
pub mod abi;
use abi::Result;

pub struct Card<D>(pub D);
impl<D: BlockDevice> abi::Disk for Card<D> {
    fn sectors(&self) -> u64 {
        self.0.sectors()
    }
    fn read(&mut self, lba: u64, b: &mut [u8; 512]) -> Result<()> {
        self.0.read(lba, b).map_err(crate::Error::describe)
    }
    fn write(&mut self, lba: u64, b: &[u8; 512]) -> Result<()> {
        self.0.write(lba, b).map_err(crate::Error::describe)?;
        self.0.flush().map_err(crate::Error::describe)
    }
}
