//! Live MAC experiments, using the same BSD registers as the base driver.
use super::*;
#[derive(Clone, Copy, Debug)]
pub struct Status {
    pub link: Link,
    pub delay: Delay,
    pub phy: [u16; 4],
    pub rings: [u32; 4],
    pub rx_dma: u32,
    pub tx_dma: u32,
    pub umac: u32,
    /// Raw UniMAC MIB words, offsets 0xc00..0xd7c (before MIB_CTRL).
    pub mib: [u32; 96],
}
impl<B: Bus, D: Dma, C: Clock> Genet<'_, B, D, C> {
    pub fn diagnostic_status(&mut self) -> Result<Status, Error> {
        self.poll_link()?;
        let p = self.info.phy_addr;
        Ok(Status {
            link: self.link,
            delay: self.delay,
            phy: [
                self.mdio_read(p, mii::ANAR)?,
                self.mdio_read(p, mii::ANLPAR)?,
                self.mdio_read(p, mii::GBCR)?,
                self.mdio_read(p, mii::GBSR)?,
            ],
            rings: [
                self.r(reg::rx_ring(QUEUE) + reg::RX_PROD_INDEX),
                self.r(reg::rx_ring(QUEUE) + reg::RX_CONS_INDEX),
                self.r(reg::tx_ring(QUEUE) + reg::TX_PROD_INDEX),
                self.r(reg::tx_ring(QUEUE) + reg::TX_CONS_INDEX),
            ],
            mib: core::array::from_fn(|i| self.r(0xc00 + 4 * i)),
            rx_dma: self.r(reg::RX_DMA_CTRL),
            tx_dma: self.r(reg::TX_DMA_CTRL),
            umac: self.r(reg::UMAC_CMD),
        })
    }
    /// Pause the MAC's RX/TX while changing the clock delay; preserve the
    /// PHY, DMA rings, buffers and negotiated link.
    pub fn diagnostic_delay(&mut self, mode: Delay) {
        let cmd = self.r(reg::UMAC_CMD);
        self.w(reg::UMAC_CMD, cmd & !(bit::CMD_RXEN | bit::CMD_TXEN));
        self.set_delay(mode);
        self.w(reg::UMAC_CMD, cmd);
    }
    /// Restrict advertisements, never force the PHY's speed: 1000BASE-T
    /// requires autonegotiation. Keep pause and unrelated ANAR/GBCR bits.
    pub fn advertise_speed(&mut self, mbps: u16) -> Result<(), Error> {
        let p = self.info.phy_addr;
        let anar = self.mdio_read(p, mii::ANAR)?
            & !(mii::ANAR_10_HD | mii::ANAR_10_FD | mii::ANAR_100_HD | mii::ANAR_100_FD);
        let gbcr = self.mdio_read(p, mii::GBCR)? & !(mii::GBCR_1000_HD | mii::GBCR_1000_FD);
        self.mdio_write(
            p,
            mii::ANAR,
            anar | mii::ANAR_SELECTOR_8023
                | if mbps == 0 {
                    mii::ANAR_10_FD | mii::ANAR_100_FD
                } else if mbps == 100 {
                    mii::ANAR_100_FD
                } else {
                    0
                },
        )?;
        self.mdio_write(
            p,
            mii::GBCR,
            gbcr | if mbps == 0 || mbps == 1000 {
                mii::GBCR_1000_FD
            } else {
                0
            },
        )?;
        self.mdio_write(p, mii::BMCR, mii::BMCR_AN_ENABLE | mii::BMCR_RESTART_AN)?;
        self.link = Link::Down;
        // An operator's choice ends the automatic gigabit trial (lib.rs
        // poll_link): left running, its Negotiating state hid the link
        // this restart brings up, and a later drop would re-advertise 1000.
        self.gigabit = Gigabit::Idle;
        Ok(())
    }
}
