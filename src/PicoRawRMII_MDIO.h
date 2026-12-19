#pragma once
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// Bit-banged IEEE 802.3 clause 22 MDIO master (MDC ~500 kHz).
// MDIO needs an external pull-up (1.5 kOhm on uFlexiCAT).

void rmii_mdio_init(uint8_t pin_mdc, uint8_t pin_mdio);
// Returns 0xFFFF if no PHY drives the bus (no turnaround response).
uint16_t rmii_mdio_read(uint8_t phy_addr, uint8_t reg);
void rmii_mdio_write(uint8_t phy_addr, uint8_t reg, uint16_t value);

// LAN8720A registers used during bring-up
// Bumped when the bit-bang timing changes (2 = sample before rising MDC)
#define RMII_MDIO_REV            2

#define RMII_PHY_REG_BMCR        0x00
#define RMII_PHY_REG_BMSR        0x01
#define RMII_PHY_REG_ID1         0x02
#define RMII_PHY_REG_ID2         0x03
#define RMII_PHY_REG_ANAR        0x04
#define RMII_PHY_REG_ANLPAR      0x05
#define RMII_PHY_REG_MCSR        0x11  // mode control/status (EDPWRDOWN = bit 13)
#define RMII_PHY_REG_SMR         0x12  // special modes (MODE[7:5], PHYAD[4:0])
#define RMII_PHY_REG_SECR        0x1A  // symbol error counter
#define RMII_PHY_REG_CSIR        0x1B  // control/status indications (MDIX)
#define RMII_PHY_REG_PSCSR       0x1F  // PHY special control/status (speed bits 4:2)

#define RMII_BMCR_RESET          0x8000
#define RMII_BMCR_LOOPBACK       0x4000
#define RMII_BMCR_SPEED100       0x2000
#define RMII_BMCR_ANEN           0x1000
#define RMII_BMCR_FULLDPLX       0x0100
#define RMII_BMSR_LINK           0x0004
#define RMII_BMSR_ANDONE         0x0020

#ifdef __cplusplus
}
#endif
