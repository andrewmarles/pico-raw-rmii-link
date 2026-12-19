#include "PicoRawRMII_MDIO.h"

#include "pico/stdlib.h"
#include "hardware/gpio.h"

static uint8_t g_mdc;
static uint8_t g_mdio;

// Half an MDC period. 1 us -> ~500 kHz, well under the 2.5 MHz limit.
static inline void mdc_half(void) { busy_wait_us_32(1); }

static inline void mdc_pulse(void) {
    gpio_put(g_mdc, 1);
    mdc_half();
    gpio_put(g_mdc, 0);
    mdc_half();
}

static void mdio_write_bits(uint32_t bits, int n) {
    gpio_set_dir(g_mdio, GPIO_OUT);
    for (int i = n - 1; i >= 0; i--) {
        gpio_put(g_mdio, (bits >> i) & 1u);
        mdc_half();          // setup before rising MDC
        mdc_pulse();
    }
}

static uint32_t mdio_read_bits(int n) {
    uint32_t v = 0;
    gpio_set_dir(g_mdio, GPIO_IN);
    for (int i = 0; i < n; i++) {
        // The PHY changes MDIO shortly after a rising MDC edge, and the bit it
        // puts out there is sampled at the NEXT rising edge (IEEE 802.3 22.3.4).
        // MDC has been low for a half period here, so sample now, then clock.
        // (Sampling after the rising edge reads one bit late: values come back
        // shifted left by one with a 1 from the idle line in bit 0.)
        v = (v << 1) | (gpio_get(g_mdio) ? 1u : 0u);
        gpio_put(g_mdc, 1);
        mdc_half();
        gpio_put(g_mdc, 0);
        mdc_half();
    }
    return v;
}

void rmii_mdio_init(uint8_t pin_mdc, uint8_t pin_mdio) {
    g_mdc = pin_mdc;
    g_mdio = pin_mdio;
    gpio_init(g_mdc);
    gpio_put(g_mdc, 0);
    gpio_set_dir(g_mdc, GPIO_OUT);
    gpio_init(g_mdio);
    gpio_pull_up(g_mdio);  // external pull-up is the real one
    gpio_set_dir(g_mdio, GPIO_IN);
}

static void mdio_preamble(void) {
    mdio_write_bits(0xFFFFFFFFu, 32);
}

uint16_t rmii_mdio_read(uint8_t phy_addr, uint8_t reg) {
    mdio_preamble();
    // ST=01, OP=10 (read), PHYAD, REGAD
    uint32_t hdr = (0x1u << 12) | (0x2u << 10) | ((phy_addr & 0x1Fu) << 5) | (reg & 0x1Fu);
    mdio_write_bits(hdr, 14);
    // Turnaround: release the bus; the PHY drives a 0 on the second TA bit
    uint32_t ta = mdio_read_bits(2);
    uint32_t data = mdio_read_bits(16);
    gpio_set_dir(g_mdio, GPIO_IN);
    mdc_pulse(); // idle clock
    if (ta & 1u) return 0xFFFF;
    return (uint16_t)data;
}

void rmii_mdio_write(uint8_t phy_addr, uint8_t reg, uint16_t value) {
    mdio_preamble();
    // ST=01, OP=01 (write), PHYAD, REGAD, TA=10, DATA
    uint32_t hdr = (0x1u << 12) | (0x1u << 10) | ((phy_addr & 0x1Fu) << 5) | (reg & 0x1Fu);
    mdio_write_bits(hdr, 14);
    mdio_write_bits(0x2u, 2);
    mdio_write_bits(value, 16);
    gpio_set_dir(g_mdio, GPIO_IN);
    mdc_pulse();
}
