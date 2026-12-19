#pragma once
#include <stdint.h>
#include <stdbool.h>

#include "hardware/pio.h"
#include "hardware/vreg.h"

#ifdef __cplusplus
extern "C" {
#endif

// Max Ethernet frame bytes excluding FCS (dst..payload)
#define RMII_MAX_FRAME_NOFCS 1518u

typedef void (*rmii_rx_cb_t)(const uint8_t *frame_no_fcs, uint16_t len_no_fcs);

typedef struct {
    uint32_t rx_total;
    uint32_t rx_crc_ok;
    uint32_t rx_crc_bad;
    uint32_t rx_short;
    uint32_t rx_too_long;   // valid frame larger than the caller's buffer
    uint32_t tx_total;
    uint32_t tx_dropped;
} rmii_stats_t;

// Where the 50 MHz RMII REF_CLK comes from.
typedef enum {
    RMII_REFCLK_GPOUT = 0,  // clk_gpoutN on GP21/23/24/25 (original behaviour)
    RMII_REFCLK_PIO   = 1,  // PIO state machine on any pin; needs sysclk = 200 MHz
} rmii_refclk_mode_t;

// How the RX state machine samples RXD[1:0].
typedef enum {
    RMII_RX_LEGACY      = 0, // original program, SM at 100 MHz (sysclk / 100 MHz)
    RMII_RX_OVERSAMPLED = 1, // SM at full sysclk (N = sysclk / 50 MHz, integer >= 2),
                             // sample point adjustable in 1-sysclk steps
} rmii_rx_mode_t;

typedef struct {
    PIO pio;
    uint32_t sm_rx;
    uint32_t sm_tx;
    uint8_t pin_rx_base;     // RXD0; RXD1 = +1, CRS_DV = +2
    uint8_t pin_tx_base;     // TXD0; TXD1 = +1, TX_EN = +2
    uint8_t pin_refclk;
    uint8_t pin_reset;       // PHY nRST, active low
    uint32_t sys_clock_khz;
    enum vreg_voltage vreg_voltage;
    bool init_sys_clock;
    bool init_stdio;

    // --- additions (defaults keep the original behaviour) ---
    rmii_refclk_mode_t refclk_mode;
    uint32_t sm_refclk;      // RMII_REFCLK_PIO only
    uint8_t refclk_phase;    // RMII_REFCLK_PIO only: 0..3, REF_CLK shift in sysclk steps
    rmii_rx_mode_t rx_mode;
    uint8_t rx_sample_delay; // RMII_RX_OVERSAMPLED only: sysclk cycles after SFD (0..31)
    uint32_t phy_reset_us;   // time nRST is held low with REF_CLK running (min 100 us)
    bool fast_io;            // REF_CLK 12 mA + fast slew, TXD/TX_EN 8 mA + fast slew
                             // (pad defaults are 4 mA / slow, too soft for 50 MHz)
} rmii_ethernet_config_t;

void rmii_get_default_config(rmii_ethernet_config_t *cfg);
// Returns false if the configuration cannot be honoured (e.g. clock ratios).
bool rmii_init_with_config(const rmii_ethernet_config_t *cfg);
void rmii_init(void);
void rmii_poll(void);

/**
 * Poll-style receive: copy the next good frame (without FCS) into buf.
 * Frames with a bad FCS, runts, and frames larger than maxlen are dropped
 * and counted. Returns the frame length, or 0 if nothing is pending.
 * Do not mix with rmii_poll() callbacks on the same frames.
 */
uint16_t rmii_recv_frame(uint8_t *buf, uint16_t maxlen);

/**
 * Bring-up timing knobs, usable after init (for loopback phase sweeps).
 * rmii_set_rx_sample_delay: RMII_RX_OVERSAMPLED only. Rewrites one PIO
 *   instruction; takes effect from the next frame.
 * rmii_set_refclk_phase: RMII_REFCLK_PIO only. Waits for TX to go idle, then
 *   stops REF_CLK and TX for a few cycles and restarts them in lock-step at
 *   the new phase. The PHY sees a short clock gap; check the link afterwards.
 * Both return false if the mode does not support it.
 */
bool rmii_set_rx_sample_delay(uint8_t delay);
bool rmii_set_refclk_phase(uint8_t phase);

void rmii_set_rx_callback(rmii_rx_cb_t cb);
void rmii_get_mac(uint8_t mac[6]);
void rmii_get_stats(rmii_stats_t *out);

/**
 * Send an Ethernet frame WITHOUT FCS (dst..payload).
 * Driver pads to 60B (no FCS) and appends FCS (CRC32).
 * Returns true if queued, false if invalid/dropped.
 */
bool rmii_send_frame(const uint8_t *frame_no_fcs, uint16_t len_no_fcs);

#ifdef __cplusplus
}
#endif
