/*
 * Copyright (c) 2021 Sandeep Mistry
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef _PICO_RMII_ETHERNET_NETIF_H_
#define _PICO_RMII_ETHERNET_NETIF_H_

#include "hardware/pio.h"
#include "lwip/netif.h"

void arch_pico_init();
void arch_pico_info(struct netif *netif);

err_t netif_rmii_ethernet_init(struct netif *netif);

void netif_rmii_ethernet_poll();

void netif_rmii_ethernet_loop();

uint16_t netif_rmii_ethernet_mdio_read(uint addr, uint reg);
void netif_rmii_ethernet_mdio_write(uint addr, uint reg, uint val);

// Number of packets dropped by the RX ISR because the packet-pointer ring
// was full (the poll loop didn't drain fast enough). Exposed for diagnostics
// and so upper layers can surface drops instead of hard-faulting.
uint32_t netif_rmii_ethernet_rx_drops(void);

// MDIO comms reliability counters. _total counts every blocking
// netif_rmii_ethernet_mdio_read; _bad counts those that returned
// 0xFFFF (PHY tristated + pullup wins, indicating either genuine
// PHY-not-ready or a bit-bang state-machine loss-of-sync). The ratio
// is the diagnostic — see project_mdio_reliability_suspect.md.
uint32_t netif_rmii_ethernet_mdio_total_reads(void);
uint32_t netif_rmii_ethernet_mdio_bad_reads(void);

// MDC ISR fire count. Compare the per-second rate against the
// configured MDC frequency (currently 25 kHz). If the observed rate
// is below configured, MDC edges are being missed (other ISR latency
// or interrupt-disabled critical sections) and the bit-bang loses bits.
uint32_t netif_rmii_ethernet_mdc_isr_fires(void);

// Frames the PIO RX SM clocked in but whose FCS didn't match.
// Rapidly-climbing after a cable replug fingerprints an out-of-phase
// RX SM — cure: netif_rmii_ethernet_reset_rx_path().
uint32_t netif_rmii_ethernet_rx_crc_errors(void);

extern int phy_address;

// Reset just the TX path: stop the PIO TX state machine, abort the TX
// DMA channels, clear the FIFO, reset host-side TX ring pointers,
// reapply DMA configs, restart the SM at its program entry. Targets
// the case where a packet sent into a freshly-disturbed PHY (e.g. the
// gratuitous ARP after a cable replug) corrupts the PIO TX SM into a
// state where it stops clocking subsequent bytes out to GPIO. The PHY
// and RX path are deliberately not touched. ~5 ms cost.
void netif_rmii_ethernet_reset_tx_path(void);

// Mirror of reset_tx_path for the RX path. Required after every link
// down→up: the PIO RX SM ends up phase-shifted relative to the PHY's
// RX_DV and every subsequent frame fails FCS until reinit'd. ~50 µs.
void netif_rmii_ethernet_reset_rx_path(void);

// Hard-reset the LAN8720A by pulsing the nRST pin (active-low) for
// 50 ms, then releasing it via the on-board pullup and waiting ~150 ms
// for the PHY to come out of reset and start auto-negotiation. Used as
// the escalation step when the lighter TX-path reset + gARP/ARP-probe
// burst hasn't broken the wedge. ~200 ms total cost; PHY link will
// blip down then back up, which the driver's BSR poll will pick up.
//
// Caller must be on the lwIP/poll thread (Core 1) — this function does
// NOT touch lwIP state, but it disables / re-enables the PIO TX SM as
// part of the reset, so concurrent linkoutput calls are unsafe.
void netif_rmii_ethernet_phy_reset(void);

// Force a clean PHY link cycle via MDIO BCR.PowerDown bit, then clear
// it. This causes the PHY to drop link to the upstream switch (so the
// switch knows we're gone and re-learns us when link returns), then
// re-establish link with a fresh auto-negotiation. ~50 ms while
// powered down, ~1 s for auto-neg complete. Cheaper and less
// disruptive than netif_rmii_ethernet_phy_reset (which in practice
// makes MDIO unresponsive for several seconds on this PHY).
//
// Used by the wedge detector when rxu stays flat — the wedge is
// almost always upstream-side (switch lost our MAC entry), and a
// clean link cycle is the most reliable way to make the switch
// re-learn us.
//
// Caller must be on the lwIP/poll thread (Core 1).
void netif_rmii_ethernet_phy_link_cycle(void);
#endif
