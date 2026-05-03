/*
 * Copyright (c) Rob Scott, with portions copyrighted as below
 *
 * Copyright (c) 2021 Sandeep Mistry
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include <string.h>

#include "lan8720a.h"

#include "hardware/dma.h"
#include "hardware/pwm.h"
#include "hardware/clocks.h"

#include "hardware/sync.h" 

// For setting 1.8v threshold
#include "hardware/vreg.h"
#include "hardware/regs/addressmap.h"
#include "hardware/regs/pads_bank0.h"

#include "pico/stdlib.h"
#include "pico/time.h"
#include "pico/unique_id.h"

#include "lwip/etharp.h"
#include "lwip/netif.h"
#include "lwip/timeouts.h"

#include "rmii_ethernet_phy_rx.pio.h"

// Select source of RMII clk: tx PIO program or LAN8720a module
// Edit rmii_ethernet_phy_rx.pio undefine/define the variable below
#ifdef GENERATE_RMII_CLK
#include "rmii_ethernet_phy_tx.pio.h"
#else
#include "rmii_ethernet_phy_tx_ext.pio.h"
#endif

#include "rmii_ethernet/netif.h"

// Uncomment to enable setting I/O thresholds to 1.8v
#define EN_1V8

// Select PIO to use for Ethernet
#define PICO_RMII_ETHERNET_PIO        pio0

// Uncomment to set MAC address
//#define PICO_RMII_ETHERNET_MAC_ADDR   {0xb8, 0x27, 0xeb, 0xde, 0xad, 0x00}

// Should be able to double buffer at least two full Ethernet frames
#define RX_BUF_SIZE_POW 12
#define RX_BUF_SIZE (1 << RX_BUF_SIZE_POW)
#define RX_BUF_MASK (RX_BUF_SIZE - 1)

// Make an aligned RX ring buffer
// Alignment allows the DMA engine to use wrapped addressing
static volatile uint8_t rx_ring[RX_BUF_SIZE] __attribute__((aligned (RX_BUF_SIZE)));

// Pointers to packets in the RX ring
// Needs to be large enough to hold the expected number of packets
// received while processing a max sized packet 
// The default assumption is that the receive buffer will contain
// 64 byte packets so we can just divide buffer size by 64 (i.e. 2^6)
#define RX_NUM_PTR_POW (RX_BUF_SIZE_POW - 6)
#define RX_NUM_PTR (1 << RX_NUM_PTR_POW)
#define RX_NUM_MASK (RX_NUM_PTR - 1)

typedef struct {
  uint16_t pkt_addr;  // Ring buffer address of packet
  uint16_t pkt_len;   // Length of packet in bytes
} pkt_ptr_t;


// Written by ISR, read by packet processing routine
static volatile pkt_ptr_t rx_pkt_ptr[RX_NUM_PTR];
static volatile uint32_t rx_curr_pkt_ptr = 0;

// Start of current packet. Used only by ISR
static uint32_t rx_addr = 0;

// Used by ethernet_poll()
static uint32_t rx_prev_pkt_ptr = 0;

// Number of packets dropped by the RX ISR because the packet-pointer ring
// was full (poll loop hasn't drained quickly enough). Diagnostic counter
// surfaced via netif_rmii_ethernet_rx_drops().
static volatile uint32_t rx_drop_count = 0;

uint32_t netif_rmii_ethernet_rx_drops(void) {
    return rx_drop_count;
}

// Pure-diagnostic counters for "did packet X reach this layer?". No
// behavioural change. Used to disambiguate where a TCP reconnect SYN
// gets lost on cable cycle: rx_frames climbs only if the rmii driver
// handed something up to lwIP; tx_attempts climbs only if lwIP called
// our linkoutput (i.e. lwIP wanted to send a SYN-ACK reply).
volatile uint32_t g_rmii_rx_frames    = 0;
volatile uint32_t g_rmii_tx_attempts  = 0;

// Finer-grained RX classification. Post-cable-cycle on Fritz!Box, the
// existing counters showed: rx_frames climbing (broadcasts), acpt
// frozen, and ALL lwIP drop counters flat. That means SYNs aren't
// being dropped by IP/TCP layers — they aren't reaching them. These
// counters split the picture:
//   rx_to_us  — frame's dest MAC matches our hwaddr (i.e. switch is
//               forwarding unicast to our port). If this stays flat
//               while broadcasts climb, the switch's MAC table doesn't
//               know us — gARP didn't take, or PHY isn't actually
//               linked despite BSR claiming it is.
//   rx_tcp_syn — TCP SYN to us specifically. If this climbs but acpt
//                doesn't, lwIP is dropping SYNs without crediting any
//                of its standard drop counters (likely netif state).
volatile uint32_t g_rmii_rx_to_us     = 0;
volatile uint32_t g_rmii_rx_tcp_syn   = 0;

// Frames the PIO RX SM clocked in but whose FCS didn't match. Climbs
// rapidly when the RX SM is out of phase with the PHY's RX_DV.
volatile uint32_t g_rmii_rx_crc_errors = 0;

// Max Ethernet frame size is:
// mac src + mac dst + type + payload + crc
//    6         6        2      1500     4 = 1518
//
// For full overlap, need to hold at least two full 1518 byte Ethernet frames
// Specify size in bytes, so 4096 is 2^12
#define TX_BUF_SIZE_POW 12
#define TX_BUF_SIZE (1 << TX_BUF_SIZE_POW)
#define TX_BUF_MASK (TX_BUF_SIZE - 1)

// Make an aligned TX ring buffer
// Alignment allows the DMA engine to use wrapped addressing
static volatile uint8_t tx_ring[TX_BUF_SIZE] __attribute__((aligned (TX_BUF_SIZE)));

// Pointers to length of the packets in the TX ring
// Should be enough to hold the maximum number of minimum sized packets
// i.e. 4096/64 = 64 * 4 bytes, or 2^(6 + 2)
#define TX_NUM_PTR_POW (TX_BUF_SIZE_POW - 6)
#define TX_NUM_PTR (1 << TX_NUM_PTR_POW)
#define TX_NUM_MASK (TX_NUM_PTR - 1)
// Above, in bytes
#define TX_NUM_PTR_POW_BYTES (TX_NUM_PTR_POW + 2)

// Holds transmit packet length
// Must be aligned to be used as a ring buffer
static volatile uint32_t tx_pkt_ptr[TX_NUM_PTR] __attribute__((aligned (TX_NUM_PTR)));

// Tx ring buffer management - used by ethernet output routine
volatile uint32_t tx_addr = 0;
volatile uint32_t tx_curr_pkt_ptr = 0;

static struct netif *rmii_eth_netif;

static uint rx_sm_offset;
static uint tx_sm_offset;

static int rx_dma_chan;
static int rx_chain_chan;
static int tx_dma_chan;
static int tx_chain_chan;

static dma_channel_config rx_dma_channel_config;
static dma_channel_config rx_chain_channel_config;
static dma_channel_config tx_dma_channel_config;
static dma_channel_config tx_chain_channel_config;

static int pbuf_chan;
static dma_channel_config pbuf_rx_channel_config;
static dma_channel_config pbuf_tx_channel_config;
static dma_channel_config pbuf_tx_no_inc_channel_config;

// Reload the RX DMA engine with this value
uint32_t rx_ctl_reload;

// LAN8720 PHY address
int phy_address = 0xffff;

// Right shift CRC check value, complemented
// See https://en.wikipedia.org/wiki/Ethernet_frame#Frame_check_sequence
static const uint32_t crc_check_value = 0xdebb20e3;

// Select one of the two CRC calculation methods below
// Enable using the DMA sniffer for CRC calculations
#define USE_DMA_CRC

// Enable using the CPU for CRC calculations
//#define USE_CPU_CRC

#ifdef USE_CPU_CRC
static uint32_t crc32Lookup[256] =
{ 0x00000000,0x77073096,0xEE0E612C,0x990951BA,0x076DC419,0x706AF48F,0xE963A535,0x9E6495A3,
  0x0EDB8832,0x79DCB8A4,0xE0D5E91E,0x97D2D988,0x09B64C2B,0x7EB17CBD,0xE7B82D07,0x90BF1D91,
  0x1DB71064,0x6AB020F2,0xF3B97148,0x84BE41DE,0x1ADAD47D,0x6DDDE4EB,0xF4D4B551,0x83D385C7,
  0x136C9856,0x646BA8C0,0xFD62F97A,0x8A65C9EC,0x14015C4F,0x63066CD9,0xFA0F3D63,0x8D080DF5,
  0x3B6E20C8,0x4C69105E,0xD56041E4,0xA2677172,0x3C03E4D1,0x4B04D447,0xD20D85FD,0xA50AB56B,
  0x35B5A8FA,0x42B2986C,0xDBBBC9D6,0xACBCF940,0x32D86CE3,0x45DF5C75,0xDCD60DCF,0xABD13D59,
  0x26D930AC,0x51DE003A,0xC8D75180,0xBFD06116,0x21B4F4B5,0x56B3C423,0xCFBA9599,0xB8BDA50F,
  0x2802B89E,0x5F058808,0xC60CD9B2,0xB10BE924,0x2F6F7C87,0x58684C11,0xC1611DAB,0xB6662D3D,
  0x76DC4190,0x01DB7106,0x98D220BC,0xEFD5102A,0x71B18589,0x06B6B51F,0x9FBFE4A5,0xE8B8D433,
  0x7807C9A2,0x0F00F934,0x9609A88E,0xE10E9818,0x7F6A0DBB,0x086D3D2D,0x91646C97,0xE6635C01,
  0x6B6B51F4,0x1C6C6162,0x856530D8,0xF262004E,0x6C0695ED,0x1B01A57B,0x8208F4C1,0xF50FC457,
  0x65B0D9C6,0x12B7E950,0x8BBEB8EA,0xFCB9887C,0x62DD1DDF,0x15DA2D49,0x8CD37CF3,0xFBD44C65,
  0x4DB26158,0x3AB551CE,0xA3BC0074,0xD4BB30E2,0x4ADFA541,0x3DD895D7,0xA4D1C46D,0xD3D6F4FB,
  0x4369E96A,0x346ED9FC,0xAD678846,0xDA60B8D0,0x44042D73,0x33031DE5,0xAA0A4C5F,0xDD0D7CC9,
  0x5005713C,0x270241AA,0xBE0B1010,0xC90C2086,0x5768B525,0x206F85B3,0xB966D409,0xCE61E49F,
  0x5EDEF90E,0x29D9C998,0xB0D09822,0xC7D7A8B4,0x59B33D17,0x2EB40D81,0xB7BD5C3B,0xC0BA6CAD,
  0xEDB88320,0x9ABFB3B6,0x03B6E20C,0x74B1D29A,0xEAD54739,0x9DD277AF,0x04DB2615,0x73DC1683,
  0xE3630B12,0x94643B84,0x0D6D6A3E,0x7A6A5AA8,0xE40ECF0B,0x9309FF9D,0x0A00AE27,0x7D079EB1,
  0xF00F9344,0x8708A3D2,0x1E01F268,0x6906C2FE,0xF762575D,0x806567CB,0x196C3671,0x6E6B06E7,
  0xFED41B76,0x89D32BE0,0x10DA7A5A,0x67DD4ACC,0xF9B9DF6F,0x8EBEEFF9,0x17B7BE43,0x60B08ED5,
  0xD6D6A3E8,0xA1D1937E,0x38D8C2C4,0x4FDFF252,0xD1BB67F1,0xA6BC5767,0x3FB506DD,0x48B2364B,
  0xD80D2BDA,0xAF0A1B4C,0x36034AF6,0x41047A60,0xDF60EFC3,0xA867DF55,0x316E8EEF,0x4669BE79,
  0xCB61B38C,0xBC66831A,0x256FD2A0,0x5268E236,0xCC0C7795,0xBB0B4703,0x220216B9,0x5505262F,
  0xC5BA3BBE,0xB2BD0B28,0x2BB45A92,0x5CB36A04,0xC2D7FFA7,0xB5D0CF31,0x2CD99E8B,0x5BDEAE1D,
  0x9B64C2B0,0xEC63F226,0x756AA39C,0x026D930A,0x9C0906A9,0xEB0E363F,0x72076785,0x05005713,
  0x95BF4A82,0xE2B87A14,0x7BB12BAE,0x0CB61B38,0x92D28E9B,0xE5D5BE0D,0x7CDCEFB7,0x0BDBDF21,
  0x86D3D2D4,0xF1D4E242,0x68DDB3F8,0x1FDA836E,0x81BE16CD,0xF6B9265B,0x6FB077E1,0x18B74777,
  0x88085AE6,0xFF0F6A70,0x66063BCA,0x11010B5C,0x8F659EFF,0xF862AE69,0x616BFFD3,0x166CCF45,
  0xA00AE278,0xD70DD2EE,0x4E048354,0x3903B3C2,0xA7672661,0xD06016F7,0x4969474D,0x3E6E77DB,
  0xAED16A4A,0xD9D65ADC,0x40DF0B66,0x37D83BF0,0xA9BCAE53,0xDEBB9EC5,0x47B2CF7F,0x30B5FFE9,
  0xBDBDF21C,0xCABAC28A,0x53B39330,0x24B4A3A6,0xBAD03605,0xCDD70693,0x54DE5729,0x23D967BF,
  0xB3667A2E,0xC4614AB8,0x5D681B02,0x2A6F2B94,0xB40BBE37,0xC30C8EA1,0x5A05DF1B,0x2D02EF8D
};
#endif

uint32_t count = 10;

// Fetch data from ring buffer, calculate CRC, write data to destination pbuf
// Return length (valid) or zero (invalid CRC)
static uint __not_in_flash_func(ethernet_frame_to_pbuf)
     (volatile uint8_t *data, 
      struct pbuf *buf,
      int len, int addr) {
  
  uint crc = 0xffffffff;  /* Initial value. */
  uint index = 0;
  uint inverted_crc;
  struct pbuf *p;
  size_t buf_copy_len;
  size_t total_copy_len = len;
  uint32_t i, j;
  uint8_t curr_data;
  uint32_t lsb;
  uint32_t offset;
  uint8_t *wr_ptr;

#ifdef USE_DMA_CRC    
  dma_channel_wait_for_finish_blocking(pbuf_chan);
  dma_hw->sniff_data = 0xffffffff;
#endif

  // This is from LWIP's pbuf.c, pbuf_take(...) routine
  for (p = buf; total_copy_len != 0; p = p->next) {
    wr_ptr = (uint8_t *)p->payload;

    buf_copy_len = total_copy_len;
    if (buf_copy_len > p->len) {
      /* this pbuf cannot hold all remaining data */
      buf_copy_len = p->len;
    }

#ifdef USE_DMA_CRC
    // Setup DMA to copy this portion of the pbuf
    dma_channel_wait_for_finish_blocking(pbuf_chan);
    dma_channel_hw_addr(pbuf_chan)->read_addr = (uint32_t)&(data[addr]);
    dma_channel_hw_addr(pbuf_chan)->write_addr = (uint32_t)(wr_ptr);
    dma_channel_hw_addr(pbuf_chan)->transfer_count = buf_copy_len;

    // Fire it off
    dma_channel_set_config(pbuf_chan, &pbuf_rx_channel_config, true);

    addr = (addr + buf_copy_len) & RX_BUF_MASK;
    total_copy_len -= buf_copy_len;
#endif

#ifdef USE_CPU_CRC
    // Calculate CRC over payload
    for (i = 0; i < buf_copy_len; i++) {
      // Get data from ring buffer
      curr_data = data[addr];

      // Wrap address around ring buffer
      addr = (addr + 1) & RX_BUF_MASK;

      // Save data
      *wr_ptr++ = curr_data;

      // Include packet CRC (i.e. last 4 bytes) in CRC calculation
      if (total_copy_len > 0) {
	// Calculate CRC
	offset = (crc & 0xff) ^ curr_data;
	crc = (crc >> 8) ^ crc32Lookup[offset];
      }

      total_copy_len--;
    }
#endif
  }

#ifdef USE_DMA_CRC
  dma_channel_wait_for_finish_blocking(pbuf_chan);
  crc = dma_hw->sniff_data;
#endif

  // Compare CRC against check value
  if (crc != crc_check_value) len = 0;

  return len;
}

// Copy packet data to ring buffer, adding pkt len, and CRC, for transmission
// Assumes space availability check done before calling this function
// Returns final length, including pkt len and CRC
static uint __not_in_flash_func(ethernet_frame_copy_ring_pbuf)
     (volatile uint8_t *data, 
      struct pbuf *p,
      int addr) {
  uint crc = 0xffffffff;  /* Initial value. */
  uint inverted_crc;
  uint8_t buf_dat;
  uint32_t tot_len = 0;
  int j;
  int i;
  uint32_t lsb;
  uint8_t offset;

#ifdef USE_DMA_CRC    
  // Make sure we've finished previous transaction
  dma_channel_wait_for_finish_blocking(pbuf_chan);
  dma_hw->sniff_data = 0xffffffff;
#endif

  // Add length parameter space to start of buffer
  uint32_t p_addr = addr;
  addr = (addr + 2) & TX_BUF_MASK;

  // Get the payload from lwip, generating CRC along the way
  for (struct pbuf *q = p; q != NULL; q = q->next) {
#ifdef USE_DMA_CRC
    // Setup DMA to copy this portion of the pbuf
    dma_channel_wait_for_finish_blocking(pbuf_chan);
    dma_channel_hw_addr(pbuf_chan)->read_addr = (uint32_t)(q->payload);
    dma_channel_hw_addr(pbuf_chan)->write_addr = (uint32_t)(&data[addr]);
    dma_channel_hw_addr(pbuf_chan)->transfer_count = q->len;
    dma_channel_set_config(pbuf_chan, &pbuf_tx_channel_config, true);

    // Wrap address around ring buffer
    addr = (addr + q->len) & TX_BUF_MASK;
    tot_len += q->len;
#endif

#ifdef USE_CPU_CRC
    for (j = 0; j < q->len; j++) {
      buf_dat = *(uint8_t *)(q->payload++);
      data[addr] = buf_dat;
      tot_len++;

      // Wrap address around ring buffer
      addr = (addr + 1) & TX_BUF_MASK;

      // Accumulate CRC
      offset = (crc & 0xff) ^ buf_dat;
      crc = (crc >> 8) ^ crc32Lookup[offset];
    }
#endif
  }    

#ifdef USE_CPU_CRC
  // Make sure we have enough bytes to meet minimum packet size, minus CRC
  while (tot_len < 60) {
    buf_dat = 0; // padding byte
    data[addr] = buf_dat;
    tot_len++;

    // Wrap address around ring buffer
    addr = (addr + 1) & TX_BUF_MASK;

    // Accumulate CRC
    offset = (crc & 0xff) ^ buf_dat;
    crc = (crc >> 8) ^ crc32Lookup[offset];
  }
#endif

#ifdef USE_DMA_CRC
  // Make sure we have enough bytes to meet minimum packet size, minus CRC
  // Note that we push the fill bytes through the DMA engine in order
  // to include them in the DMA sniffer CRC calculation
  if (tot_len < 60) {
    uint32_t zero = 0;
    uint32_t remainder = 60 - tot_len;

    dma_channel_wait_for_finish_blocking(pbuf_chan);
    dma_channel_hw_addr(pbuf_chan)->read_addr = (uint32_t)(&zero);
    dma_channel_hw_addr(pbuf_chan)->transfer_count = remainder;

    // Fire off buffer fill
    dma_channel_set_config(pbuf_chan, &pbuf_tx_no_inc_channel_config, true);

    // Wrap address around ring buffer
    addr = (addr + remainder) & TX_BUF_MASK;
    tot_len += remainder;
  }

  // Wait for transfer to complete, and save final CRC
  dma_channel_wait_for_finish_blocking(pbuf_chan);
  crc = dma_hw->sniff_data;
#endif

  // Insert CRC into packet
  inverted_crc = ~crc;

  for (int i = 0; i < 4; i++) {
    data[addr] = inverted_crc >> (i * 8);
    // Wrap address around ring buffer
    addr = (addr + 1) & TX_BUF_MASK;
  }

  // Add CRC len
  tot_len += 4;

  // Compute packet length dibits - 1 for PIO transmit loop
  uint16_t pkt_len = (tot_len * 4) - 1;

  // Save packet length for PIO transmit at start of packet
  data[p_addr] = pkt_len;
  p_addr = (p_addr + 1) & TX_BUF_MASK;
  data[p_addr] = pkt_len >> 8;

  // Add parameter len to buffer occupancy
  tot_len += 2;

  return tot_len;
}


// MDIO state machine definitions
enum md_states {
  MD_IDLE, MD_START, MD_PREAMB, MD_SOF, MD_OPCODE,
  MD_PHY_ADDR, MD_REG_ADDR, MD_TURN, MD_DATA
};

// Read or write flag. Read or write during MD_DATA state, else write
enum md_pin_states {
  MD_READ, MD_WRITE
};

// Read/write MDIO on MDC falling edge
static uint32_t md_clocks;               // Number of clocks for this state
static uint32_t md_data;                 // Data to send to MDIO pin
static enum md_states md_state;          // Current state
static enum md_pin_states md_pin_state;  // Current input/output MDIO pin state

// Parameters for read/write routines to pass to ISR
static uint32_t md_phy_addr;             // Phy to read or write
static uint32_t md_reg_addr;             // Register to read or write
static enum md_pin_states md_rd_wr;      // Read or write
static uint16_t md_rd_data;              // Data from MDIO pin during data state
static uint32_t md_wr_data;              // Data to MDIO during data state
// Set by ISR, read by non-ISR
volatile static uint32_t md_rd_return;   // Data from data state stored here
volatile static uint32_t md_last_addr;   // Address of last register read
volatile static uint32_t md_sm_busy = 0; // Set by caller, cleared by MD_IDLE

static void md_sm(void);

#ifdef MD_STATE_DEBUG
static void state_alpha(enum md_pin_states state) {
  switch (state) {
  case MD_IDLE:     printf("MD_IDLE    "); break;
  case MD_START:    printf("MD_START   "); break;
  case MD_PREAMB:   printf("MD_PREAMB  "); break; 
  case MD_SOF:      printf("MD_SOF     "); break;
  case MD_OPCODE:   printf("MD_OPCODE  "); break;
  case MD_PHY_ADDR: printf("MD_PHY_ADDR"); break;
  case MD_REG_ADDR: printf("MD_REG_ADDR"); break;
  case MD_TURN:     printf("MD_TURN    "); break;
  case MD_DATA:     printf("MD_DATA    "); break;
  };
}
#endif

// Interrupt service routine, called on falling edge of MD clock
// Pushes command bits during non MD_DATA states, read/writes during.
// Note: MSB data is sent first
static void netif_rmii_ethernet_mdc_falling() {
  uint32_t bit;
  // Diagnostic: count ISR fires. MDC runs at the configured PWM
  // frequency (25 kHz currently → ~25,000/s expected). If observed
  // rate is lower than expected, some other ISR or a critical section
  // with interrupts disabled is preempting MDC and we're losing edges.
  extern volatile uint32_t g_mdc_isr_fires;
  g_mdc_isr_fires++;

#ifdef MD_STATE_DEBUG
  state_alpha(md_state);
  printf(" Istate/clk/entry/exit pin/rd: %d %d %d ", md_state, md_clocks,
	 gpio_get(PICO_RMII_ETHERNET_MDIO_PIN));
#endif

  // Set pin direction for all states before read/writing data
  if (md_pin_state == MD_READ) {
    gpio_set_dir(PICO_RMII_ETHERNET_MDIO_PIN, GPIO_IN);
  } else {
    gpio_set_dir(PICO_RMII_ETHERNET_MDIO_PIN, GPIO_OUT);
  }

  // Accumulate data during data read state
  if ((md_state == MD_DATA) && (md_pin_state == MD_READ)) {
    // Get bit, put into read data
    bit = gpio_get(PICO_RMII_ETHERNET_MDIO_PIN);
    md_rd_data = (md_rd_data << 1) | bit;
  } else {
    // Otherwise, get MSB from write data, send to chip
    bit = (md_data & (1 << (md_clocks - 1))) ? 1 : 0;
    gpio_put(PICO_RMII_ETHERNET_MDIO_PIN, bit);
  }

  // Bump clocks for this state
  md_clocks--;

  // If done with this set of clocks, do state transistion
  if (md_clocks == 0) {
    // Actions to be done at last clock of a given MD_STATE
    if (md_state == MD_DATA) {
      if (md_pin_state == MD_READ) {
	// Save read register address
	md_last_addr = md_reg_addr;
	// Save data
	md_rd_return = md_rd_data;
      } else {
      // If we did a write to the saved address, invalidate it
	if (md_reg_addr == md_last_addr) {
	  md_reg_addr = -1;
	}
      }
      // Signal SM done
      md_sm_busy = 0;
#ifdef MD_STATE_DEBUG
      printf("md_rd_return: rd/wr data: %d %04x\n", md_rd_wr, md_rd_return);
#endif
    }

    if (md_state == MD_IDLE) {
      // No more edges
      gpio_set_irq_enabled_with_callback(PICO_RMII_ETHERNET_MDC_PIN, 
					 GPIO_IRQ_EDGE_FALL, false, 
					 netif_rmii_ethernet_mdc_falling);
    } 

    // Get next state
    md_sm();
  }
}

// Walk through MD states after each set of falling edge events
static void md_sm() {

  switch(md_state) {
    // If idle, stay there
  case MD_IDLE:
    md_state = MD_IDLE;
    md_data = 1;
    md_clocks = 1;
    md_pin_state = MD_WRITE;
    break;

    // Start up SM, first do preamble
    // Enable falling edge ISR
  case MD_START:
    md_state = MD_PREAMB;
    md_data = 0xffffffff;
    md_clocks = 32;
    md_pin_state = MD_WRITE;
    gpio_set_irq_enabled_with_callback(PICO_RMII_ETHERNET_MDC_PIN, 
				       GPIO_IRQ_EDGE_FALL, true, 
				       netif_rmii_ethernet_mdc_falling);
    break;

    // Done with preamble, start SOF
  case MD_PREAMB:
    md_state = MD_SOF;
    md_data = 0b01;
    md_clocks = 2;
    md_pin_state = MD_WRITE;
    break;

    // Done with SOF, start opcode
  case MD_SOF:
    md_state = MD_OPCODE;
    md_data = (md_rd_wr == MD_READ) ? 0b10: 0b01;
    md_clocks = 2;
    md_pin_state = MD_WRITE;
    break;

    // Done with OPCODE, start phy address
  case MD_OPCODE:
    md_state = MD_PHY_ADDR;
    md_data = md_phy_addr;
    md_clocks = 5;
    md_pin_state = MD_WRITE;
    break;

    // Done with phy address, start reg address
  case MD_PHY_ADDR:
    md_state = MD_REG_ADDR;
    md_data = md_reg_addr;
    md_clocks = 5;
    md_pin_state = MD_WRITE;
    break;

    // Done with reg address, start data phase turn around
  case MD_REG_ADDR:
    md_state = MD_TURN;
    md_data = 0b00;
    md_clocks = 2;
    md_pin_state = md_rd_wr;
    break;

    // Done with data phase turn around, start data phase
  case MD_TURN:
    md_state = MD_DATA;
    md_data = md_wr_data;
    md_clocks = 16;
    md_pin_state = md_rd_wr;
    break;

    // Done with data phase, start idle
  case MD_DATA:
    md_state = MD_IDLE;
    md_data = 0;
    md_clocks = 1;
    md_pin_state = MD_WRITE;

    break;
  }

}

// Start MDIO state machine if idle, otherwise wait
int md_sm_start(uint addr, uint reg, uint val, 
		enum md_pin_states rd_wr, uint blk) {

  // If busy and non-blocking, return with not started flag
  if ((md_sm_busy == 1) && (blk == 0)) return -1;
  
  // else wait until not busy
  while (md_sm_busy == 1) {
    tight_loop_contents();
  }

  // Start sm
  // Set busy to lock SM
  md_sm_busy = 1;

  // Set up parameters for ISR
  md_phy_addr = addr;
  md_reg_addr = reg;
  md_wr_data = val;
  md_rd_wr = rd_wr;
  md_state = MD_START;
  md_last_addr = -1;

  // Kick off state machine
  md_sm();

  // If blocking , wait until not busy
  if (blk) {
    while (md_sm_busy == 1) {
      tight_loop_contents();
    }
  }    

  // Signal SM successfully started
  return 0; 
}  
  

// Non-blocking MDIO read, return either previous value read or -1
uint32_t netif_rmii_ethernet_mdio_read_nb(uint addr, uint reg) {
  uint32_t ret_val;

  // See if we've read this location previously
  if (reg == md_last_addr) {
    ret_val = md_rd_return;
  } else {
    ret_val = -1;
  }

  // Start mdio to update read data for next time
  md_sm_start(addr, reg, 0, MD_READ, 0);

  // Diagnostic: count valid responses (NOT the -1 "first call, no
  // previous value yet" sentinel) and the 0xFFFF bad-read pattern.
  // Forward-declared in main.c's [min] heartbeat / diag.c.
  extern volatile uint32_t g_mdio_total_reads;
  extern volatile uint32_t g_mdio_bad_reads;
  if (ret_val != (uint32_t)-1) {
    g_mdio_total_reads++;
    if ((ret_val & 0xFFFF) == 0xFFFF) g_mdio_bad_reads++;
  }
  return ret_val;
}


// Diagnostic counters for MDIO comms reliability. We've observed
// BSR=0xFFFF reads in unrelated contexts (post-PHY-soft-reset,
// post-long-PowerDown, occasionally during normal poll). 0xFFFF is
// the "PHY tristated MDIO + pullup wins" pattern — it can mean either
// a genuine PHY-not-ready state OR our bit-bang state machine lost
// sync. The bad/total ratio over a steady 60 s baseline tells us
// which: low ratio → genuine PHY; high ratio → our bit-bang is
// flaky and recovery primitives that depend on BSR observations are
// built on sand.
volatile uint32_t g_mdio_total_reads = 0;
volatile uint32_t g_mdio_bad_reads   = 0;
// MDC ISR fires — bumped every netif_rmii_ethernet_mdc_falling. At
// MDC = 25 kHz this should fire 25,000/s. If actual rate is lower,
// some other ISR (PIO TX EOF, etc.) or a save_and_disable_interrupts
// section is eating MDC edges, which loses bits in the bit-bang
// transaction → 0xFFFF reads.
volatile uint32_t g_mdc_isr_fires    = 0;
uint32_t netif_rmii_ethernet_mdio_total_reads(void) { return g_mdio_total_reads; }
uint32_t netif_rmii_ethernet_mdio_bad_reads(void)   { return g_mdio_bad_reads; }
uint32_t netif_rmii_ethernet_mdc_isr_fires(void)    { return g_mdc_isr_fires; }
uint32_t netif_rmii_ethernet_rx_crc_errors(void)    { return g_rmii_rx_crc_errors; }

// Blocking MDIO read
uint16_t netif_rmii_ethernet_mdio_read(uint addr, uint reg) {

  // Kick off state machine, wait for end
  md_sm_start(addr, reg, 0, MD_READ, 1);

  // Lower bits of response contain register data
  uint16_t v = (uint16_t)md_rd_return;
  g_mdio_total_reads++;
  if (v == 0xFFFF) g_mdio_bad_reads++;
  return v;
}

// Non-blocking MDIO write
void netif_rmii_ethernet_mdio_write_nb(uint addr, uint reg, uint val) {

  // Start mdio, might not actually write if it's busy
  md_sm_start(addr, reg, val, MD_WRITE, 0);

}

// Blocking MDIO write
void netif_rmii_ethernet_mdio_write(uint addr, uint reg, uint val) {
  
  // Start mdio, wait until write completes
  md_sm_start(addr, reg, val, MD_WRITE, 1);

}

uint32_t max_cmd = 5;

// Forward decl for the diagnostic counter (defined further up but
// referenced here, before its definition in source order).
extern volatile uint32_t g_rmii_tx_attempts;

// Get packet from pbuf, add CRC, put in DMA buffer for transmit
static err_t netif_rmii_ethernet_output(struct netif *netif, struct pbuf *p) {
  uint32_t curr_cmd;
  uint32_t tx_next_pkt_ptr;

  // Pure-diagnostic. Bumped at the entry — proves lwIP reached the
  // driver. Anything below that fails would be a deeper-layer wedge.
  g_rmii_tx_attempts++;

  // Test to see if there's space in the buffer for the packet
  // Pbuf length does not include CRC bytes, nor pkt length bytes
  uint32_t plen = p->tot_len + 4 + 2;

  // Nor does it pad to minimum Ethernet frame size + pkt length bytes
  if (plen < 66) plen = 66;

  // Make Tx read addr into ring buffer index
  uint32_t curr_rd = (dma_hw->ch[tx_dma_chan].read_addr) & TX_BUF_MASK;
      
  // Get current ring buffer write address index
  uint32_t curr_wr = tx_addr;

  // Calculate free space available
  uint32_t tx_buf_wrap = (curr_rd ^ curr_wr) & TX_BUF_MASK;
  uint32_t tx_free = (TX_BUF_SIZE -
		      (tx_buf_wrap ? ((curr_rd - curr_wr) & TX_BUF_MASK) :
		       (curr_wr - curr_rd)));

  // Wait for space in buffer
  while (plen > tx_free) {
    sleep_us(10);
    curr_rd = (dma_hw->ch[tx_dma_chan].read_addr) & TX_BUF_MASK;
    tx_buf_wrap = (curr_rd ^ curr_wr) & TX_BUF_MASK;
    tx_free = (TX_BUF_SIZE -
	       (tx_buf_wrap ? ((curr_rd - curr_wr) & TX_BUF_MASK) :
		(curr_wr - curr_rd)));
  }

  // Push frame into ring buffer
  uint32_t len = ethernet_frame_copy_ring_pbuf(tx_ring, p, tx_addr);

  // Bump frame ring buffer addr
  tx_addr = (tx_addr + len) & TX_BUF_MASK;

#ifdef CMD_PKT_DEBUG
  // Get current cmd read and cmd write pointers
  curr_cmd = ((dma_hw->ch[tx_chain_chan].read_addr) >> 2) & TX_NUM_MASK;
  tx_next_pkt_ptr = (tx_curr_pkt_ptr + 1) & TX_NUM_MASK;

  // Compute number of items in command buffer, including EOC
  tx_buf_wrap = (tx_next_pkt_ptr ^ curr_cmd) & TX_NUM_MASK;
  tx_free = (tx_buf_wrap ? ((tx_next_pkt_ptr - curr_cmd) & TX_NUM_MASK) :
	     (tx_next_pkt_ptr - curr_cmd));

  if (tx_free > max_cmd) {
    printf("%d ", tx_free);
    max_cmd = tx_free;
  }
#endif

  // Insert new packet into command list, saving DMA status before/after
  // Generate next packet pointer for EOC (cmd write)
  tx_next_pkt_ptr = (tx_curr_pkt_ptr + 1) & TX_NUM_MASK;

  // Put end of commands (EOC) into command ring, after new command
  tx_pkt_ptr[tx_next_pkt_ptr] = 0;

  // Write new command into cmd ring buffer, with interrupts disabled
  uint32_t irq_save = save_and_disable_interrupts();
  uint32_t before_stat = dma_channel_is_busy(tx_dma_chan);
  tx_pkt_ptr[tx_curr_pkt_ptr] = len;
  uint32_t after_stat = dma_channel_is_busy(tx_dma_chan);

  // Sample busy again if we were busy before and not now
  // This catches the packet DMA idle between chained DMAs case
  if (before_stat && !after_stat) {
    sleep_us(1);
    after_stat = dma_channel_is_busy(tx_dma_chan);
  }
  restore_interrupts(irq_save);

  // Check to see if new command will be executed
  // Case 1: DMA busy before/busy after -> yes, nothing needs to be done
  // Case 2: DMA not busy before/not busy after -> no, start cmd queue DMA
  // Case 3: DMA busy before/not busy after -> no, start cmd queue DMA
  // Case 4: DMA not busy before/busy after -> yes, nothing needs to be done

  // Handle case 3
  // Occurs if we hit the idle time between chained DMAs
  // In this case, the DMA should start up when the chain is completed
  // Hopefully, this will mitigated by the double sampling done above
  if (before_stat && !after_stat) {
    sleep_us(1);
    // Start cmds, only if it really is idle (not likely)
    if (!dma_channel_is_busy(tx_dma_chan)) {
      dma_channel_hw_addr(tx_chain_chan)->al3_read_addr_trig =
	  (uint32_t)&(tx_pkt_ptr[tx_curr_pkt_ptr]);
    }
  }
  
  // Handle case 2
  // Startup when really idle
  if (!before_stat && !after_stat) {
    dma_channel_hw_addr(tx_chain_chan)->al3_read_addr_trig =
      (uint32_t)&(tx_pkt_ptr[tx_curr_pkt_ptr]);
  }

  // Bump command ring buffer address
  tx_curr_pkt_ptr = tx_next_pkt_ptr;

  return ERR_OK;
}

// Do end of received packet processing
// Time critical - must be in SRAM, otherwise we get CRC errors
static void __not_in_flash_func(netif_rmii_ethernet_eof_isr)() {
  uint32_t prev_rx_addr;
  uint32_t rx_packet_byte_count;

  // Save old write address (aka start of current packet)
  prev_rx_addr = rx_addr;

  // Save new write address (aka start of next packet)
  rx_addr = (uint32_t)dma_hw->ch[rx_dma_chan].write_addr-(uint32_t)&rx_ring[0];

  // Do wrapped length calc
  if (rx_addr < prev_rx_addr) {
    rx_packet_byte_count = (RX_BUF_SIZE + rx_addr) - prev_rx_addr;
  } else {
    rx_packet_byte_count = rx_addr - prev_rx_addr;
  }

  // Only save packets with good length
  if ((rx_packet_byte_count > 63) && (rx_packet_byte_count < 1519)) {
    // If the next slot would land on the unread tail, the ring is full —
    // drop the packet rather than overwriting a pointer the poll loop
    // hasn't consumed yet. Overwriting leaves a stale (addr, len) in the
    // ring that later points at new DMA bytes, which has caused hard-
    // faults inside lwIP processing the resulting garbage frame.
    uint32_t next_slot = (rx_curr_pkt_ptr + 1) & RX_NUM_MASK;
    if (next_slot == rx_prev_pkt_ptr) {
      rx_drop_count++;
    } else {
      rx_pkt_ptr[rx_curr_pkt_ptr].pkt_addr = prev_rx_addr;
      rx_pkt_ptr[rx_curr_pkt_ptr].pkt_len = rx_packet_byte_count;
      rx_curr_pkt_ptr = next_slot;
    }
  }

  // Clear PIO received packet flag
  pio_interrupt_clear(PICO_RMII_ETHERNET_PIO, 0);

}


void arch_pico_init() {

#ifdef PICO_RMII_ETHERNET_RST_PIN
  // Assert LAN8720a reset
  gpio_init(PICO_RMII_ETHERNET_RST_PIN);
  gpio_put(PICO_RMII_ETHERNET_RST_PIN, 0);
  gpio_set_dir(PICO_RMII_ETHERNET_RST_PIN, GPIO_OUT);
#endif

#ifdef PICO_RMII_ETHERNET_PWR_PIN
  // Turn off LAN8720a power
  gpio_init(PICO_RMII_ETHERNET_PWR_PIN);
  gpio_set_dir(PICO_RMII_ETHERNET_PWR_PIN, GPIO_OUT);
  gpio_put(PICO_RMII_ETHERNET_PWR_PIN, 0);
#endif

#ifdef GENERATE_RMII_CLK
  // Set up system clock
  //uint32_t target_clk = 100000000;
  //uint32_t target_clk = 125000000; 
  //uint32_t target_clk = 150000000; 
  //uint32_t target_clk = 200000000;
  //uint32_t target_clk = 250000000;
  //uint32_t target_clk = 300000000;

  //set_sys_clock_khz(target_clk/1000, true);

  // Enable a bit of a voltage boost when overclocking
  //vreg_set_voltage(VREG_VOLTAGE_1_10);
  //vreg_set_voltage(VREG_VOLTAGE_1_15);
  //vreg_set_voltage(VREG_VOLTAGE_1_20);
  //vreg_set_voltage(VREG_VOLTAGE_1_25);
  //vreg_set_voltage(VREG_VOLTAGE_1_30);
  
#else
  // Must have 6 sysclks per RMII clock for sampling RMII bus properly
  uint32_t target_clk = 300000000;
  vreg_set_voltage(VREG_VOLTAGE_1_20);
  set_sys_clock_khz(target_clk/1000, true);
#endif

#ifdef EN_1V8
  // Set 1.8v threshold for I/O pads
  io_rw_32* addr = (io_rw_32 *)(PADS_BANK0_BASE + PADS_BANK0_VOLTAGE_SELECT_OFFSET);
  *addr = PADS_BANK0_VOLTAGE_SELECT_VALUE_1V8 << PADS_BANK0_VOLTAGE_SELECT_LSB;
#endif

  // Let clock settle
  sleep_ms(10);

  // Initialize stdio after the clock change
  // RP2XXX stdio initialization takes around 2 seconds
  stdio_init_all();
  sleep_ms(2000);

}

void arch_pico_info(struct netif *netif) {

  printf("mac: %02x:%02x:%02x:%02x:%02x:%02x\n",
	 netif->hwaddr[0], netif->hwaddr[1], netif->hwaddr[2],
	 netif->hwaddr[3], netif->hwaddr[4], netif->hwaddr[5]
	 );

  printf("System clk: %4.2f MHz\n", (float)clock_get_hz(clk_sys)/1e6);

  printf("phy addr: %d\n", phy_address);

#ifdef REPORT_BUF_SIZE
  printf("rx buf start/end/size: %08x %08x %d\n", (uint32_t)&rx_ring[0],
	 (uint32_t)&rx_ring[RX_BUF_MASK],
	 (uint32_t)&rx_ring[RX_BUF_MASK] - (uint32_t)&rx_ring[0] + 1);	 

  printf("rx ptr start/end/size: %08x %08x %d\n", (uint32_t)&rx_pkt_ptr[0],
	 (uint32_t)&rx_pkt_ptr[RX_NUM_MASK],
	 ((uint32_t)&rx_pkt_ptr[RX_NUM_MASK + 1] - (uint32_t)&rx_pkt_ptr[0])/
	 sizeof(rx_pkt_ptr[0]));

  printf("tx buf start/end/size: %08x %08x %d\n", (uint32_t)&tx_ring[0],
	 (uint32_t)&tx_ring[TX_BUF_MASK],
	 (uint32_t)&tx_ring[TX_BUF_MASK] - (uint32_t)&tx_ring[0] + 1);	 

  printf("tx ptr start/end/size: %08x %08x %d\n", (uint32_t)&tx_pkt_ptr[0],
	 (uint32_t)&tx_pkt_ptr[TX_NUM_MASK],
	 ((uint32_t)&tx_pkt_ptr[TX_NUM_MASK + 1] - (uint32_t)&tx_pkt_ptr[0])/
	 sizeof(tx_pkt_ptr[0]));
#endif

#ifdef GENERATE_RMII_CLK
  printf("Setup to generate RMII clock on GPIO %d\n",
	 PICO_RMII_ETHERNET_RETCLK_PIN);
#if !defined(PICO_RMII_ETHERNET_RST_PIN) && !defined(PICO_RMII_ETHERNET_PWR_PIN)
  printf("Warning: no GPIO controlled LAN8720a reset pin. Operation maybe erratic.\n");
#endif
#else
  printf("Setup to receive RMII clock on GPIO %d\n",
	 PICO_RMII_ETHERNET_RETCLK_PIN);
#endif
  
#ifdef PICO_RMII_ETHERNET_RST_PIN
  printf("LAN8720a reset pin connected to GPIO %d\n",
	 PICO_RMII_ETHERNET_RST_PIN);
#endif

#ifdef PICO_RMII_ETHERNET_PWR_PIN
  printf("LAN8720a power pin connected to GPIO %d\n",
	 PICO_RMII_ETHERNET_PWR_PIN);
#endif

}


static err_t netif_rmii_ethernet_low_init(struct netif *netif) {

  // Prepare the interface
  rmii_eth_netif = netif;

  netif->linkoutput = netif_rmii_ethernet_output;
  netif->output     = etharp_output;
  netif->mtu        = 1500; 
  netif->flags      = NETIF_FLAG_BROADCAST | NETIF_FLAG_ETHARP |
    NETIF_FLAG_ETHERNET | NETIF_FLAG_IGMP | NETIF_FLAG_MLD6;

  // Setup the MAC address
#ifdef PICO_RMII_ETHERNET_MAC_ADDR
  uint8_t mac[6] = PICO_RMII_ETHERNET_MAC_ADDR;
  memcpy(netif->hwaddr, mac, 6);
#else
  // Generate MAC from unique board id
  pico_unique_board_id_t board_id;
  pico_get_unique_board_id(&board_id);

  // Set default MAC identifier to Raspberry Pi Foundation
  netif->hwaddr[0] = 0xb8;
  netif->hwaddr[1] = 0x27;
  netif->hwaddr[2] = 0xeb;
  memcpy(&netif->hwaddr[3], &board_id.id[5], 3);
#endif  

  netif->hwaddr_len = ETH_HWADDR_LEN;

  // Init TX command buffer
  for (int i = 0; i < TX_NUM_PTR; i++) {
    tx_pkt_ptr[i] = 0;
  }

  // Init the RMII PIO programs
  rx_sm_offset = pio_add_program(PICO_RMII_ETHERNET_PIO,
				 &rmii_ethernet_phy_rx_data_program);
  tx_sm_offset = pio_add_program(PICO_RMII_ETHERNET_PIO,
				 &rmii_ethernet_phy_tx_data_program);

  // Configure the DMA channels
  rx_dma_chan = dma_claim_unused_channel(true);
  rx_chain_chan = dma_claim_unused_channel(true);
  tx_dma_chan = dma_claim_unused_channel(true);
  tx_chain_chan = dma_claim_unused_channel(true);

  // Reset them
  dma_channel_abort(rx_dma_chan);
  dma_channel_abort(rx_chain_chan);
  dma_channel_abort(tx_dma_chan);
  dma_channel_abort(tx_chain_chan);

  dma_channel_hw_addr(rx_dma_chan)->al1_ctrl = 0;
  dma_channel_hw_addr(rx_chain_chan)->al1_ctrl = 0;
  dma_channel_hw_addr(tx_dma_chan)->al1_ctrl = 0;
  dma_channel_hw_addr(tx_chain_chan)->al1_ctrl = 0;

  // Get default config for RX receive channel
  // Defaults: 32 bit xfer, unpaced, no write inc, read inc, no chain
  rx_dma_channel_config = dma_channel_get_default_config(rx_dma_chan);

  // Read from FIFO, don't increment read address
  channel_config_set_read_increment(&rx_dma_channel_config, false);

  // Write to buffer, increment write address
  channel_config_set_write_increment(&rx_dma_channel_config, true);

  // Wrap write address on ring size byte boundary
  channel_config_set_ring(&rx_dma_channel_config, true, RX_BUF_SIZE_POW);

  // Fetch from rx PIO FIFO
  channel_config_set_dreq(&rx_dma_channel_config,
			  pio_get_dreq(PICO_RMII_ETHERNET_PIO,
				       PICO_RMII_ETHERNET_SM_RX, false));

  // Byte transfers
  channel_config_set_transfer_data_size(&rx_dma_channel_config, DMA_SIZE_8);

  // Chain to the rx reload channel to restart DMA for next packet
  channel_config_set_chain_to(&rx_dma_channel_config, rx_chain_chan);

  dma_channel_configure
    (
     rx_dma_chan, &rx_dma_channel_config,
     &rx_ring[0],
     // PIO fills upper byte of RX FIFO
     ((uint8_t*)&PICO_RMII_ETHERNET_PIO->rxf[PICO_RMII_ETHERNET_SM_RX]) + 3,
     RX_BUF_SIZE * 16, // Arbitrary - just keep filling the ring
     false
     );

  // Save the channel config, with EN asserted, for the chain reload value
  rx_ctl_reload = dma_hw->ch[rx_dma_chan].al1_ctrl | DMA_CH0_CTRL_TRIG_EN_BITS;

  // Get default config for chain DMA channel
  // Defaults: 32 bit xfer, unpaced, no write inc, read inc, no chain
  rx_chain_channel_config = dma_channel_get_default_config(rx_chain_chan);
    
  // Read from single address, don't increment read address
  channel_config_set_read_increment(&rx_chain_channel_config, false);

  // Write to single address, don't increment write address
  channel_config_set_write_increment(&rx_chain_channel_config, false);

  dma_channel_configure(rx_chain_chan, &rx_chain_channel_config,
			&dma_hw->ch[rx_dma_chan].ctrl_trig,
			&rx_ctl_reload, // Contains control register reload
			1,
			false
			);

  // Get default config for tx packet data DMA channel
  // Defaults: 32 bit xfer, unpaced, no write inc, read inc, no chain
  tx_dma_channel_config = dma_channel_get_default_config(tx_dma_chan);

  // Read from packet ring, increment read address
  channel_config_set_read_increment(&tx_dma_channel_config, true);

  // Write to PIO FIFO, don't increment write address
  channel_config_set_write_increment(&tx_dma_channel_config, false);

  // Wrap read address on ring size byte boundary
  channel_config_set_ring(&tx_dma_channel_config, false, TX_BUF_SIZE_POW);

  // Let TX PIO engine request data
  channel_config_set_dreq(&tx_dma_channel_config,
			  pio_get_dreq(PICO_RMII_ETHERNET_PIO,
				       PICO_RMII_ETHERNET_SM_TX, true));

  // Eight bit transfers
  channel_config_set_transfer_data_size(&tx_dma_channel_config, DMA_SIZE_8);

  // Chain to tx command channel
  channel_config_set_chain_to(&tx_dma_channel_config, tx_chain_chan);

  // Setup the DMA to send the frame via the PIO RMII tansmitter
  dma_channel_configure(
			tx_dma_chan, &tx_dma_channel_config,
			// PIO leaves data in upper byte of FIFO word
			((uint8_t*)&PICO_RMII_ETHERNET_PIO->txf[PICO_RMII_ETHERNET_SM_TX]) + 3,
			&tx_ring[0],
			1518, // Will be over-written by tx chain channel
			false
			);

  // Get default config for TX chain DMA channel
  // Defaults: 32 bit xfer, unpaced, no write inc, read inc, no chain
  tx_chain_channel_config = dma_channel_get_default_config(tx_chain_chan);
    
  // Read from ring address, increment read address
  channel_config_set_read_increment(&tx_chain_channel_config, true);

  // Wrap read address on ring size byte boundary
  channel_config_set_ring(&tx_chain_channel_config, false, TX_NUM_PTR_POW_BYTES);

  // Write to single address, don't increment write address
  channel_config_set_write_increment(&tx_chain_channel_config, false);

  dma_channel_configure(tx_chain_chan, &tx_chain_channel_config,
			&dma_hw->ch[tx_dma_chan].al1_transfer_count_trig,
			&tx_pkt_ptr[0],
			1, // Will be over-written by packet output routine
			false
			);

    
#ifdef USE_DMA_CRC
  // Setup the DMA channel to be used for ring/pbuf transfers
  pbuf_chan = dma_claim_unused_channel(true);
  dma_channel_abort(pbuf_chan);
  dma_channel_hw_addr(pbuf_chan)->al1_ctrl = 0;

  // Get default config for pbuf copy DMA channel
  // Defaults: 32 bit xfer, unpaced, no write inc, read inc, no chain
  pbuf_rx_channel_config = dma_channel_get_default_config(pbuf_chan);
    
  // Read from ring address, increment read address
  channel_config_set_read_increment(&pbuf_rx_channel_config, true);

  // Wrap read address on ring size byte boundary
  channel_config_set_ring(&pbuf_rx_channel_config, false, RX_BUF_SIZE_POW);

  // Write to buffer, increment write address
  channel_config_set_write_increment(&pbuf_rx_channel_config, true);

  // Eight bit transfers
  channel_config_set_transfer_data_size(&pbuf_rx_channel_config, DMA_SIZE_8);

  // Select this channel for sniffing
  channel_config_set_sniff_enable(&pbuf_rx_channel_config, true);

  // Enable the DMA sniffer to calculate Ethernet CRC
  dma_sniffer_enable(pbuf_chan, DMA_SNIFF_CTRL_CALC_VALUE_CRC32R, true);
  dma_sniffer_set_output_reverse_enabled(true);

  // Get default config for pbuf copy DMA channel
  // Defaults: 32 bit xfer, unpaced, no write inc, read inc, no chain
  pbuf_tx_channel_config = dma_channel_get_default_config(pbuf_chan);
    
  // Read from buffer address, increment read address
  channel_config_set_read_increment(&pbuf_tx_channel_config, true);

  // Write to ring buffer, increment write address
  channel_config_set_write_increment(&pbuf_tx_channel_config, true);

  // Wrap write address on ring size byte boundary
  channel_config_set_ring(&pbuf_tx_channel_config, true, TX_BUF_SIZE_POW);

  // Eight bit transfers
  channel_config_set_transfer_data_size(&pbuf_tx_channel_config, DMA_SIZE_8);

  // Select this channel for sniffing
  channel_config_set_sniff_enable(&pbuf_tx_channel_config, true);

  // Make a no-inc read version, for padding tx buffers
  pbuf_tx_no_inc_channel_config = pbuf_tx_channel_config;
  channel_config_set_read_increment(&pbuf_tx_no_inc_channel_config, false);
#endif

  // Run Tx PIO state machine at 2x RMII clk (i.e. 100 MHz)
  float tx_div = (float)clock_get_hz(clk_sys)/100e6;

#ifdef GENERATE_RMII_CLK
  // Run Rx PIO state machine at 2x RMII clk (i.e. 100 MHz)
  float rx_div = (float)clock_get_hz(clk_sys)/100e6;
#else
  // Run Rx PIO state machine at 6x RMII clk (i.e. 300 MHz)
  float rx_div = (float)clock_get_hz(clk_sys)/300e6;
#endif

  // Configure the RMII TX state machine
  rmii_ethernet_phy_tx_init(PICO_RMII_ETHERNET_PIO,
			    PICO_RMII_ETHERNET_SM_TX,
			    // Start of PIO program
			    tx_sm_offset,
			    // Pass in the TX pio entry point
			    rmii_ethernet_phy_tx_data_offset_tx_start,
			    PICO_RMII_ETHERNET_TX_PIN,
			    PICO_RMII_ETHERNET_RETCLK_PIN,
			    tx_div);

  // Configure the RMII RX state machine
  rmii_ethernet_phy_rx_init(PICO_RMII_ETHERNET_PIO,
			    PICO_RMII_ETHERNET_SM_RX,
			    rx_sm_offset,
			    PICO_RMII_ETHERNET_RX_PIN,
			    rx_div);

#ifdef PICO_RMII_ETHERNET_RST_PIN
  // Deassert reset after a minimum of 25 ms with the RMII clock active
  sleep_ms(25);
  //gpio_put(PICO_RMII_ETHERNET_RST_PIN, 1);
  // Allow on-board pull up to hold reset high
  gpio_set_dir(PICO_RMII_ETHERNET_RST_PIN, GPIO_IN);
#endif

#ifdef PICO_RMII_ETHERNET_PWR_PIN
  // Enable power after RMII clock is running
  // On-board reset should deassert after 25 ms
  gpio_put(PICO_RMII_ETHERNET_PWR_PIN, 1);
#endif

  // Add handler for PIO SM interrupt
  // We use PIO IRQ 0, which maps to system IRQ 7/9
  if (PICO_RMII_ETHERNET_PIO == pio0) {
    irq_set_exclusive_handler(PIO0_IRQ_0, netif_rmii_ethernet_eof_isr);
    pio_set_irq0_source_enabled(pio0, pis_interrupt0, 1);
    irq_set_enabled(PIO0_IRQ_0, true);
  } else {
    irq_set_exclusive_handler(PIO1_IRQ_0, netif_rmii_ethernet_eof_isr);
    pio_set_irq0_source_enabled(pio1, pis_interrupt0, 1);
    irq_set_enabled(PIO1_IRQ_0, true);
  }

  // Enable PIO RX FIFO DMA
  dma_channel_start(rx_chain_chan);

#ifdef GENERATE_MDIO_CLK
  // MDC clock for MDIO. Was 50 kHz (period 20 µs); lowered to 25 kHz
  // (period 40 µs) because the 50 kHz period is too tight: any other
  // ISR or save_and_disable_interrupts() section running >20 µs
  // would eat an MDC falling-edge IRQ, causing the bit-bang state
  // machine to lose sync and produce 0xFFFF reads. The TX path's
  // irq_save block (~line 794) and the PIO EOF ISR are the obvious
  // suspects. 25 kHz still fits comfortably under the LAN8720A's
  // 2.5 MHz max and only doubles MDIO transaction time
  // (~1.3 → 2.6 ms per BSR poll, fired at 500 ms cadence — negligible).
  gpio_set_function(PICO_RMII_ETHERNET_MDC_PIN, GPIO_FUNC_PWM);
  pwm_config pwm_cnfg = pwm_get_default_config();
  uint32_t pwm_slice_num = pwm_gpio_to_slice_num(PICO_RMII_ETHERNET_MDC_PIN);

  // PWM clock at 10 MHz, wrap at 400 → 25 kHz / 50 % duty.
  float div_10M = (float)clock_get_hz(clk_sys)/10000000;
  pwm_config_set_clkdiv(&pwm_cnfg, div_10M);
  pwm_config_set_wrap(&pwm_cnfg, 399);
  pwm_init(pwm_slice_num, &pwm_cnfg, true);
  pwm_set_gpio_level(PICO_RMII_ETHERNET_MDC_PIN, 200);
#endif

  // Setup MDIO pin
  gpio_init(PICO_RMII_ETHERNET_MDIO_PIN);

  // Wait for LAN8720A to wake up
  sleep_ms(100);

  // Get LAN8720A PHY address by looking for a response to reg 0
  for (int i = 0; i < 32; i++) {
    if (netif_rmii_ethernet_mdio_read(i, 0) != 0xffff) {
      phy_address = i;
      break;
    }
  }

  if (phy_address == 0xffff) {
    printf("Failed to find a PHY register\n");
    arch_pico_info(netif);
    return ERR_IF;
  }
   
#if defined(GENERATE_RMII_CLK) && !defined(PICO_RMII_ETHERNET_RST_PIN) && !defined(PICO_RMII_ETHERNET_PWR_PIN)

  // Enable limited workaround for lack of PHY reset
  printf("Enabling no PHY reset pin mitigation\n");

  // Do a soft reset
  netif_rmii_ethernet_mdio_write(phy_address, LAN8720A_BASIC_CONTROL_REG,
				 0x8000);

  // Wait for it to settle
  sleep_ms(1);
#endif

  // Default mode is 10Mbps, auto-negociate disabled
  // Uncomment this to switch to 100Mbps, auto-negociate disabled
  // netif_rmii_ethernet_mdio_write(phy_address, LAN8720A_BASIC_CONTROL_REG, 0x2000); // 100 Mbps, auto-negeotiate disabled

  // Or keep the following config to auto-negotiate 10/100Mbps
  // 0b0000_0001_1110_0001
  //           | |||⁻⁻⁻⁻⁻\__ 0b00001=IEEE 802.3
  //           | || \_______ 10BASE-T ability
  //           | | \________ 10BASE-T Full-Duplex ability
  //           |  \_________ 100BASE-T ability
  //            \___________ 100BASE-T Full-Duplex ability

  //    printf("Auto reg, before write: %08x\n", 
  //	   netif_rmii_ethernet_mdio_read(phy_address, LAN8720A_AUTO_NEGO_REG)); 


  //    netif_rmii_ethernet_mdio_write(phy_address, LAN8720A_AUTO_NEGO_REG, 0);
#if 1
  // Advertise 100Base-TX full-duplex only. The PIO RX/TX programs are
  // hardcoded for 100 Mbps, and our TX program doesn't honor CRS, so
  // half-duplex (CSMA/CD) would deadlock waiting for clearance.
  netif_rmii_ethernet_mdio_write(phy_address, LAN8720A_AUTO_NEGO_REG,
				 LAN8720A_AUTO_NEGO_REG_IEEE802_3
				 | LAN8720A_AUTO_NEGO_REG_100_FD_ABI
				 );
#endif

  // Enable auto-negotiate
  netif_rmii_ethernet_mdio_write(phy_address, LAN8720A_BASIC_CONTROL_REG, 0x1000);

#if 0
  printf("Auto reg: %08x\n", 
	 netif_rmii_ethernet_mdio_read(phy_address, LAN8720A_AUTO_NEGO_REG)); 

  printf("Ctl reg: %08x\n", 
	 netif_rmii_ethernet_mdio_read(phy_address, LAN8720A_BASIC_CONTROL_REG));
#endif

  return ERR_OK;
}

// Force a clean PHY link cycle via BCR.PowerDown — the cheapest way
// to make the upstream switch re-learn our MAC entry. See netif.h for
// usage notes. Implementation:
//   1. Write BCR.PowerDown = 1, leaves all other bits (incl. AutoNeg
//      enable) as the PHY's defaults. This drops link to the upstream
//      switch within a few hundred microseconds; switch removes our
//      port from its forwarding table.
//   2. Sleep ~50 ms so the switch sees a sustained down state. (Most
//      switches debounce link transitions for 10–50 ms.)
//   3. Clear BCR.PowerDown. PHY restarts with auto-neg.
//   4. Poll BSR for link_up + autoneg_done OR PHY_LINK_CYCLE_TIMEOUT_MS.
//
// Why this works for the wedge: testing showed `rxu` (unicast frames
// addressed to our MAC) freezes while `tx` keeps climbing — i.e. our
// outbound frames are queued by lwIP but the upstream switch isn't
// sending unicast back to us. The switch's MAC forwarding table has
// lost our entry. A clean link cycle is the most reliable way to make
// the switch re-learn: link goes down → switch sees a port-down event
// → switch removes the entry → link comes back up → switch sees fresh
// MAC traffic from our gARP burst → re-learns immediately.
//
// Side effect note: the PIO RX/TX SMs keep running through the link
// cycle — when the PHY's link is down, RX_DV stays low so no bits
// arrive, and any TX bytes we clock just go into the PHY's tristated
// outputs. That's safe; resuming the link picks up cleanly.
// 50 ms PowerDown: shortest that reliably triggers a fresh auto-neg
// on the LAN8720A without inducing extra link-flaps in the rmii
// driver's BSR poll. We tested 500 ms (today) and found it's
// counter-productive: the rmii driver's 500 ms poll catches the
// down state, fires netif_set_link_down → link_callback → which
// classifies any subsequent up as a settle-flap → triggers more TX
// SM resets → the netif state machine gets into a feedback cascade
// of flaps and never completes a clean recovery.
//
// 50 ms is shorter than the BSR poll interval, so the netif keeps
// reporting link=up across the cycle — link_callback's down→up
// gARP burst doesn't fire on its own. wedge_check_cb compensates
// by calling etharp_gratuitous + schedule_garp_burst explicitly
// after the cycle completes.
#define PHY_LINK_CYCLE_DOWN_MS    50
#define PHY_LINK_CYCLE_TIMEOUT_MS 2000
#define PHY_LINK_CYCLE_POLL_MS    20
void netif_rmii_ethernet_phy_link_cycle(void) {
    // Clear PowerDown AND set Auto-Neg-Enable + Restart-Auto-Neg
    // explicitly. Writing BCR with PowerDown set leaves AutoNegEnable
    // (bit 12) cleared too — the PHY would come back up with link
    // detected (BSR.bit2=1) but never complete auto-neg
    // (BSR.bit5=0), and the driver poll gates on both → reports
    // link-down forever. Setting bit 12 + bit 9 forces a fresh
    // auto-neg cycle on PowerDown release.
    const uint16_t bcr_up =
        LAN8720A_BASIC_CONTROL_REG_AUTO_NEG_ENABLE |
        LAN8720A_BASIC_CONTROL_REG_REST_AUTO_NEG;
    printf("[rmii] PHY link cycle: BCR.PowerDown=1\n");
    netif_rmii_ethernet_mdio_write(phy_address, LAN8720A_BASIC_CONTROL_REG,
                                   LAN8720A_BASIC_CONTROL_REG_POWER_DOWN);
    sleep_ms(PHY_LINK_CYCLE_DOWN_MS);
    printf("[rmii] PHY link cycle: BCR.PowerDown=0 + AutoNegEnable+Restart, polling BSR\n");
    netif_rmii_ethernet_mdio_write(phy_address, LAN8720A_BASIC_CONTROL_REG, bcr_up);

    uint32_t waited = 0;
    uint16_t bsr = 0;
    bool link_up = false, autoneg_done = false;
    while (waited < PHY_LINK_CYCLE_TIMEOUT_MS) {
        bsr = netif_rmii_ethernet_mdio_read(phy_address, LAN8720A_BASIC_STATUS_REG);
        if (bsr != 0xFFFF) {
            link_up      = (bsr & LAN8720A_BASIC_STATUS_REG_LINK_STATUS) != 0;
            autoneg_done = (bsr & LAN8720A_BASIC_STATUS_REG_AUTO_NEGO_COMPLETE) != 0;
            if (link_up && autoneg_done) break;
        }
        sleep_ms(PHY_LINK_CYCLE_POLL_MS);
        waited += PHY_LINK_CYCLE_POLL_MS;
    }
    printf("[rmii] PHY link cycle complete: BSR=0x%04x link=%d autoneg=%d after %lu ms\n",
           bsr, link_up, autoneg_done, (unsigned long)waited);
}

// Reset just the TX path — see header for contract.
// Soft-reset the LAN8720A via MDIO (BCR bit 15). See declaration in
// netif.h for usage notes. Implementation:
//   1. Stop the PIO TX SM and abort TX DMA — TX must not run while
//      the PHY is internally resetting; resumes after BCR.15 clears.
//   2. Write BCR = 0x8000 (RESET=1). The PHY internally resets and
//      auto-clears bit 15 when done (datasheet: ~500 ms typ, must be
//      <100 µs but in practice up to ~500 ms with auto-neg restart).
//   3. Poll BCR until bit 15 clears OR PHY_RESET_BCR_TIMEOUT_MS.
//   4. Once BCR.15 clears, the PHY restarts auto-neg automatically.
//      Poll BSR for link_up + autoneg_done OR PHY_RESET_BSR_TIMEOUT_MS.
//   5. Restore TX SM and re-stage TX DMA chain.
//
// Why MDIO soft reset, not nRST pulse: pulsing the hardware reset pin
// at runtime put the LAN8720A into a state where it stopped responding
// to MDIO entirely (BSR returned 0xFFFF for >3 s). The strap-pin
// sampling at deassert is sensitive to the GPIO rise time off the
// board's pullup; a clean nRST pulse worked at boot, but mid-run
// it didn't. The BCR.15 soft reset is the PHY's own reset path: it
// doesn't disturb strap pins, doesn't depend on GPIO timing, and
// leaves the MDIO machinery completely untouched.
//
// "Big hammer" — escalation step when reset_tx_path alone hasn't
// broken a TX wedge. The PHY's BSR poll sees link=down during reset
// and link=up once auto-neg completes; that transition trips
// link_callback, which fires its own gARP burst.
#define PHY_RESET_BCR_TIMEOUT_MS  600
#define PHY_RESET_BSR_TIMEOUT_MS  1500
#define PHY_RESET_POLL_MS         50
void netif_rmii_ethernet_phy_reset(void) {
    printf("[rmii] PHY reset: writing BCR=0x8000 (soft reset)\n");

    // Stop TX so we don't clock bits into a PHY that's resetting.
    pio_sm_set_enabled(PICO_RMII_ETHERNET_PIO, PICO_RMII_ETHERNET_SM_TX, false);
    dma_channel_abort(tx_dma_chan);
    dma_channel_abort(tx_chain_chan);

    // Trigger PHY's own reset.
    netif_rmii_ethernet_mdio_write(phy_address, 0x00 /* BCR */, 0x8000);

    // Poll BCR until RESET (bit 15) auto-clears.
    uint32_t waited = 0;
    uint16_t bcr = 0x8000;
    while (waited < PHY_RESET_BCR_TIMEOUT_MS) {
        sleep_ms(PHY_RESET_POLL_MS);
        waited += PHY_RESET_POLL_MS;
        bcr = netif_rmii_ethernet_mdio_read(phy_address, 0x00 /* BCR */);
        if (bcr != 0xFFFF && !(bcr & 0x8000)) break;
    }
    printf("[rmii] PHY soft reset cleared (BCR=0x%04x) after %lu ms; "
           "polling BSR for auto-neg\n",
           bcr, (unsigned long)waited);

    // BCR cleared → the PHY restarts auto-neg with default settings
    // (auto-neg enable is the default). Wait for link_up + autoneg_done.
    uint16_t bsr = 0;
    bool link_up = false, autoneg_done = false;
    waited = 0;
    while (waited < PHY_RESET_BSR_TIMEOUT_MS) {
        bsr = netif_rmii_ethernet_mdio_read(phy_address, 0x01 /* BSR */);
        if (bsr != 0xFFFF) {
            link_up      = (bsr & (1 << 2)) != 0;
            autoneg_done = (bsr & (1 << 5)) != 0;
            if (link_up && autoneg_done) break;
        }
        sleep_ms(PHY_RESET_POLL_MS);
        waited += PHY_RESET_POLL_MS;
    }
    printf("[rmii] PHY reset: BSR=0x%04x link=%d autoneg=%d after %lu ms\n",
           bsr, link_up, autoneg_done, (unsigned long)waited);

    // Restore TX through the same full-reinit path used after a
    // bare-TX wedge — runs rmii_ethernet_phy_tx_init under the hood,
    // which fully re-establishes EXECCTRL, FIFO joining, shift dirs,
    // pin function, and pin direction (things pio_sm_restart leaves
    // alone).
    netif_rmii_ethernet_reset_tx_path();

    printf("[rmii] PHY reset complete; auto-neg restarting\n");
}

void netif_rmii_ethernet_reset_tx_path(void) {
  printf("[rmii] resetting TX path: full PIO TX reinit (SM%d, DMA %d/%d)\n",
         PICO_RMII_ETHERNET_SM_TX, tx_dma_chan, tx_chain_chan);

  // Stop SM + abort both DMA channels so the reinit isn't racing
  // a stale chain-trigger or in-flight transfer.
  pio_sm_set_enabled(PICO_RMII_ETHERNET_PIO, PICO_RMII_ETHERNET_SM_TX, false);
  dma_channel_abort(tx_dma_chan);
  dma_channel_abort(tx_chain_chan);

  // Full PIO TX SM reinit, NOT pio_sm_restart. Restart leaves
  // EXECCTRL (STATUS_SEL / STATUS_N), FIFO joining, shift direction,
  // sideset/out pin assignments, GPIO function and pin direction
  // untouched — all of which can wedge into bad values where the SM
  // runs but nothing reaches the wire. The init helper is the only
  // path that returns every one of those to boot-time known-good.
  float tx_div = (float)clock_get_hz(clk_sys) / 100e6f;
  rmii_ethernet_phy_tx_init(PICO_RMII_ETHERNET_PIO,
                            PICO_RMII_ETHERNET_SM_TX,
                            tx_sm_offset,
                            rmii_ethernet_phy_tx_data_offset_tx_start,
                            PICO_RMII_ETHERNET_TX_PIN,
                            PICO_RMII_ETHERNET_RETCLK_PIN,
                            tx_div);
  // tx_pkt_ptr[]==0 is the chain channel's EOC sentinel ("no commands
  // pending") — clear it so we don't process stale entries.
  tx_addr          = 0;
  tx_curr_pkt_ptr  = 0;
  for (int i = 0; i < TX_NUM_PTR; i++) tx_pkt_ptr[i] = 0;
  dma_channel_hw_addr(tx_dma_chan)->al1_ctrl   = 0;
  dma_channel_hw_addr(tx_chain_chan)->al1_ctrl = 0;
  dma_channel_configure(
      tx_dma_chan, &tx_dma_channel_config,
      ((uint8_t*)&PICO_RMII_ETHERNET_PIO->txf[PICO_RMII_ETHERNET_SM_TX]) + 3,
      &tx_ring[0],
      1518, false);
  dma_channel_configure(
      tx_chain_chan, &tx_chain_channel_config,
      &dma_hw->ch[tx_dma_chan].al1_transfer_count_trig,
      &tx_pkt_ptr[0], 1, false);

  printf("[rmii] TX path reset complete (full PIO reinit)\n");
}

// Mirror of reset_tx_path for the RX SM. Required after every link
// down→up: the PIO RX SM ends up phase-shifted relative to the PHY's
// RX_DV and every subsequent frame fails FCS until the SM is re-init'd
// via the same path used at boot. pio_sm_restart is NOT enough — it
// leaves EXECCTRL, FIFO joining, shift direction, sideset/in pin
// assignments, GPIO function and pin direction untouched.
void netif_rmii_ethernet_reset_rx_path(void) {
  printf("[rmii] resetting RX path: full PIO RX reinit (SM%d, DMA %d/%d)\n",
         PICO_RMII_ETHERNET_SM_RX, rx_dma_chan, rx_chain_chan);

  pio_sm_set_enabled(PICO_RMII_ETHERNET_PIO, PICO_RMII_ETHERNET_SM_RX, false);
  dma_channel_abort(rx_dma_chan);
  dma_channel_abort(rx_chain_chan);

#ifdef GENERATE_RMII_CLK
  float rx_div = (float)clock_get_hz(clk_sys) / 100e6f;
#else
  float rx_div = (float)clock_get_hz(clk_sys) / 300e6f;
#endif
  rmii_ethernet_phy_rx_init(PICO_RMII_ETHERNET_PIO,
                            PICO_RMII_ETHERNET_SM_RX,
                            rx_sm_offset,
                            PICO_RMII_ETHERNET_RX_PIN,
                            rx_div);

  rx_curr_pkt_ptr = 0;
  rx_prev_pkt_ptr = 0;

  dma_channel_hw_addr(rx_dma_chan)->al1_ctrl   = 0;
  dma_channel_hw_addr(rx_chain_chan)->al1_ctrl = 0;
  dma_channel_configure(
      rx_dma_chan, &rx_dma_channel_config,
      &rx_ring[0],
      ((uint8_t*)&PICO_RMII_ETHERNET_PIO->rxf[PICO_RMII_ETHERNET_SM_RX]) + 3,
      RX_BUF_SIZE * 16, false);
  dma_channel_configure(
      rx_chain_chan, &rx_chain_channel_config,
      &dma_hw->ch[rx_dma_chan].ctrl_trig,
      &rx_ctl_reload, 1, false);
  dma_channel_start(rx_chain_chan);

  printf("[rmii] RX path reset complete (full PIO reinit)\n");
}

err_t netif_rmii_ethernet_init(struct netif *netif) {

  // To set up a static IP, uncomment the folowing lines and
  // comment the one using DHCP
  // const ip_addr_t ip = IPADDR4_INIT_BYTES(169, 254, 145, 200);
  // const ip_addr_t mask = IPADDR4_INIT_BYTES(255, 255, 0, 0);
  // const ip_addr_t gw = IPADDR4_INIT_BYTES(169, 254, 145, 164);
  // netif_add(netif, &ip, &mask, &gw, NULL, netif_rmii_ethernet_low_init, netif_input);

  // Set up the interface using DHCP
  if (netif_add(netif, IP4_ADDR_ANY, IP4_ADDR_ANY, IP4_ADDR_ANY, NULL,
		netif_rmii_ethernet_low_init, netif_input) == NULL) {
    return ERR_IF;
  }

  netif->name[0] = 'e';
  netif->name[1] = '0';
  
  return ERR_OK;
}

// Test the RX ring buffer for packets, send to LWIP if available
absolute_time_t next_mdio_time = 0;
void netif_rmii_ethernet_poll() {
  uint32_t rx_packet_count;
  uint32_t rx_packet_byte_count;
  uint32_t rx_packet_addr;
  uint32_t deferred_read;
  uint16_t link_status;

  // Test if time to read MDIO
  absolute_time_t curr_time = get_absolute_time();
  int64_t diff_time = absolute_time_diff_us(curr_time, next_mdio_time);
  if (diff_time < 0) {
    // Schedule next read
    next_mdio_time = make_timeout_time_ms(500);

    // Use non-blocking MDIO read to get link status
    deferred_read = netif_rmii_ethernet_mdio_read_nb(phy_address, 1);
    if (deferred_read != (uint32_t)-1) {
      // 0xFFFF = PHY tristated MDIO mid-read (PowerDown, mid-reset, …)
      // and the external pullup wins. Bit 2 of 0xFFFF is 1, so a naive
      // read would misreport link=up. Skip and retry on the next poll.
      if (deferred_read == 0xFFFF) {
      } else {
        // Bit 2 (link status) AND bit 5 (auto-neg complete) must BOTH
        // be set before we declare the link "up". The LAN8720A asserts
        // bit 2 as soon as it detects a link partner, but its TX
        // driver stays gated until auto-negotiation has fully resolved
        // speed/duplex (~1-3 s later). If we set the netif up while
        // auto-neg is still in progress, lwIP starts transmitting,
        // the DMA ring fills (PHY won't actually clock bytes out
        // yet), and the next output() call busy-waits forever inside
        // the driver — looks identical to a TX wedge from outside.
        bool link_partner = (deferred_read & 0x04) != 0;     // bit 2
        bool autoneg_done = (deferred_read & 0x20) != 0;     // bit 5
        link_status = (link_partner && autoneg_done) ? 1 : 0;
        if (netif_is_link_up(rmii_eth_netif) ^ link_status) {
          if (link_status) netif_set_link_up(rmii_eth_netif);
          else             netif_set_link_down(rmii_eth_netif);
        }
      }
    }
  }


  // Get number of packets received since last poll
  // Read curr pkt ptr once, to avoid ISR updating while we're using it
  uint32_t safe_rx_curr_pkt_ptr = rx_curr_pkt_ptr;
    
  // Deal with pointer wrap
  if (safe_rx_curr_pkt_ptr < rx_prev_pkt_ptr) {
    rx_packet_count = (RX_NUM_PTR + safe_rx_curr_pkt_ptr) - rx_prev_pkt_ptr;
  } else {
    rx_packet_count = safe_rx_curr_pkt_ptr - rx_prev_pkt_ptr;
  }

  // Process all the packets outstanding
  while (rx_packet_count > 0) {
    // Get current packet parameters
    rx_packet_byte_count = rx_pkt_ptr[rx_prev_pkt_ptr].pkt_len;
    rx_packet_addr = rx_pkt_ptr[rx_prev_pkt_ptr].pkt_addr;

    // Bump pkt ptr/count
    rx_prev_pkt_ptr = (rx_prev_pkt_ptr + 1) & RX_NUM_MASK;
    rx_packet_count--;
      
    struct pbuf* p = pbuf_alloc(PBUF_RAW, rx_packet_byte_count, PBUF_POOL);

    // Push packet from ring buffer into LWIP pbuf
    uint32_t rx_len = ethernet_frame_to_pbuf(rx_ring,
					     p,
					     rx_packet_byte_count,
					     rx_packet_addr);

    // Classify BEFORE input(), since input() can modify/consume the
    // pbuf. p->payload starts at the Ethernet header (14 B): dest MAC
    // [0..5], src MAC [6..11], ethertype [12..13].
    if (p && p->len >= 14) {
      const uint8_t *eth = (const uint8_t *)p->payload;
      bool to_us = (memcmp(eth, rmii_eth_netif->hwaddr, 6) == 0);
      if (to_us) {
        g_rmii_rx_to_us++;
        // IPv4 (0x0800) → check for TCP SYN. Need at least 14 (eth)
        // + 20 (min IPv4) + 14 (TCP up to flags byte) bytes.
        uint16_t ethertype = ((uint16_t)eth[12] << 8) | eth[13];
        if (ethertype == 0x0800 && p->len >= 14 + 20) {
          const uint8_t *ip = eth + 14;
          uint8_t ihl = (ip[0] & 0x0f) * 4;
          uint8_t proto = ip[9];
          if (proto == 6 /* TCP */ && p->len >= 14 + ihl + 14) {
            const uint8_t *tcp = ip + ihl;
            uint8_t flags = tcp[13];
            if (flags & 0x02 /* SYN */) g_rmii_rx_tcp_syn++;
          }
        }
      }
    }

    // ethernet_frame_to_pbuf returns 0 on FCS mismatch. Drop here —
    // lwIP has no FCS check at this layer, so we'd be feeding it
    // garbage that increments rx_to_us / rx_tcp_syn spuriously.
    if (rx_len == 0) {
      g_rmii_rx_crc_errors++;
      pbuf_free(p);
      continue;
    }

    if (rmii_eth_netif->input(p, rmii_eth_netif) != ERR_OK) {
      pbuf_free(p);
    }
    // Pure-diagnostic. Bumped after the input() handoff so the count
    // covers every frame the driver actually delivered to lwIP.
    g_rmii_rx_frames++;
  }

  sys_check_timeouts();
}

void netif_rmii_ethernet_loop() {
  while (1) {
    netif_rmii_ethernet_poll();
    //sleep_us(2);
  }
}

