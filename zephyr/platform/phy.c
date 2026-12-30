/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * DASH7 physical layer (Sub-IoT phy.h) on the GFSK modem of a Zephyr LoRa
 * driver, the radio with alias lora0.
 *
 * DASH7 frames are coded in software: the PN9 whitening and the optional FEC
 * cover the whole frame, length byte included, and the frame ends with a
 * CRC-16 computed by the data link layer. The radio thus sends the coded
 * frames as they are, with its whitening and CRC off, and receives them with
 * a length callback that decodes the length from the first coded bytes.
 *
 * Everything but that callback and the receive callback runs on the Sub-IoT
 * work queue. Transmissions are asynchronous, receptions continuous, and the
 * radio callbacks hand their results over to the work queue.
 *
 * Frames are coded while they go out and decoded while they come in: the radio
 * driver asks for their bytes as it sends them, see tx_fill_cb(), and hands
 * over the bytes it receives, see rx_drain_cb(). So a frame can be longer than
 * the driver holds, as a FEC coded frame of more than 124 bytes is.
 *
 * Background advertising floods the channel with background frames until the
 * foreground frame is due, in one transmission without gaps: the radio adds
 * the preamble and sync word of the first frame, the next ones carry their
 * own, as the Sub-IoT SX127x driver did when it refilled its FIFO. Each frame
 * announces the time left until the end of Tsched, see bg_adv_eta(); the
 * foreground frame follows a few ticks later, with its preamble stretched to
 * its start time.
 *
 * The LoRa channel class of Sub-IoT, which is not in the DASH7 specification,
 * sends the same coded frames as the payload of LoRa packets, without the CRC
 * of the radio. A frame of more than 255 coded bytes does not fit in one. Its
 * devices cannot be woken up: Sub-IoT has no working background frames for it.
 */

#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/lora.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

#include "crc.h"
#include "d7ap_fs.h"
#include "errors.h"
#include "fec.h"
#include "hwwatchdog.h"
#include "packet_queue.h"
#include "phy.h"
#include "pn9.h"
#include "timer.h"

#include "sub_iot_platform.h"

LOG_MODULE_DECLARE(sub_iot, CONFIG_SUB_IOT_LOG_LEVEL);

#define RADIO_NODE DT_ALIAS(lora0)

/* Longest frame, length byte included, which the stack holds in a packet */
#define PHY_FRAME_MAX 255U

/* Bytes handed to the LoRa driver at the start of a transmission, the most it takes */
#define TX_START_MAX 255U

/* Fewest bytes the radio reads of a frame, after coding, as with the Sub-IoT driver */
#define PHY_FRAME_MIN 4U

#define SYNC_WORD_LEN  2U
#define PREAMBLE_BYTE  0xaaU
#define FEC_HEADER_LEN 4U
/* Coded bytes of a frame with an odd length which fec_calculated_decoded_length() leaves out */
#define FEC_ODD_EXTRA_LEN 4

/* Preamble of the frames that follow the first one in a transmission, in bytes */
#define BG_PREAMBLE_LEN(ch_class)                                                                  \
	(((ch_class) == PHY_CLASS_HI_RATE) ? PREAMBLE_HI_RATE_CLASS : PREAMBLE_LOW_RATE_CLASS)

/* Background frame of the DLL, coded with FEC */
#define BG_FRAME_FEC_LEN 16U

/* Tcalc of background advertising, in timer ticks, as Sub-IoT */
#define BG_ADV_TCALC 4U

/* Last data bytes of a FEC coded frame, which bring the encoder back to state 0 */
#define FEC_TERMINATOR 0x0bU

/*
 * Time a background scan waits for the sync word, in timer ticks: one
 * background frame plus the longest preamble, and a margin.
 */
#define BG_SCAN_TIMEOUT_MARGIN 40U
static const uint8_t bg_scan_timeout[] = {
	[PHY_CLASS_LO_RATE] = 22,
	[PHY_CLASS_NORMAL_RATE] = 4,
	[PHY_CLASS_HI_RATE] = 2,
};

/* LoRa packets: their preamble in symbols, and the most bytes they hold */
#define LORA_PREAMBLE_LEN 8U
#define LORA_FRAME_MAX    255U

/* Sync words per syncword class and coding scheme, except with LoRa */
static const uint16_t sync_words[2][4] = {
	{0xe6d0, 0x0000, 0xf498, 0xe6d0},
	{0x0b67, 0x0000, 0x192f, 0x0b67},
};

/* Largest preamble detector tolerance: Sub-IoT writes the factory setting to a 5-bit field */
#define PREAMBLE_DETECT_TOL_MAX 31U

/* RssiSmoothing value of the default factory settings, 8 samples */
#define RSSI_SMOOTHING_DEFAULT 2U

/* Lowest transmit power of the Sub-IoT drivers, which the stack was tuned for, and the highest */
#define EIRP_MIN (-5)
#define EIRP_MAX CONFIG_SUB_IOT_D7AP_TX_POWER_MAX

/*
 * The LoRa drivers send a continuous wave for a time, blocking the caller. It
 * is sent in chunks of this many seconds from the work queue, so the stack
 * stops it at the end of a chunk, and the watchdog is fed in between.
 */
#define CW_CHUNK_S 1U

/*
 * The LoRa driver ends every transmission, also one that the radio does not finish. One that takes
 * longer than twice its time on air and this margin is lost. That leaves the driver the time to
 * give up on it first, which takes some seconds when the radio stays busy. A GFSK transmission has
 * no known length: it is lost when it asks for no more bytes within that time for the bytes the
 * driver holds. Once stopped, it ends with those bytes.
 */
#define TX_WAIT_MS  3000U
#define TX_HELD_MAX 256U
/* That can be longer than the watchdog allows, which is fed at least this often meanwhile */
#define TX_WAIT_SLICE_MS 500U

/*
 * Receptions or transmissions in a row that the radio fails before the device restarts. A failed
 * reception is tried again at once, and then once per period, so a short failure of the radio, or
 * of its supply, does not restart the device. After that many failures, the slow period applies.
 * For a radio that has not worked since the last restart, the device restarts once per hour at
 * most: another restart may still help, and a host gets its answers in between.
 */
#define RADIO_ERRORS_MAX        10U
#define RADIO_RETRY_PERIOD      K_SECONDS(1)
#define RADIO_RETRY_SLOW        K_SECONDS(10)
#define RADIO_RESTART_PERIOD_MS (3600 * MSEC_PER_SEC)

/* Time between two checks that the radio still receives, while the stack leaves it receiving */
#define RX_CHECK_PERIOD K_SECONDS(10)

enum phy_state {
	STATE_IDLE,
	STATE_RX,
	STATE_BG_SCAN,
	STATE_TX,
	STATE_BG_ADV,
	STATE_CONT_TX,
};

/* Modulation settings of a channel class, from the factory settings file */
struct class_settings {
	uint32_t bitrate;
	uint32_t fdev;
	/* Receiver bandwidth on one sideband */
	uint32_t rx_bw;
	/* In bytes, in symbols for the LoRa class */
	uint8_t preamble_len;
	/* Preamble bytes the receiver detects, and the chip errors it tolerates in them */
	uint8_t preamble_detect_len;
	uint8_t preamble_detect_tol;
};

/* Frame handed over by the receive callback to the work queue, its bytes in frame_buf */
struct rx_frame {
	uint16_t len;
	int16_t rssi;
	timer_tick_t timestamp;
	uint32_t session;
};

static const struct device *const radio = DEVICE_DT_GET(RADIO_NODE);

static enum phy_state state = STATE_IDLE;
static bool radio_ready;
static bool rx_active;
/* The stack asked for a reception, which did not start: see rx_fail() */
static bool rx_missing;
/* When to initialize a radio again that is not ready, see radio_init() */
static k_timepoint_t radio_init_time;
/* Whether receptions and transmissions work, see radio_failed() */
static struct radio_health {
	/* Failures in a row */
	uint8_t errors;
	/* One succeeded since the device started */
	bool worked;
} rx_health, tx_health;
/* Uptime from which the device also restarts for a radio that has not worked */
static int64_t radio_restart_time = RADIO_RESTART_PERIOD_MS;
/* The radio stays in standby between operations, see radio_keep_awake() */
static bool radio_awake;
/* The stack asked for sleep, which comes once it is idle, see phy_switch_to_sleep_mode() */
static bool sleep_pending;

static phy_rx_packet_callback_t received_callback;
static phy_tx_packet_callback_t transmitted_callback;

/* Configuration of the channel the radio is set up for */
static channel_id_t current_channel;
static syncword_class_t current_syncword_class;
static struct lora_modem_config_gfsk radio_config;
static struct lora_modem_config radio_lora_config;
/* Which of both the radio is set up with, when it is */
static bool radio_is_lora;
static bool radio_configured;

static struct class_settings settings[4];
/* Modulation of the LoRa class, from the factory settings file as well */
static struct {
	/* Not set if the factory settings are not valid */
	bool valid;
	enum lora_signal_bandwidth bandwidth;
	enum lora_datarate datarate;
	/* Duration of a symbol, as Sub-IoT computes it: see phy_calculate_tx_duration() */
	uint16_t symbol_ms;
} lora_settings;
static int8_t gain_offset;
/* RSSI offset of the factory settings, in dB, which Sub-IoT has the FSK modem of the radio add */
static int8_t rssi_offset;

/* Reception statistics written to the DLL status file */
static uint16_t total_bg;
static uint16_t total_rssi_triggers;
static uint16_t total_fg;
static uint16_t total_succeeded_fg;
static uint8_t write_file_counter;

/*
 * Receptions are numbered, so a frame received for one that has ended since
 * is dropped. The number given to the radio is shifted left by one bit, whose
 * low bit marks background scans, which end with the first frame: the numbers
 * thus wrap around at RX_SESSION_MASK.
 */
#define RX_SESSION_MASK (UINT32_MAX >> 1)
static atomic_t rx_session;
static atomic_t rx_pending;
static struct rx_frame rx_last;

static void rx_work_handler(struct k_work *work);
static K_WORK_DEFINE(rx_work, rx_work_handler);

static void rx_check_handler(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(rx_check_work, rx_check_handler);

static void bg_scan_timeout_handler(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(bg_scan_timeout_work, bg_scan_timeout_handler);

static void cont_tx_stop_handler(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(cont_tx_stop_work, cont_tx_stop_handler);

static void cw_handler(struct k_work *work);
static K_WORK_DEFINE(cw_work, cw_handler);

static void sleep_work_handler(struct k_work *work);
static K_WORK_DEFINE(sleep_work, sleep_work_handler);

/*
 * The first coded bytes of the frame being sent, or the decoded bytes of the last frame
 * received, with the FEC terminator. The radio is half duplex, so they share the memory:
 * every transmission starts with radio_stop(), which ends the reception before the frame
 * is coded. A frame is only decoded into it while rx_pending is clear, see rx_drain_cb(),
 * and rx_work_handler() takes it before it clears rx_pending.
 */
static uint8_t frame_buf[PHY_FRAME_MAX + 3U];

/* Frame being received, decoded into frame_buf as it comes in */
static struct {
	uint16_t pn9;
	/* Coded bytes of the frame, and the ones received so far */
	uint16_t len;
	uint16_t pos;
	uint8_t group[4];
	uint8_t group_len;
	bool fec;
	/* frame_buf still holds the previous frame */
	bool drop;
} rx_stream;

/* Transmission in flight, signaled by the radio when it is over */
static void tx_done_handler(struct k_work *work);
static struct k_poll_signal tx_signal;
static struct k_poll_event tx_event;
static struct k_work_poll tx_done_work;
static bool tx_in_flight;
static uint32_t tx_wait_ms = TX_WAIT_MS;
/* When it is lost, unless it asked for bytes since: bytes on air at the start of the wait */
static k_timepoint_t tx_deadline;
static uint32_t tx_seen;
static hw_radio_packet_t *tx_packet;
static bool cont_tx_stopping;

/* Continuous wave in progress: seconds left, 0 when it has no end */
static struct {
	uint32_t frequency;
	int8_t tx_power;
	bool forever;
	uint16_t remaining_s;
} cw;

/* Background advertising in progress */
static struct {
	uint8_t dll_header[BACKGROUND_DLL_HEADER_LENGTH];
	/* Time from the start of the transmission to the foreground frame, and when it is due */
	timer_tick_t duration;
	timer_tick_t fg_start;
	phy_tx_config_t config;
} bg_adv;

/*
 * The bytes of the transmission in flight, which the radio driver reads as it
 * sends them: preamble bytes and a sync word inserted as data, then a coded
 * frame, and what follows it as the mode says. The driver reads them from its
 * own context, with the transmission started.
 */
enum tx_mode {
	/* One frame */
	TX_MODE_FRAME,
	/* Background frames until the foreground frame is due, then that frame */
	TX_MODE_BG_ADV,
	/* The same frame over and over, back to back, until cont_tx_stopping */
	TX_MODE_CONT,
};

static struct {
	struct sub_iot_phy_coder coder;
	enum tx_mode mode;
	/* Preamble bytes, then sync word bytes, to send before the coded frame */
	uint16_t preamble;
	uint8_t sync_left;
	uint8_t sync[SYNC_WORD_LEN];
	/* Bytes on air since the start, the preamble and sync word of the radio included */
	uint32_t on_air;
	/* Background advertising: start of the transmission, and the frame being sent */
	timer_tick_t start;
	uint8_t bg_frame[BACKGROUND_FRAME_LENGTH];
	/* Set to end the transmission early */
	atomic_t stop;
} tx_stream;

/* Test frames of a continuous transmission, as Sub-IoT sends them */
#define CONT_TX_FEC_LEN 32U
#define CONT_TX_PN9_LEN 63U

static const uint8_t cont_tx_fec_frame[CONT_TX_FEC_LEN] = {
	CONT_TX_FEC_LEN, 0,  1,  2,  3,  4,  5,  6,  7,  8,  9,  10, 11, 12, 13, 14,
	15,		 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30,
};

static const uint8_t cont_tx_pn9_frame[CONT_TX_PN9_LEN] = {
	[0] = CONT_TX_PN9_LEN,
	[1 ... (CONT_TX_PN9_LEN - 1U)] = PREAMBLE_BYTE,
};

static bool is_fec(const channel_id_t *channel)
{
	return channel->channel_header.ch_coding == PHY_CODING_FEC_PN9;
}

static bool is_lora(const channel_id_t *channel)
{
	return channel->channel_header.ch_class == PHY_CLASS_LORA;
}

/* Time on air of a number of bytes, in timer ticks, rounded up */
static timer_tick_t bytes_to_ticks(uint32_t bytes, uint32_t bitrate)
{
	return (timer_tick_t)DIV_ROUND_UP((uint64_t)bytes * BITS_PER_BYTE * TIMER_TICKS_PER_SEC,
					  bitrate);
}

static k_timeout_t timer_ticks_to_timeout(timer_tick_t ticks)
{
	return K_TICKS(DIV_ROUND_UP((uint64_t)ticks * CONFIG_SYS_CLOCK_TICKS_PER_SEC,
				    TIMER_TICKS_PER_SEC));
}

/* Bytes sent in a number of timer ticks, rounded down */
static uint32_t ticks_to_bytes(timer_tick_t ticks, uint32_t bitrate)
{
	return (uint32_t)(((uint64_t)ticks * bitrate) / (BITS_PER_BYTE * TIMER_TICKS_PER_SEC));
}

static uint32_t channel_frequency(const channel_id_t *channel)
{
	uint32_t freq = 433060000U;
	uint32_t spacing_half = 100000U;

	if (channel->channel_header.ch_freq_band == PHY_BAND_868) {
		freq = 863000000U;
	} else if (channel->channel_header.ch_freq_band == PHY_BAND_915) {
		freq = 902000000U;
	}

	if (channel->channel_header.ch_class == PHY_CLASS_LO_RATE) {
		spacing_half = 12500U;
	}

	return freq + (25000U * channel->center_freq_index) + spacing_half;
}

static bool channel_valid(const channel_id_t *channel)
{
	if (is_lora(channel) && !lora_settings.valid) {
		LOG_ERR("No valid LoRa settings");
		return false;
	}

	return true;
}

/*
 * First data byte of a FEC coded frame, from its first four bytes, already
 * de-whitened. The convolutional code of Sub-IoT (constraint length 4, rate
 * 1/2) turns the first two data bytes into 16 symbols of 2 bits, which the
 * interleaver spreads over these 4 bytes: symbol i is in bits 2 * (i / 4) of
 * byte 3 - (i % 4). A Viterbi decoder over these symbols corrects bit errors as
 * the decoder of the whole frame does. Unlike that decoder, this one keeps no
 * state, so it can run in the radio driver context while the stack decodes
 * another frame.
 */
#define FEC_STATES 8U

static const uint8_t fec_symbols[2U * FEC_STATES] = {0, 3, 1, 2, 3, 0, 2, 1,
						     3, 0, 2, 1, 0, 3, 1, 2};

uint8_t sub_iot_phy_fec_first_byte(const uint8_t *data)
{
	/* Path metrics and decoded bits of the paths ending in each encoder state */
	uint8_t cost[FEC_STATES];
	uint16_t path[FEC_STATES] = {0};
	unsigned int best = 0U;

	/* The encoder starts in state 0 */
	cost[0] = 0U;
	for (unsigned int state = 1U; state < FEC_STATES; state++) {
		cost[state] = UINT8_MAX / 2U;
	}

	for (unsigned int i = 0U; i < (4U * FEC_HEADER_LEN); i++) {
		uint8_t symbol = (data[3U - (i % 4U)] >> (2U * (i / 4U))) & 0x03U;
		uint8_t next_cost[FEC_STATES];
		uint16_t next_path[FEC_STATES] = {0};

		memset(next_cost, UINT8_MAX, sizeof(next_cost));

		/* Encoder register: the previous state and the next data bit */
		for (unsigned int reg = 0U; reg < ARRAY_SIZE(fec_symbols); reg++) {
			unsigned int state = reg >> 1;
			unsigned int next = reg % FEC_STATES;
			unsigned int errors = POPCOUNT((unsigned int)(fec_symbols[reg] ^ symbol));
			uint8_t c = cost[state] + (uint8_t)errors;

			if (c < next_cost[next]) {
				next_cost[next] = c;
				next_path[next] = (uint16_t)((path[state] << 1) | (reg & 1U));
			}
		}

		memcpy(cost, next_cost, sizeof(cost));
		memcpy(path, next_path, sizeof(path));
	}

	/* Among equal costs, the state fec_decode() picks: state 0, then the highest */
	for (unsigned int state = FEC_STATES - 1U; state != 0U; state--) {
		if (cost[state] < cost[best]) {
			best = state;
		}
	}

	return (uint8_t)(path[best] >> 8);
}

/* Next state of the PN9 generator of Sub-IoT, 8 bits on */
static uint16_t pn9_next_byte(uint16_t pn9)
{
	for (unsigned int i = 0U; i < BITS_PER_BYTE; i++) {
		pn9 = (uint16_t)(((((pn9 >> 5) ^ pn9) & 1U) << 8) | ((pn9 >> 1) & 0xffU));
	}

	return pn9;
}

void sub_iot_phy_coder_init(struct sub_iot_phy_coder *coder, const uint8_t *data, uint16_t len,
			    bool fec)
{
	*coder = (struct sub_iot_phy_coder){
		.data = data,
		.len = len,
		/* fec_encode() ends with 2 terminator bytes, 3 after an odd number */
		.total = fec ? (len + 2U + (len % 2U)) : len,
		.pn9 = PN9_INITIALIZER,
		.fec = fec,
		.group_pos = sizeof(coder->group),
	};
}

/*
 * Code the next two data bytes into 4 bytes, as fec_encode() does: each bit
 * gives a symbol of 2 bits, and the interleaver puts bits 2k of the 4 bytes of
 * symbols into byte k.
 */
static void coder_fec_group(struct sub_iot_phy_coder *coder)
{
	uint8_t symbols[4] = {0};

	for (unsigned int n = 0U; n < (2U * BITS_PER_BYTE); n++) {
		uint8_t val = (coder->pos < coder->len) ? coder->data[coder->pos] : FEC_TERMINATOR;
		unsigned int bit = (val >> (7U - (n % BITS_PER_BYTE))) & 1U;

		coder->fec_state = (uint8_t)(((coder->fec_state << 1) | bit) & 0x0fU);
		symbols[n / 4U] |=
			(uint8_t)(fec_symbols[coder->fec_state] << (6U - (2U * (n % 4U))));
		if ((n % BITS_PER_BYTE) == (BITS_PER_BYTE - 1U)) {
			coder->pos++;
		}
	}

	for (unsigned int k = 0U; k < sizeof(coder->group); k++) {
		uint8_t byte = 0U;

		for (unsigned int i = 0U; i < ARRAY_SIZE(symbols); i++) {
			byte |= (uint8_t)(((symbols[i] >> (2U * k)) & 0x03U) << (2U * i));
		}

		coder->group[k] = byte;
	}

	coder->group_pos = 0U;
}

size_t sub_iot_phy_coder_read(struct sub_iot_phy_coder *coder, uint8_t *out, size_t size)
{
	size_t n = 0U;
	uint8_t val;

	while (n < size) {
		if (coder->fec) {
			if (coder->group_pos == sizeof(coder->group)) {
				if (coder->pos >= coder->total) {
					break;
				}

				coder_fec_group(coder);
			}

			val = coder->group[coder->group_pos++];
		} else {
			if (coder->pos >= coder->len) {
				break;
			}

			val = coder->data[coder->pos++];
		}

		out[n++] = val ^ (uint8_t)coder->pn9;
		coder->pn9 = pn9_next_byte(coder->pn9);
	}

	return n;
}

/* Get ready to decode a frame of len coded bytes into frame_buf, unless it holds one still */
static void rx_stream_start(bool fec, uint16_t len)
{
	rx_stream.fec = fec;
	rx_stream.len = len;
	rx_stream.pos = 0U;
	rx_stream.group_len = 0U;
	rx_stream.pn9 = PN9_INITIALIZER;
	rx_stream.drop = (atomic_get(&rx_pending) != 0);
	if (fec && !rx_stream.drop) {
		fec_decode_start(frame_buf, len);
	}
}

/*
 * Length of a frame from its first coded bytes, called by the radio driver when
 * a frame starts. Returns its coded length, and gets ready to decode it.
 */
static int frame_len_cb(const struct device *dev, const uint8_t *hdr, size_t hdr_len,
			void *user_data)
{
	uint8_t data[FEC_HEADER_LEN] = {0};
	uint16_t len;
	bool fec = (hdr_len >= FEC_HEADER_LEN);

	ARG_UNUSED(dev);
	ARG_UNUSED(user_data);

	memcpy(data, hdr, MIN(hdr_len, sizeof(data)));
	pn9_encode(data, MIN(hdr_len, sizeof(data)));

	/*
	 * The first data byte, the length, makes the first two FEC words. Frames are
	 * dropped by the bytes the radio reads, as the Sub-IoT driver does.
	 */
	len = (fec ? sub_iot_phy_fec_first_byte(data) : data[0]) + 1U;
	if (fec) {
		len = fec_calculated_decoded_length(len);
	}

	if ((len < PHY_FRAME_MIN) || (len > (fec ? (2U * PHY_FRAME_MAX) : PHY_FRAME_MAX))) {
		return -EMSGSIZE;
	}

	rx_stream_start(fec, len);

	return rx_stream.len;
}

/*
 * Next bytes of the frame being received, called by the radio driver as they
 * come in: de-whitened and decoded into frame_buf with the decoder of Sub-IoT,
 * which decodes them 4 at a time.
 */
static void rx_drain_cb(const struct device *dev, const uint8_t *data, size_t len, void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(user_data);

	if (rx_stream.drop) {
		return;
	}

	for (size_t i = 0U; (i < len) && (rx_stream.pos < rx_stream.len); i++) {
		uint8_t val = data[i] ^ (uint8_t)rx_stream.pn9;

		rx_stream.pn9 = pn9_next_byte(rx_stream.pn9);
		if (!rx_stream.fec) {
			frame_buf[rx_stream.pos] = val;
		} else {
			rx_stream.group[rx_stream.group_len++] = val;
			if (rx_stream.group_len == sizeof(rx_stream.group)) {
				(void)fec_decode_next(rx_stream.group);
				rx_stream.group_len = 0U;
			}
		}

		rx_stream.pos++;
	}
}

/*
 * Receiver bandwidth across both sidebands. The factory settings hold the
 * single-sideband bandwidth the stack needs. The Sub-IoT driver picks the
 * closest filter of the radio, which can be slightly narrower, while the LoRa
 * drivers take the narrowest filter at least as wide as asked for. With a
 * tolerance of 1/32, they pick the filters of the Sub-IoT driver for the
 * default settings on an SX127x.
 */
static uint32_t rx_bandwidth(uint32_t rx_bw)
{
	return 2U * (rx_bw - (rx_bw / 32U));
}

/* Coded length of a background frame */
static size_t bg_frame_coded_len(const channel_id_t *channel)
{
	return is_fec(channel) ? BG_FRAME_FEC_LEN : BACKGROUND_FRAME_LENGTH;
}

/* Time left from the end of the next bytes of background advertising to the foreground frame */
static int32_t bg_adv_left(uint32_t on_air)
{
	const struct class_settings *cls =
		&settings[bg_adv.config.channel_id.channel_header.ch_class];
	/* A tick later for the radio start-up */
	timer_tick_t end = tx_stream.start + bytes_to_ticks(on_air, cls->bitrate) + 1U;

	return (int32_t)(bg_adv.fg_start - end);
}

/*
 * ETA of a background frame ending after the next bytes. It counts down to the
 * end of Tsched, as the first frame of Sub-IoT does: the foreground frame
 * follows the start-up time of a foreground scan of Sub-IoT and Tcalc later,
 * which receivers get as a margin. The later frames of Sub-IoT carry a margin
 * of a few ticks only; devices running Sub-IoT start their foreground scan
 * shortly before the ETA, and miss the frame after the longer start-up of a
 * TCXO without this margin.
 */
static int32_t bg_adv_eta(uint32_t on_air)
{
	return bg_adv_left(on_air) - (int32_t)(BG_ADV_FG_SCAN_STARTUP_TIME + BG_ADV_TCALC);
}

/* Send preamble bytes and a sync word before the frame that comes next */
static void tx_stream_insert(uint16_t preamble, uint16_t sync_word)
{
	tx_stream.preamble = preamble;
	sys_put_be16(sync_word, tx_stream.sync);
	tx_stream.sync_left = SYNC_WORD_LEN;
}

/* Code the background frame announcing an ETA next */
static void tx_stream_bg_frame(uint16_t eta)
{
	uint8_t *frame = tx_stream.bg_frame;

	memcpy(frame, bg_adv.dll_header, BACKGROUND_DLL_HEADER_LENGTH);
	sys_put_be16(eta, &frame[BACKGROUND_DLL_HEADER_LENGTH]);
	sys_put_be16(crc_calculate(frame, 4), &frame[4]);
	sub_iot_phy_coder_init(&tx_stream.coder, frame, BACKGROUND_FRAME_LENGTH,
			       is_fec(&bg_adv.config.channel_id));
}

/*
 * After a background frame: the next background frame if it ends before the
 * foreground frame is due, else the foreground frame, its preamble padded up
 * to its start time.
 */
static void tx_stream_next_bg(void)
{
	const channel_id_t *channel = &bg_adv.config.channel_id;
	const struct class_settings *cls = &settings[channel->channel_header.ch_class];
	uint8_t coding = channel->channel_header.ch_coding;
	uint16_t preamble = BG_PREAMBLE_LEN(channel->channel_header.ch_class);
	int32_t eta = bg_adv_eta(tx_stream.on_air + preamble + SYNC_WORD_LEN +
				 bg_frame_coded_len(channel));
	int32_t left;

	if (eta >= 1) {
		tx_stream_insert(preamble, sync_words[PHY_SYNCWORD_CLASS0][coding]);
		tx_stream_bg_frame((uint16_t)MIN(eta, UINT16_MAX));
		return;
	}

	left = bg_adv_left(tx_stream.on_air);
	if (left > 0) {
		preamble += (uint16_t)MIN(ticks_to_bytes((timer_tick_t)left, cls->bitrate),
					  UINT16_MAX - preamble);
	}

	tx_stream_insert(preamble, sync_words[PHY_SYNCWORD_CLASS1][coding]);
	sub_iot_phy_coder_init(&tx_stream.coder, tx_packet->data, tx_packet->length,
			       is_fec(channel));
	tx_stream.mode = TX_MODE_FRAME;
}

/* Set up what follows a coded frame. Returns false at the end of the transmission. */
static bool tx_stream_next(void)
{
	switch (tx_stream.mode) {
	case TX_MODE_BG_ADV:
		tx_stream_next_bg();
		return true;
	case TX_MODE_CONT:
		if (cont_tx_stopping) {
			return false;
		}

		sub_iot_phy_coder_init(&tx_stream.coder, tx_stream.coder.data, tx_stream.coder.len,
				       tx_stream.coder.fec);
		return true;
	default:
		return false;
	}
}

/* Next bytes of the transmission. Returns their number, less than size at its end. */
static size_t tx_stream_read(uint8_t *out, size_t size)
{
	size_t n = 0U;
	size_t len;

	while (n < size) {
		if (tx_stream.preamble > 0U) {
			len = MIN(tx_stream.preamble, size - n);
			memset(&out[n], PREAMBLE_BYTE, len);
			tx_stream.preamble -= (uint16_t)len;
		} else if (tx_stream.sync_left > 0U) {
			len = 1U;
			out[n] = tx_stream.sync[SYNC_WORD_LEN - tx_stream.sync_left];
			tx_stream.sync_left--;
		} else {
			len = sub_iot_phy_coder_read(&tx_stream.coder, &out[n], size - n);
			if ((len == 0U) && !tx_stream_next()) {
				break;
			}
		}

		n += len;
		tx_stream.on_air += len;
	}

	return n;
}

/* Start a transmission of the bytes of tx_stream, after the coder is set up */
static void tx_stream_start(enum tx_mode mode)
{
	tx_stream.mode = mode;
	tx_stream.preamble = 0U;
	tx_stream.sync_left = 0U;
	tx_stream.on_air = radio_config.preamble_len + SYNC_WORD_LEN;
	atomic_clear(&tx_stream.stop);
}

/*
 * Next bytes of the transmission in flight, called by the radio driver as it
 * sends them. A transmission the stack stops ends with the bytes the radio
 * has already.
 */
static int tx_fill_cb(const struct device *dev, uint8_t *buf, size_t size, void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(user_data);

	if (atomic_get(&tx_stream.stop) != 0) {
		return 0;
	}

	return (int)tx_stream_read(buf, size);
}

/* Transmit power for an EIRP, or the last one for a reception, see radio_configure() */
static int8_t radio_tx_power(bool tx, eirp_t eirp)
{
	if (!tx) {
		return radio_is_lora ? radio_lora_config.tx_power : radio_config.tx_power;
	}

	return CLAMP(eirp - gain_offset, EIRP_MIN, EIRP_MAX);
}

/*
 * The radio does not support a configuration or the length of a frame: neither another attempt nor
 * a restart helps, as the factory settings the configuration comes from can be in an EEPROM
 */
static bool radio_refused(int err)
{
	return (err == -EINVAL) || (err == -ENOTSUP);
}

/*
 * Count a reception or a transmission that failed. The driver resets a radio that fails before it
 * uses it again. When that does not help either, the device restarts. When the radio does not work
 * after that, the device goes on without it, and tries it again from time to time. Only much later
 * it restarts again, see RADIO_RESTART_PERIOD_MS.
 */
static void radio_failed(struct radio_health *health, int err)
{
	if (radio_refused(err)) {
		return;
	}

	/* The radio may have lost its settings */
	radio_configured = false;

	if (health->errors < RADIO_ERRORS_MAX) {
		health->errors++;
	}

	if ((health->errors == RADIO_ERRORS_MAX) &&
	    (health->worked || (k_uptime_get() >= radio_restart_time))) {
		LOG_ERR("Radio keeps failing");
		health->worked = false;
		radio_restart_time = k_uptime_get() + RADIO_RESTART_PERIOD_MS;
		sub_iot_restart();
	}
}

static void radio_succeeded(struct radio_health *health)
{
	health->errors = 0U;
	health->worked = true;
}

/*
 * Whether the radio can be used. Its initialization can fail at boot, while the supply rises or on
 * a glitch of the bus: it is then initialized again when the stack needs it.
 */
static bool radio_init(void)
{
	if (radio_ready) {
		return true;
	}

	if (!device_is_ready(radio) && sys_timepoint_expired(radio_init_time)) {
		LOG_WRN("Radio %s not ready, initializing it again", radio->name);
		radio_init_time = sys_timepoint_calc(RADIO_RETRY_SLOW);
		if (device_init(radio) < 0) {
			radio_failed(&rx_health, -ENODEV);
		}
	}

	radio_ready = device_is_ready(radio);

	return radio_ready;
}

/* Set the radio up for the LoRa channel class, as Sub-IoT does */
static int radio_configure_lora(const channel_id_t *channel, bool tx, eirp_t eirp,
				uint16_t preamble_len)
{
	struct lora_modem_config config;
	int err;

	(void)memset(&config, 0, sizeof(config));
	config.frequency = channel_frequency(channel);
	config.bandwidth = lora_settings.bandwidth;
	config.datarate = lora_settings.datarate;
	config.coding_rate = CR_4_5;
	config.preamble_len = preamble_len;
	config.tx_power = radio_tx_power(tx, eirp);
	config.tx = tx;
	config.packet_crc_disable = true;

	if (radio_configured && radio_is_lora &&
	    (memcmp(&config, &radio_lora_config, sizeof(config)) == 0)) {
		return 0;
	}

	err = lora_config(radio, &config);
	if (err < 0) {
		LOG_ERR("Radio configuration failed (%d)", err);
		radio_configured = false;
		return err;
	}

	(void)memcpy(&radio_lora_config, &config, sizeof(config));
	radio_is_lora = true;
	radio_configured = true;

	return 0;
}

/*
 * Set the radio up. A configuration identical to the current one is not
 * applied again. Must be called with the radio stopped.
 */
static int radio_configure(const channel_id_t *channel, syncword_class_t syncword_class, bool tx,
			   eirp_t eirp, uint16_t preamble_len, uint8_t fixed_len)
{
	const struct class_settings *cls = &settings[channel->channel_header.ch_class];
	uint16_t sync_word = sync_words[syncword_class][channel->channel_header.ch_coding];
	struct lora_modem_config_gfsk config;
	int err;

	current_channel = *channel;
	current_syncword_class = syncword_class;

	if (is_lora(channel)) {
		return radio_configure_lora(channel, tx, eirp, preamble_len);
	}

	/* Padding included, for the comparison with the configuration applied */
	(void)memset(&config, 0, sizeof(config));
	config.frequency = channel_frequency(channel);
	config.bitrate = cls->bitrate;
	config.freq_deviation =
		(channel->channel_header.ch_coding == PHY_CODING_CW) ? 0U : cls->fdev;
	config.bandwidth = rx_bandwidth(cls->rx_bw);
	config.pulse_shape = LORA_GFSK_PULSE_SHAPE_BT_0_5;
	sys_put_be16(sync_word, config.sync_word);
	config.sync_word_len = SYNC_WORD_LEN;
	config.preamble_len = MIN(preamble_len, LORA_GFSK_PREAMBLE_MAX);
	config.preamble_detect_len = cls->preamble_detect_len;
	config.preamble_detect_tol = MIN(cls->preamble_detect_tol, PREAMBLE_DETECT_TOL_MAX);
	/*
	 * A reception does not use it. It keeps the last one, so that the driver does not write
	 * the power settings again between each reception and transmission.
	 */
	config.tx_power = radio_tx_power(tx, eirp);
	config.tx = tx;
	config.whitening = false;
	config.packet_crc_disable = true;

	if (fixed_len > 0U) {
		config.fixed_len = true;
		config.payload_len = fixed_len;
	} else {
		config.packet_len_cb = frame_len_cb;
		config.packet_len_hdr = is_fec(channel) ? FEC_HEADER_LEN : 1U;
		config.tx_fill_cb = tx ? tx_fill_cb : NULL;
		config.rx_drain_cb = tx ? NULL : rx_drain_cb;
	}

	if (radio_configured && !radio_is_lora &&
	    (memcmp(&config, &radio_config, sizeof(config)) == 0)) {
		return 0;
	}

	err = lora_config_gfsk(radio, &config);
	if (err < 0) {
		LOG_ERR("Radio configuration failed (%d)", err);
		radio_configured = false;
		return err;
	}

	(void)memcpy(&radio_config, &config, sizeof(config));
	radio_is_lora = false;
	radio_configured = true;

	return 0;
}

/* Number of the current reception */
static uint32_t rx_session_get(void)
{
	return (uint32_t)atomic_get(&rx_session) & RX_SESSION_MASK;
}

/*
 * The end of a transmission does not come. The radio stays busy with it, as the LoRa API cannot
 * abort a transmission: only a restart helps.
 */
static void tx_lost(void)
{
	LOG_ERR("Transmission does not end");
	sub_iot_restart();
}

/*
 * Wait for the end of a transmission the stack is no longer interested in,
 * without reporting it: the data link layer removes its callback this way.
 */
static void radio_wait_tx(void)
{
	struct k_poll_event event =
		K_POLL_EVENT_INITIALIZER(K_POLL_TYPE_SIGNAL, K_POLL_MODE_NOTIFY_ONLY, &tx_signal);
	k_timepoint_t end = sys_timepoint_calc(K_MSEC(tx_wait_ms));

	if (!tx_in_flight) {
		return;
	}

	/*
	 * A raised signal only wakes up the first event polling it: take the
	 * completion work off the signal first. If the work is queued already,
	 * the signal is raised and the wait ends right away. The work then
	 * finds nothing in flight when it runs.
	 */
	(void)k_work_poll_cancel(&tx_done_work);

	while (k_poll(&event, 1, K_MSEC(TX_WAIT_SLICE_MS)) != 0) {
		if (sys_timepoint_expired(end)) {
			tx_lost();
			break;
		}

		hw_watchdog_feed();
	}

	tx_in_flight = false;
}

/* Stop the reception or wait for the end of the transmission in progress */
static void radio_stop(void)
{
	atomic_inc(&rx_session);
	rx_missing = false;

	if (rx_active) {
		(void)lora_recv_async(radio, NULL, NULL);
		rx_active = false;
	}

	(void)k_work_cancel_delayable(&bg_scan_timeout_work);
	atomic_set(&tx_stream.stop, 1);
	radio_wait_tx();
}

/*
 * Keep the radio in standby between operations, its TCXO running: from an operation the
 * physical layer stops to the one it starts next, and from a sleep the stack asks for until
 * the stack is idle (see phy_switch_to_sleep_mode()). The radio then starts the next
 * operation at once, as the Sub-IoT driver does, which never waits for the TCXO.
 */
static void radio_keep_awake(bool enable)
{
	sleep_pending = false;
	if (radio_ready && (radio_awake != enable)) {
		radio_awake = enable;
		(void)lora_keep_awake(radio, enable);

		/* Configured again after it slept: the driver calibrates a LoRa receiver then */
		if (!enable && radio_is_lora) {
			radio_configured = false;
		}
	}
}

/*
 * Decode a LoRa packet into frame_buf. Nothing but its length tells the frames on a channel
 * apart: LoRa packets carry no DASH7 sync word. Returns false for a packet that is no frame of
 * the kind the stack waits for.
 */
static bool rx_lora_packet(const struct device *dev, uint8_t *data, uint16_t size)
{
	bool fec = is_fec(&current_channel);
	size_t hdr_len = fec ? FEC_HEADER_LEN : 1U;
	int len;

	if (size < hdr_len) {
		return false;
	}

	/*
	 * The length Sub-IoT computes for a frame with FEC leaves out the last coded bytes of one
	 * with an odd number of bytes. They hold nothing but the trellis terminator.
	 */
	len = frame_len_cb(dev, data, hdr_len, NULL);
	if ((len < 0) || ((size != len) && (!fec || (size != (len + FEC_ODD_EXTRA_LEN))))) {
		return false;
	}

	rx_drain_cb(dev, data, size, NULL);

	return true;
}

static int16_t rssi_correct(int16_t rssi)
{
	return radio_is_lora ? rssi : (rssi + rssi_offset);
}

static void radio_rx_cb(const struct device *dev, uint8_t *data, uint16_t size, int16_t rssi,
			int8_t snr, void *user_data)
{
	uint32_t session = POINTER_TO_UINT(user_data);
	uint32_t timestamp;

	ARG_UNUSED(snr);

	if ((session >> 1) != rx_session_get()) {
		return;
	}

	/* Before decoding, as the Sub-IoT driver takes it on reception */
	timestamp = timer_get_counter_value();

	if (radio_is_lora) {
		if (!rx_lora_packet(dev, data, size)) {
			return;
		}
	} else if (radio_config.fixed_len) {
		/* A background frame has a fixed length, the radio has all of it */
		rx_stream_start(is_fec(&current_channel), size);
		rx_drain_cb(dev, data, size, NULL);
	}

	/*
	 * One frame waits for the work queue at a time. A background scan ends with its first
	 * frame, the work queue stops it: the frames it receives meanwhile are dropped silently.
	 */
	if (rx_stream.drop || (rx_stream.pos < rx_stream.len) || !atomic_cas(&rx_pending, 0, 1)) {
		if ((session & BIT(0)) == 0U) {
			/* Not logged higher: the line would delay the frames that follow */
			LOG_DBG("Frame dropped, the previous one is not processed yet");
		}
		return;
	}

	rx_last.len = MIN(rx_stream.fec ? (rx_stream.len / 2U) : rx_stream.len, PHY_FRAME_MAX);
	rx_last.rssi = rssi_correct(rssi);
	rx_last.timestamp = timestamp;
	rx_last.session = session >> 1;

	(void)k_work_submit_to_queue(&sub_iot_work_q, &rx_work);
}

static int radio_start_rx(bool bg_scan)
{
	uint32_t session = (rx_session_get() << 1) | (bg_scan ? 1U : 0U);
	int err;

	err = lora_recv_async(radio, radio_rx_cb, UINT_TO_POINTER(session));
	if (err < 0) {
		LOG_ERR("Reception not started (%d)", err);
		/* Not refused, see radio_refused(): the driver took the configuration */
		return -EIO;
	}

	rx_active = true;

	return 0;
}

/*
 * Signal strength on the channel the radio receives on, right after the reception has started. The
 * driver waits until the receiver has settled, see lora_rssi().
 */
static int16_t radio_read_rssi(void)
{
	int16_t rssi = HW_RSSI_INVALID;
	int err;

	err = lora_rssi(radio, &rssi);
	if (err < 0) {
		LOG_ERR("RSSI not read (%d)", err);
		radio_failed(&rx_health, err);
		return HW_RSSI_INVALID;
	}

	radio_succeeded(&rx_health);

	return rssi_correct(rssi);
}

/* Have tx_done_handler() run once tx_signal is raised, or when the transmission is lost */
static void radio_watch_tx(void)
{
	tx_in_flight = true;
	tx_seen = tx_stream.on_air;
	tx_deadline = sys_timepoint_calc(K_MSEC(tx_wait_ms));
	tx_event = (struct k_poll_event)K_POLL_EVENT_INITIALIZER(
		K_POLL_TYPE_SIGNAL, K_POLL_MODE_NOTIFY_ONLY, &tx_signal);

	/*
	 * Fails when the completion work of an earlier transmission is queued
	 * already: that run then waits for this transmission.
	 */
	(void)k_work_poll_submit_to_queue(&sub_iot_work_q, &tx_done_work, &tx_event, 1,
					  sys_timepoint_timeout(tx_deadline));
}

/* Send the bytes of tx_stream, after tx_stream_start() */
static int radio_send(void)
{
	const struct sub_iot_phy_coder *coder = &tx_stream.coder;
	size_t len;
	int err;

	/* The driver sends a LoRa packet as it gets it, without asking for more bytes */
	if (radio_is_lora && ((coder->total * (coder->fec ? 2U : 1U)) > LORA_FRAME_MAX)) {
		LOG_WRN("Frame of %u bytes too long for a LoRa packet", coder->len);
		return -ENOTSUP;
	}

	/* The driver copies them, and asks for the next ones from tx_fill_cb() */
	len = tx_stream_read(frame_buf, TX_START_MAX);

	k_poll_signal_reset(&tx_signal);

	err = lora_send_async(radio, frame_buf, len, &tx_signal);
	if (err < 0) {
		LOG_ERR("Transmission not started (%d)", err);
		/* The driver took the configuration, only the length can be refused */
		return (err == -ENOTSUP) ? err : -EIO;
	}

	tx_wait_ms = TX_WAIT_MS + (2U * lora_airtime(radio, radio_is_lora ? len : TX_HELD_MAX));
	radio_watch_tx();

	return 0;
}

/*
 * End a transmission that did not start, for example because the radio failed, or
 * because the frame is too long: some radios, and LoRa on all of them, cannot
 * send more than 255 bytes in one packet, and refuse it with -ENOTSUP. The data
 * link layer asserts that a transmission starts, and only expects its end. So it
 * ends as one that fails later does, from the work queue: see tx_done_handler().
 */
static void radio_refuse_tx(int err)
{
	(void)k_poll_signal_raise(&tx_signal, err);
	radio_watch_tx();
}

/* This write never reaches an EEPROM or flash, see dll_stats_find() in storage.c */
static void status_write(void)
{
	uint16_t bg_trigger_ratio;
	uint16_t scan_timeout_ratio;
	uint8_t buffer[4];

	write_file_counter++;
	if (write_file_counter < 100U) {
		return;
	}

	write_file_counter = 0;
	bg_trigger_ratio = (total_bg > 0U) ? ((1024U * total_rssi_triggers) / total_bg) : 0U;
	scan_timeout_ratio =
		(total_fg > 0U) ? ((1024U * (total_fg - total_succeeded_fg)) / total_fg) : 0U;

	sys_put_be16(bg_trigger_ratio, &buffer[0]);
	sys_put_be16(scan_timeout_ratio, &buffer[2]);
	(void)d7ap_fs_write_file(D7A_FILE_DLL_STATUS_FILE_ID, 8, buffer, sizeof(buffer), ROOT_AUTH);
}

/* LoRa modulation of the factory settings, the bandwidth in Hz */
static void lora_settings_set(uint32_t bandwidth, uint8_t datarate)
{
	/* Bandwidths of an SX127x, of which Sub-IoT takes the closest */
	static const struct {
		uint32_t hz;
		enum lora_signal_bandwidth bandwidth;
	} bandwidths[] = {
		{7800U, BW_7_KHZ},     {10400U, BW_10_KHZ},   {15600U, BW_15_KHZ},
		{20800U, BW_20_KHZ},   {31250U, BW_31_KHZ},   {41700U, BW_41_KHZ},
		{62500U, BW_62_KHZ},   {125000U, BW_125_KHZ}, {250000U, BW_250_KHZ},
		{500000U, BW_500_KHZ},
	};
	uint32_t closest = UINT32_MAX;

	lora_settings.valid = (bandwidth != 0U) && IN_RANGE(datarate, SF_7, SF_12);
	lora_settings.symbol_ms = 1U;
	if (!lora_settings.valid) {
		LOG_WRN("LoRa settings %u Hz, SF%u not supported", bandwidth, datarate);
		return;
	}

	ARRAY_FOR_EACH_PTR(bandwidths, bw) {
		uint32_t diff = (bandwidth > bw->hz) ? (bandwidth - bw->hz) : (bw->hz - bandwidth);

		if (diff < closest) {
			closest = diff;
			lora_settings.bandwidth = bw->bandwidth;
		}
	}

	lora_settings.datarate = (enum lora_datarate)datarate;
	/* A shorter one would give frames that take no time */
	lora_settings.symbol_ms = MAX((BIT(datarate) * MSEC_PER_SEC) / bandwidth, 1U);
}

static void fact_settings_file_change_callback(uint8_t file_id)
{
	uint8_t data[D7A_FILE_FACTORY_SETTINGS_SIZE];
	uint32_t length = sizeof(data);

	ARG_UNUSED(file_id);

	if (d7ap_fs_read_file(D7A_FILE_FACTORY_SETTINGS_FILE_ID, 0, data, &length, ROOT_AUTH) !=
	    0) {
		LOG_ERR("Factory settings not read");
		return;
	}

	gain_offset = (int8_t)data[0];
	settings[PHY_CLASS_LO_RATE].rx_bw = sys_get_be32(&data[1]);
	settings[PHY_CLASS_NORMAL_RATE].rx_bw = sys_get_be32(&data[5]);
	settings[PHY_CLASS_HI_RATE].rx_bw = sys_get_be32(&data[9]);
	settings[PHY_CLASS_LO_RATE].bitrate = sys_get_be32(&data[13]);
	settings[PHY_CLASS_LO_RATE].fdev = sys_get_be32(&data[17]);
	settings[PHY_CLASS_NORMAL_RATE].bitrate = sys_get_be32(&data[21]);
	settings[PHY_CLASS_NORMAL_RATE].fdev = sys_get_be32(&data[25]);
	settings[PHY_CLASS_HI_RATE].bitrate = sys_get_be32(&data[29]);
	settings[PHY_CLASS_HI_RATE].fdev = sys_get_be32(&data[33]);
	settings[PHY_CLASS_LO_RATE].preamble_len = data[37];
	settings[PHY_CLASS_NORMAL_RATE].preamble_len = data[38];
	settings[PHY_CLASS_HI_RATE].preamble_len = data[39];
	settings[PHY_CLASS_LO_RATE].preamble_detect_len = data[40];
	settings[PHY_CLASS_NORMAL_RATE].preamble_detect_len = data[41];
	settings[PHY_CLASS_HI_RATE].preamble_detect_len = data[42];
	settings[PHY_CLASS_LO_RATE].preamble_detect_tol = data[43];
	settings[PHY_CLASS_NORMAL_RATE].preamble_detect_tol = data[44];
	settings[PHY_CLASS_HI_RATE].preamble_detect_tol = data[45];
	settings[PHY_CLASS_LORA].preamble_len = LORA_PREAMBLE_LEN;
	lora_settings_set(sys_get_be32(&data[48]), data[52]);
	/*
	 * RSSI smoothing (46) has no equivalent in the LoRa driver API. The
	 * preamble tolerance of the high rate class is also used for the
	 * transmission duration, as Sub-IoT does.
	 */
	if (data[46] != RSSI_SMOOTHING_DEFAULT) {
		LOG_WRN("RSSI smoothing %u not supported", data[46]);
	}

	/*
	 * Sub-IoT writes the RSSI offset to a field of the radio, 5 bits in
	 * two's complement, which the radio adds to the RSSI: add it here
	 * instead.
	 */
	rssi_offset = (int8_t)sign_extend(data[47] & 0x1FU, 4);

	/* Apply them at the next configuration */
	radio_configured = false;

	/* The radio may accept these, for the reception it refused with the previous ones */
	if (rx_missing) {
		(void)k_work_reschedule_for_queue(&sub_iot_work_q, &rx_check_work, K_NO_WAIT);
	}
}

bool phy_radio_channel_ids_equal(const channel_id_t *a, const channel_id_t *b)
{
	return (a->channel_header_raw == b->channel_header_raw) &&
	       (a->center_freq_index == b->center_freq_index);
}

/*
 * Transmission duration in timer ticks, computed exactly as Sub-IoT does, as it
 * sets the timeouts that requests carry on air: its factors of 1.2, 6.9 and
 * 20.8 bytes per millisecond, done here in tenths of bytes, approximate the
 * bytes per tick of 1/1024 s.
 */
uint16_t phy_calculate_tx_duration(phy_channel_class_t channel_class, phy_coding_t ch_coding,
				   uint16_t packet_length, bool payload_only)
{
	uint32_t len = packet_length;
	uint32_t rate_x10 = 60U;
	uint32_t symbols;

	if (ch_coding == PHY_CODING_FEC_PN9) {
		len = fec_calculated_decoded_length(len);
	}

	if (!payload_only) {
		len += SYNC_WORD_LEN;
	}

	switch (channel_class) {
	case PHY_CLASS_LORA:
		/* An estimate for SF9, somewhat short of the time on air */
		symbols = LORA_PREAMBLE_LEN + 8U + (((2U * (len + 1U)) / 9U) * 5U);
		return (uint16_t)MIN(symbols * lora_settings.symbol_ms, UINT16_MAX);
	case PHY_CLASS_LO_RATE:
		if (!payload_only) {
			len += settings[PHY_CLASS_LO_RATE].preamble_len;
		}
		rate_x10 = 12U;
		break;
	case PHY_CLASS_NORMAL_RATE:
		if (!payload_only) {
			len += settings[PHY_CLASS_NORMAL_RATE].preamble_len;
		}
		rate_x10 = 69U;
		break;
	case PHY_CLASS_HI_RATE:
		if (!payload_only) {
			len += settings[PHY_CLASS_HI_RATE].preamble_detect_tol;
		}
		rate_x10 = 208U;
		break;
	default:
		break;
	}

	return (uint16_t)(DIV_ROUND_UP(len * 10U, rate_x10) + 1U);
}

void phy_switch_to_standby_mode(void)
{
	radio_keep_awake(true);
	radio_stop();
	state = STATE_IDLE;
}

/*
 * Let the radio sleep once the stack is idle, unless it started an operation since it asked
 * for sleep. The work the stack has queued runs first, and this item after it again.
 */
static void sleep_work_handler(struct k_work *work)
{
	if (!sleep_pending) {
		return;
	}

	if (sub_iot_sched_busy()) {
		(void)k_work_submit_to_queue(&sub_iot_work_q, work);
		return;
	}

	radio_keep_awake(false);
}

/*
 * The radio stops, and sleeps once the stack has no task or expired timer event left to run.
 * An operation the stack starts meanwhile finds the radio awake. The Sub-IoT driver sleeps
 * here too, but never waits for the TCXO when it wakes, and the stack asks for sleep right
 * before operations: before every transmission and its CCA, and to stop a scan. Responses,
 * and the dormant request of a dialog extension within the listen time announced, start
 * as early as with Sub-IoT this way.
 */
void phy_switch_to_sleep_mode(void)
{
	radio_stop();
	state = STATE_IDLE;
	sleep_pending = true;
	(void)k_work_submit_to_queue(&sub_iot_work_q, &sleep_work);
}

error_t hw_radio_set_idle(void)
{
	(void)k_work_cancel_delayable(&cont_tx_stop_work);
	phy_switch_to_sleep_mode();

	return SUCCESS;
}

void hw_radio_stop(void)
{
	(void)hw_radio_set_idle();
}

void hw_radio_set_tx_power(int8_t eirp)
{
	/* The transmit power is set for every transmission, from its configuration */
	ARG_UNUSED(eirp);
}

error_t phy_init(void)
{
	state = STATE_IDLE;
	radio_ready = false;
	radio_configured = false;
	k_poll_signal_init(&tx_signal);
	k_work_poll_init(&tx_done_work, tx_done_handler);

	fact_settings_file_change_callback(D7A_FILE_FACTORY_SETTINGS_FILE_ID);
	(void)d7ap_fs_register_file_modified_callback(D7A_FILE_FACTORY_SETTINGS_FILE_ID,
						      fact_settings_file_change_callback);

	if (!radio_init()) {
		LOG_ERR("Radio %s not ready", radio->name);
		return FAIL;
	}

	return SUCCESS;
}

error_t phy_stop(void)
{
	(void)d7ap_fs_unregister_file_modified_callback(D7A_FILE_FACTORY_SETTINGS_FILE_ID);
	(void)hw_radio_set_idle();

	return SUCCESS;
}

/*
 * A reception did not start. The data link layer does not expect it: it would wait for frames for
 * ever when it scans all the time. So the radio is tried again until it receives, or until the
 * stack stops the reception or starts another operation, see radio_stop(). A reception that the
 * radio refuses waits for other factory settings instead.
 */
static void rx_fail(const channel_id_t *channel, syncword_class_t syncword_class, int err)
{
	k_timeout_t delay = K_NO_WAIT;

	phy_switch_to_sleep_mode();
	current_channel = *channel;
	current_syncword_class = syncword_class;
	rx_missing = true;

	if (radio_refused(err)) {
		return;
	}

	if (rx_health.errors == RADIO_ERRORS_MAX) {
		delay = RADIO_RETRY_SLOW;
	} else if ((rx_health.errors > 1U) || !radio_ready) {
		delay = RADIO_RETRY_PERIOD;
	}

	(void)k_work_reschedule_for_queue(&sub_iot_work_q, &rx_check_work, delay);
}

error_t phy_start_rx(channel_id_t *channel, syncword_class_t syncword_class,
		     phy_rx_packet_callback_t rx_cb)
{
	int err;

	received_callback = rx_cb;

	if (!radio_init()) {
		rx_fail(channel, syncword_class, -ENODEV);
		return EOFF;
	}

	/* As in Sub-IoT, a reception asked for while transmitting is not started */
	if ((state == STATE_TX) || (state == STATE_BG_ADV)) {
		return SUCCESS;
	}

	radio_keep_awake(true);
	radio_stop();

	if (!channel_valid(channel)) {
		rx_fail(channel, syncword_class, -EINVAL);
		return EINVAL;
	}

	err = radio_configure(channel, syncword_class, false, 0,
			      settings[channel->channel_header.ch_class].preamble_len, 0);
	if (err == 0) {
		total_fg++;
		err = radio_start_rx(false);
	}

	if (err < 0) {
		radio_failed(&rx_health, err);
		rx_fail(channel, syncword_class, err);
		return FAIL;
	}

	state = STATE_RX;
	(void)k_work_reschedule_for_queue(&sub_iot_work_q, &rx_check_work, RX_CHECK_PERIOD);
	LOG_DBG("RX on %u Hz, sync word class %u", channel_frequency(channel), syncword_class);

	/* While receiving: a response can come before the file is written */
	status_write();

	return SUCCESS;
}

/*
 * Start the reception again that did not start, or that stopped without the driver telling. The
 * RSSI can only be read while the radio receives. The work item is not cancelled with the
 * reception: it does nothing then.
 */
static void rx_check_handler(struct k_work *work)
{
	channel_id_t channel = current_channel;

	ARG_UNUSED(work);

	if (state == STATE_RX) {
		if (radio_read_rssi() != HW_RSSI_INVALID) {
			(void)k_work_reschedule_for_queue(&sub_iot_work_q, &rx_check_work,
							  RX_CHECK_PERIOD);
			return;
		}

		LOG_WRN("Reception stopped, starting it again");
	} else if (!rx_missing) {
		return;
	}

	(void)phy_start_rx(&channel, current_syncword_class, received_callback);
}

error_t phy_stop_rx(void)
{
	phy_switch_to_sleep_mode();

	return SUCCESS;
}

error_t phy_start_energy_scan(channel_id_t *channel, rssi_valid_callback_t rssi_cb,
			      int16_t scan_duration)
{
	int16_t rssi = HW_RSSI_INVALID;
	int err;

	ARG_UNUSED(scan_duration);

	/* The DLL waits for the callback: an invalid RSSI fails its CCA, which it then retries */
	if (!radio_init() || !channel_valid(channel)) {
		rssi_cb(HW_RSSI_INVALID);
		return radio_ready ? EINVAL : EOFF;
	}

	radio_keep_awake(true);
	radio_stop();
	state = STATE_IDLE;

	err = radio_configure(channel, current_syncword_class, false, 0,
			      settings[channel->channel_header.ch_class].preamble_len, 0);
	if (err == 0) {
		err = radio_start_rx(false);
	}

	if (err == 0) {
		rssi = radio_read_rssi();
		radio_stop();
	} else {
		radio_failed(&rx_health, err);
	}

	LOG_DBG("Energy scan: %d dBm", rssi);
	rssi_cb(rssi);

	return SUCCESS;
}

error_t phy_start_background_scan(phy_rx_config_t *config, phy_rx_packet_callback_t rx_cb)
{
	const channel_id_t *channel = &config->channel_id;
	uint8_t frame_len = (uint8_t)bg_frame_coded_len(channel);
	int16_t rssi;
	int err;

	received_callback = rx_cb;

	if (!radio_init()) {
		return EOFF;
	}

	if (!channel_valid(channel)) {
		return EINVAL;
	}

	if (is_lora(channel)) {
		LOG_WRN_ONCE("No background scan with LoRa: scan continuously instead");
		return EINVAL;
	}

	radio_stop();

	err = radio_configure(channel, PHY_SYNCWORD_CLASS0, false, 0,
			      settings[channel->channel_header.ch_class].preamble_len, frame_len);
	if (err == 0) {
		err = radio_start_rx(true);
	}

	if (err < 0) {
		/* The upper layer scans again at the next Tsched */
		phy_switch_to_sleep_mode();
		radio_failed(&rx_health, err);
		return FAIL;
	}

	state = STATE_BG_SCAN;
	total_bg++;

	/* Stop right away when there is no signal on the channel */
	rssi = radio_read_rssi();
	if (rssi == HW_RSSI_INVALID) {
		phy_switch_to_sleep_mode();
		return FAIL;
	}

	if (rssi <= config->rssi_thr) {
		LOG_DBG("RSSI %d dBm below %d dBm, scan stopped", rssi, config->rssi_thr);
		phy_switch_to_sleep_mode();
		/* The upper layer updates its energy detection threshold with it */
		config->rssi_thr = rssi;
		return FAIL;
	}

	config->rssi_thr = rssi;
	total_rssi_triggers++;
	status_write();

	/* The sync word must come within the scan timeout */
	(void)k_work_schedule_for_queue(
		&sub_iot_work_q, &bg_scan_timeout_work,
		timer_ticks_to_timeout(bg_scan_timeout[channel->channel_header.ch_class] +
				       BG_SCAN_TIMEOUT_MARGIN));

	return SUCCESS;
}

static void bg_scan_timeout_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	if (state == STATE_BG_SCAN) {
		LOG_DBG("Background scan timeout");
		phy_switch_to_sleep_mode();
	}
}

static void rx_work_handler(struct k_work *work)
{
	hw_radio_packet_t *hw_packet;
	packet_t *packet;

	ARG_UNUSED(work);

	/* Dropped if the reception ended meanwhile */
	if ((rx_last.session != rx_session_get()) ||
	    ((state != STATE_RX) && (state != STATE_BG_SCAN))) {
		atomic_clear(&rx_pending);
		return;
	}

	radio_succeeded(&rx_health);

	packet = packet_queue_alloc_packet();
	if (packet == NULL) {
		LOG_ERR("No packet buffer, frame dropped");
		atomic_clear(&rx_pending);
		return;
	}

	hw_packet = &packet->hw_radio_packet;
	memcpy(hw_packet->data, frame_buf, rx_last.len);
	hw_packet->length = rx_last.len;
	hw_packet->rx_meta.timestamp = rx_last.timestamp;
	hw_packet->rx_meta.rssi = rx_last.rssi;
	hw_packet->rx_meta.lqi = 0;
	hw_packet->rx_meta.crc_status = HW_CRC_UNAVAILABLE;

	if (state == STATE_BG_SCAN) {
		/*
		 * Ends the reception, the frames received since are dropped. The upper layer may
		 * drop this one too: the radio sleeps once the stack is idle, unless the stack
		 * starts an operation. It stays awake until then.
		 */
		radio_keep_awake(true);
		phy_switch_to_sleep_mode();
	}

	atomic_clear(&rx_pending);

	if (current_syncword_class == PHY_SYNCWORD_CLASS0) {
		packet->type = BACKGROUND_ADV;
		hw_packet->length = BACKGROUND_FRAME_LENGTH;
	} else {
		hw_packet->length = hw_packet->data[0] + 1U;
		total_succeeded_fg++;
	}

	packet->phy_config.rx.syncword_class = current_syncword_class;
	packet->phy_config.rx.channel_id = current_channel;

	LOG_DBG("RX %u bytes, %d dBm", hw_packet->length, hw_packet->rx_meta.rssi);

	/* A foreground scan goes on until the upper layer stops it */
	received_callback(packet);
}

/* Report the end of the transmission of tx_packet to the upper layer */
static void tx_end(void)
{
	state = STATE_IDLE;
	tx_packet->tx_meta.timestamp = timer_get_counter_value();
	transmitted_callback(packet_queue_find_packet(tx_packet));
}

error_t phy_send_packet(hw_radio_packet_t *packet, phy_tx_config_t *config,
			phy_tx_packet_callback_t tx_callback)
{
	int err = -EINVAL;

	transmitted_callback = tx_callback;

	if (!radio_init()) {
		return EOFF;
	}

	if (packet->length == 0U) {
		return ESIZE;
	}

	radio_keep_awake(true);
	radio_stop();
	tx_packet = packet;
	state = STATE_TX;

	if (channel_valid(&config->channel_id)) {
		err = radio_configure(
			&config->channel_id, config->syncword_class, true, config->eirp,
			settings[config->channel_id.channel_header.ch_class].preamble_len, 0);
	}

	if (err == 0) {
		sub_iot_phy_coder_init(&tx_stream.coder, packet->data, packet->length,
				       is_fec(&config->channel_id));
		tx_stream_start(TX_MODE_FRAME);
		err = radio_send();
	}

	/* The upper layer cannot handle that a frame is not accepted: it gets lost instead */
	if (err < 0) {
		radio_refuse_tx(err);
		return SUCCESS;
	}

	LOG_DBG("TX %u bytes on %u Hz", packet->length, channel_frequency(&config->channel_id));

	return SUCCESS;
}

/*
 * Start background advertising: background frames until the foreground frame
 * is due, then that frame, in one transmission. If no background frame fits,
 * only the foreground frame, its preamble stretched to its start time.
 */
static int bg_adv_start(void)
{
	const channel_id_t *channel = &bg_adv.config.channel_id;
	const struct class_settings *cls = &settings[channel->channel_header.ch_class];
	uint32_t padding = 0U;
	int32_t eta;
	int err;

	err = radio_configure(channel, PHY_SYNCWORD_CLASS0, true, bg_adv.config.eirp,
			      cls->preamble_len, 0);
	if (err < 0) {
		return err;
	}

	sub_iot_phy_coder_init(&tx_stream.coder, NULL, 0U, false);
	tx_stream_start(TX_MODE_BG_ADV);
	/* From here on, the time the radio took to be set up does not shorten the flood */
	tx_stream.start = timer_get_counter_value();
	bg_adv.fg_start = tx_stream.start + bg_adv.duration;
	eta = bg_adv_eta(tx_stream.on_air + bg_frame_coded_len(channel));
	if (eta >= 1) {
		tx_stream_bg_frame((uint16_t)MIN(eta, UINT16_MAX));
		return radio_send();
	}

	if ((int32_t)(bg_adv.fg_start - tx_stream.start) > 0) {
		padding = ticks_to_bytes(bg_adv.fg_start - tx_stream.start, cls->bitrate);
	}

	err = radio_configure(channel, PHY_SYNCWORD_CLASS1, true, bg_adv.config.eirp,
			      (uint16_t)MIN(cls->preamble_len + padding, LORA_GFSK_PREAMBLE_MAX),
			      0);
	if (err < 0) {
		return err;
	}

	sub_iot_phy_coder_init(&tx_stream.coder, tx_packet->data, tx_packet->length,
			       is_fec(channel));
	tx_stream_start(TX_MODE_FRAME);

	return radio_send();
}

error_t phy_send_packet_with_advertising(hw_radio_packet_t *packet, phy_tx_config_t *config,
					 uint8_t dll_header_bg_frame[2], uint16_t eta,
					 phy_tx_packet_callback_t tx_callback)
{
	const channel_id_t *channel = &config->channel_id;
	uint16_t bg_duration;
	int err;

	transmitted_callback = tx_callback;

	if (!radio_init()) {
		return EOFF;
	}

	radio_keep_awake(true);
	radio_stop();

	memcpy(bg_adv.dll_header, dll_header_bg_frame, BACKGROUND_DLL_HEADER_LENGTH);
	bg_adv.config = *config;
	current_channel = *channel;
	tx_packet = packet;
	state = STATE_BG_ADV;

	if (is_lora(channel)) {
		LOG_WRN("Devices cannot be woken up with LoRa, frame not sent");
		radio_refuse_tx(-ENOTSUP);
		return SUCCESS;
	}

	/*
	 * Tadv = Tsched + 2 * Ttx + Tfg_startup + Tcalc. A background scan that starts within a
	 * background frame needs the whole next one. With a single Ttx, as Sub-IoT, the last one
	 * can start before a device has scanned: up to 23 ms before, at the low rate with FEC.
	 */
	bg_duration = phy_calculate_tx_duration(channel->channel_header.ch_class,
						channel->channel_header.ch_coding,
						BACKGROUND_FRAME_LENGTH, false);
	bg_adv.duration = eta + (2U * bg_duration) + BG_ADV_FG_SCAN_STARTUP_TIME + BG_ADV_TCALC;

	/* As in phy_send_packet(), a frame that is not sent gets lost */
	err = bg_adv_start();
	if (err < 0) {
		radio_refuse_tx(err);
	}

	return SUCCESS;
}

static void cont_tx_end(void)
{
	state = STATE_IDLE;

	if (transmitted_callback != NULL) {
		transmitted_callback(NULL);
	}
}

/* A continuous transmission that did not start ends at once, the radio asleep again */
static void cont_tx_fail(void)
{
	phy_switch_to_sleep_mode();
	cont_tx_end();
}

static void cont_tx_stop_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	/* The frame on air is the last one */
	if (state == STATE_CONT_TX) {
		cont_tx_stopping = true;
	}
}

/*
 * Sends the next chunk of a continuous wave, until its time is over or the
 * stack stops the radio. The carrier drops for the time the driver takes to
 * restart it between chunks.
 */
static void cw_handler(struct k_work *work)
{
	uint16_t chunk = CW_CHUNK_S;
	int err;

	if (state != STATE_CONT_TX) {
		return;
	}

	/* A chunk blocks the stack, and an answer on the serial port takes many tasks */
	if (sub_iot_sched_busy()) {
		(void)k_work_submit_to_queue(&sub_iot_work_q, work);
		return;
	}

	if (!cw.forever) {
		chunk = MIN(chunk, cw.remaining_s);
	}

	err = lora_test_cw(radio, cw.frequency, cw.tx_power, chunk);
	if (err < 0) {
		LOG_ERR("Continuous wave failed (%d)", err);
		cont_tx_end();
		return;
	}

	if (!cw.forever) {
		cw.remaining_s -= chunk;
		if (cw.remaining_s == 0U) {
			cont_tx_end();
			return;
		}
	}

	(void)k_work_submit_to_queue(&sub_iot_work_q, work);
}

/* Send the test frame of a continuous transmission, back to back with GFSK, once with LoRa */
static int cont_tx_send(void)
{
	if (is_fec(&current_channel)) {
		sub_iot_phy_coder_init(&tx_stream.coder, cont_tx_fec_frame, CONT_TX_FEC_LEN, true);
	} else {
		sub_iot_phy_coder_init(&tx_stream.coder, cont_tx_pn9_frame, CONT_TX_PN9_LEN, false);
	}

	tx_stream_start(radio_is_lora ? TX_MODE_FRAME : TX_MODE_CONT);

	return radio_send();
}

void phy_continuous_tx(phy_tx_config_t const *tx_cfg, uint8_t time_period,
		       phy_tx_packet_callback_t tx_cb)
{
	const channel_id_t *channel = &tx_cfg->channel_id;

	transmitted_callback = tx_cb;

	if (!radio_init() || !channel_valid(channel)) {
		cont_tx_fail();
		return;
	}

	radio_keep_awake(true);
	radio_stop();
	state = STATE_IDLE;

	if (channel->channel_header.ch_coding == PHY_CODING_CW) {
		/* An unmodulated carrier, see cw_handler() */
		cw.frequency = channel_frequency(channel);
		cw.tx_power = CLAMP(tx_cfg->eirp - gain_offset, EIRP_MIN, EIRP_MAX);
		cw.forever = (time_period == 0U);
		cw.remaining_s = time_period;
		radio_configured = false;
		state = STATE_CONT_TX;
		(void)k_work_submit_to_queue(&sub_iot_work_q, &cw_work);
		return;
	}

	if (radio_configure(channel, tx_cfg->syncword_class, true, tx_cfg->eirp,
			    settings[channel->channel_header.ch_class].preamble_len, 0) < 0) {
		cont_tx_fail();
		return;
	}

	cont_tx_stopping = false;
	if (cont_tx_send() < 0) {
		cont_tx_fail();
		return;
	}

	state = STATE_CONT_TX;
	if (time_period > 0U) {
		(void)k_work_schedule_for_queue(&sub_iot_work_q, &cont_tx_stop_work,
						K_SECONDS(time_period));
	}
}

static void tx_done_handler(struct k_work *work)
{
	unsigned int signaled;
	int result;

	ARG_UNUSED(work);

	if (!tx_in_flight) {
		return;
	}

	k_poll_signal_check(&tx_signal, &signaled, &result);
	if (signaled == 0U) {
		/* Run for an earlier transmission, or this one goes on: wait for its end */
		if (!sys_timepoint_expired(tx_deadline) || (tx_stream.on_air != tx_seen)) {
			radio_watch_tx();
			return;
		}

		tx_lost();
		result = -ETIMEDOUT;
	}

	tx_in_flight = false;
	if (result < 0) {
		LOG_ERR("Transmission failed (%d)", result);
		radio_failed(&tx_health, result);
	} else {
		radio_succeeded(&tx_health);
	}

	switch (state) {
	case STATE_TX:
	case STATE_BG_ADV:
		/*
		 * A failed one is reported as sent too, as a frame lost on air, so
		 * the data link layer goes on: the requester retries or times out.
		 */
		LOG_DBG("TX done");
		tx_end();
		break;
	case STATE_CONT_TX:
		/* A LoRa packet holds one frame: the next packet follows it */
		if (!radio_is_lora || cont_tx_stopping || (result < 0) || (cont_tx_send() < 0)) {
			cont_tx_end();
		}

		break;
	default:
		/*
		 * Transmission the stack gave up on: the data link layer stops the
		 * radio to remove its callback, as with the Sub-IoT drivers.
		 */
		break;
	}
}
