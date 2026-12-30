/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Test of the coding of frames in platform/phy.c against the Sub-IoT encoders and decoder:
 * the decoding of the length of FEC coded frames, which the radio driver does from the first
 * 4 bytes of a frame, and the coder that codes frames while they are sent.
 */

#include <string.h>

#include <zephyr/sys/util.h>
#include <zephyr/ztest.h>

#include "fec.h"
#include "pn9.h"

#include "common.h"
#include "sub_iot_platform.h"

#define HEADER_BITS (4U * 8U)

/* Frame of 4 data bytes, 12 bytes once coded */
#define DATA_LEN  4U
#define CODED_LEN 12U

/* Second data bytes coded with each length, they change the symbols of the header */
static const uint8_t second_bytes[] = {0x00, 0xff, 0x5a, 0xa5};

static struct {
	unsigned int frames;
	unsigned int encode_errors;
	unsigned int wrong;
	unsigned int mismatch;
	uint8_t first_wrong;
} fec_results;

static void flip(uint8_t *data, unsigned int bit)
{
	data[bit / 8U] ^= BIT(bit % 8U);
}

static void check_frame(const uint8_t *coded, uint8_t len)
{
	uint8_t frame[CODED_LEN];
	uint8_t header_len = sub_iot_phy_fec_first_byte(coded);

	/* The decoder of the whole frame decodes in place */
	memcpy(frame, coded, sizeof(frame));
	(void)fec_decode_packet(frame, sizeof(frame), sizeof(frame));

	fec_results.frames++;
	if (header_len != len) {
		if (fec_results.wrong == 0U) {
			fec_results.first_wrong = len;
		}
		fec_results.wrong++;
	}
	if (header_len != frame[0]) {
		fec_results.mismatch++;
	}
}

/* Runs on the stack, the only user of the FEC coder */
static void check_all_lengths(void *arg)
{
	ARG_UNUSED(arg);

	memset(&fec_results, 0, sizeof(fec_results));

	for (unsigned int len = 0U; len <= UINT8_MAX; len++) {
		ARRAY_FOR_EACH(second_bytes, i) {
			uint8_t coded[CODED_LEN] = {(uint8_t)len, second_bytes[i], 0x12, 0x34};
			uint8_t corrupted[CODED_LEN];

			if (fec_encode(coded, DATA_LEN) != CODED_LEN) {
				fec_results.encode_errors++;
				continue;
			}

			check_frame(coded, (uint8_t)len);

			/* Every single and double bit error of the header */
			for (unsigned int a = 0U; a < HEADER_BITS; a++) {
				memcpy(corrupted, coded, sizeof(corrupted));
				flip(corrupted, a);
				check_frame(corrupted, (uint8_t)len);

				for (unsigned int b = a + 1U; b < HEADER_BITS; b++) {
					flip(corrupted, b);
					check_frame(corrupted, (uint8_t)len);
					flip(corrupted, b);
				}
			}
		}
	}
}

ZTEST(sub_iot_fec, test_header_length)
{
	zassert_ok(run_on_stack(check_all_lengths, NULL));

	zassert_equal(fec_results.encode_errors, 0U);
	zassert_equal(fec_results.frames,
		      (UINT8_MAX + 1U) * ARRAY_SIZE(second_bytes) *
			      (1U + HEADER_BITS + ((HEADER_BITS * (HEADER_BITS - 1U)) / 2U)));
	zassert_equal(fec_results.wrong, 0U, "%u lengths decoded wrong, first one %u",
		      fec_results.wrong, fec_results.first_wrong);
	zassert_equal(fec_results.mismatch, 0U,
		      "%u lengths differ from the decoder of the whole frame",
		      fec_results.mismatch);
}

/*
 * A header whose paths tie: the lowest final state gives 5, fec_decode() takes the highest
 * and gives 15
 */
static const uint8_t tie_header[CODED_LEN] = {0x00, 0x04, 0x5a, 0x66};
static uint8_t tie_results[2];

static void check_tie(void *arg)
{
	uint8_t frame[CODED_LEN];

	ARG_UNUSED(arg);

	memcpy(frame, tie_header, sizeof(frame));
	(void)fec_decode_packet(frame, sizeof(frame), sizeof(frame));
	tie_results[0] = sub_iot_phy_fec_first_byte(tie_header);
	tie_results[1] = frame[0];
}

/* Equal path costs are broken as the decoder of the whole frame breaks them */
ZTEST(sub_iot_fec, test_header_length_tie)
{
	zassert_ok(run_on_stack(check_tie, NULL));

	zassert_equal(tie_results[1], 15U);
	zassert_equal(tie_results[0], tie_results[1]);
}

/* Headers with 3 or 4 bit errors tried, picked at random */
#define MANY_ERRORS_FRAMES 100000U

/*
 * Headers with more bit errors than the code corrects: the length can be wrong, but it
 * must be the one the decoder of the whole frame finds, which reports it to the stack
 */
static void check_many_errors(void *arg)
{
	uint32_t random_state = 1U;

	ARG_UNUSED(arg);

	memset(&fec_results, 0, sizeof(fec_results));

	for (unsigned int n = 0U; n < MANY_ERRORS_FRAMES; n++) {
		uint8_t coded[CODED_LEN] = {(uint8_t)n, second_bytes[n % ARRAY_SIZE(second_bytes)],
					    0x12, 0x34};
		uint32_t flipped = 0U;
		unsigned int errors = 3U + (n % 2U);

		if (fec_encode(coded, DATA_LEN) != CODED_LEN) {
			fec_results.encode_errors++;
			continue;
		}

		while (POPCOUNT(flipped) < errors) {
			random_state = (random_state * 1103515245U) + 12345U;
			flipped |= BIT((random_state >> 16) % HEADER_BITS);
		}

		for (unsigned int bit = 0U; bit < HEADER_BITS; bit++) {
			if ((flipped & BIT(bit)) != 0U) {
				flip(coded, bit);
			}
		}

		check_frame(coded, (uint8_t)n);
	}
}

ZTEST(sub_iot_fec, test_header_length_many_errors)
{
	zassert_ok(run_on_stack(check_many_errors, NULL));

	zassert_equal(fec_results.encode_errors, 0U);
	zassert_equal(fec_results.frames, MANY_ERRORS_FRAMES);
	zassert_equal(fec_results.mismatch, 0U,
		      "%u lengths differ from the decoder of the whole frame",
		      fec_results.mismatch);
}

/* Largest frame whose coded form fits in the 255 bytes of a radio frame */
#define FEC_FRAME_MAX 124U

static struct {
	unsigned int wrong_length;
	unsigned int wrong_data;
	uint8_t first_wrong;
} coded_results;

static void check_coded_lengths(void *arg)
{
	uint8_t data[FEC_FRAME_MAX];
	uint8_t buf[256];

	ARG_UNUSED(arg);
	memset(&coded_results, 0, sizeof(coded_results));

	for (unsigned int len = 1U; len <= FEC_FRAME_MAX; len++) {
		uint16_t coded_len;

		for (unsigned int i = 0U; i < len; i++) {
			data[i] = (uint8_t)((len * 31U) + (i * 7U));
		}

		memcpy(buf, data, len);
		coded_len = fec_encode(buf, len);
		/* An odd number of bytes ends with a 3-byte terminator, the last 4 coded bytes */
		if (fec_calculated_decoded_length(len) != coded_len - ((len % 2U) * 4U)) {
			if (coded_results.wrong_length == 0U) {
				coded_results.first_wrong = len;
			}
			coded_results.wrong_length++;
			continue;
		}

		/* Decoded from the bytes the receiver reads only */
		coded_len = fec_calculated_decoded_length(len);
		(void)fec_decode_packet(buf, coded_len, coded_len);
		if (memcmp(buf, data, len) != 0) {
			coded_results.wrong_data++;
		}
	}
}

/*
 * The coded length the receiver reads, as Sub-IoT computes it for its timeouts too: all the
 * encoder writes for an even number of bytes, all but the end of the terminator for an odd
 * one, which still decodes to the frame
 */
ZTEST(sub_iot_fec, test_coded_length)
{
	zassert_ok(run_on_stack(check_coded_lengths, NULL));

	zassert_equal(fec_calculated_decoded_length(FEC_FRAME_MAX), 252U);
	zassert_equal(fec_calculated_decoded_length(FEC_FRAME_MAX + 1U), 252U);
	zassert_equal(fec_calculated_decoded_length(FEC_FRAME_MAX + 2U), 256U);
	zassert_equal(coded_results.wrong_length, 0U, "%u lengths coded wrong, first one %u",
		      coded_results.wrong_length, coded_results.first_wrong);
	zassert_equal(coded_results.wrong_data, 0U, "%u frames decoded wrong",
		      coded_results.wrong_data);
}

/*
 * Longest frame the Sub-IoT FEC encoder codes in one go: it appends up to 3 terminator
 * bytes to the frame in its buffer of 256 bytes
 */
#define FEC_ENCODE_MAX 253U

/* Longest D7A frame, length byte included */
#define FRAME_MAX 256U

/* Sizes of the reads from the coder, as the radio driver asks for bytes */
static const uint8_t read_sizes[] = {1U, 3U, 7U, 32U, 64U};

static struct {
	unsigned int frames;
	unsigned int wrong_length;
	unsigned int wrong_data;
	uint16_t first_wrong;
	uint16_t longest_fec_len;
} coder_results;

/* Read a whole frame from the coder, in reads of changing sizes */
static size_t read_coder(struct sub_iot_phy_coder *coder, uint8_t *out, size_t size)
{
	size_t len = 0U;
	size_t got;
	unsigned int i = 0U;

	do {
		size_t want = MIN(read_sizes[i % ARRAY_SIZE(read_sizes)], size - len);

		got = sub_iot_phy_coder_read(coder, &out[len], want);
		len += got;
		i++;
		if (got < want) {
			break;
		}
	} while (len < size);

	return len;
}

static void check_coder(void *arg)
{
	static uint8_t data[FRAME_MAX];
	static uint8_t expected[2U * (FRAME_MAX + 3U)];
	static uint8_t coded[2U * (FRAME_MAX + 3U) + 1U];
	struct sub_iot_phy_coder coder;

	ARG_UNUSED(arg);
	memset(&coder_results, 0, sizeof(coder_results));

	for (unsigned int fec = 0U; fec <= 1U; fec++) {
		unsigned int max = fec ? FEC_ENCODE_MAX : FRAME_MAX;

		for (unsigned int len = 1U; len <= max; len++) {
			uint16_t expected_len = len;
			size_t coded_len;

			for (unsigned int i = 0U; i < len; i++) {
				data[i] = (uint8_t)((len * 13U) + (i * 29U) + fec);
			}

			memcpy(expected, data, len);
			if (fec) {
				expected_len = fec_encode(expected, len);
			}

			pn9_encode(expected, expected_len);

			sub_iot_phy_coder_init(&coder, data, len, fec);
			coded_len = read_coder(&coder, coded, sizeof(coded));
			coder_results.frames++;
			if ((coded_len != expected_len) ||
			    (memcmp(coded, expected, expected_len) != 0)) {
				if ((coder_results.wrong_length + coder_results.wrong_data) == 0U) {
					coder_results.first_wrong = len;
				}

				if (coded_len != expected_len) {
					coder_results.wrong_length++;
				} else {
					coder_results.wrong_data++;
				}
			}
		}
	}

	/* The longest frame, beyond the Sub-IoT encoder */
	sub_iot_phy_coder_init(&coder, data, FRAME_MAX, true);
	coder_results.longest_fec_len = read_coder(&coder, coded, sizeof(coded));
}

/* Frames coded while they are sent are the frames the Sub-IoT encoders code */
ZTEST(sub_iot_fec, test_coder)
{
	zassert_ok(run_on_stack(check_coder, NULL));

	zassert_equal(coder_results.frames, FEC_ENCODE_MAX + FRAME_MAX);
	zassert_equal(coder_results.wrong_length, 0U, "%u lengths wrong, first frame of %u bytes",
		      coder_results.wrong_length, coder_results.first_wrong);
	zassert_equal(coder_results.wrong_data, 0U, "%u frames wrong, first one of %u bytes",
		      coder_results.wrong_data, coder_results.first_wrong);
	zassert_equal(coder_results.longest_fec_len, fec_calculated_decoded_length(FRAME_MAX));
}

ZTEST_SUITE(sub_iot_fec, NULL, NULL, NULL, NULL, NULL);
