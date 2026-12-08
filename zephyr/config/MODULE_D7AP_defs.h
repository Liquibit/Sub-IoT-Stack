/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
 * SPDX-License-Identifier: Apache-2.0
 */

/* Sub-IoT D7AP module settings, derived from Kconfig. */

#ifndef SUB_IOT_ZEPHYR_CONFIG_MODULE_D7AP_DEFS_H_
#define SUB_IOT_ZEPHYR_CONFIG_MODULE_D7AP_DEFS_H_

#include <zephyr/autoconf.h>
#include <zephyr/devicetree.h>
#include <zephyr/sys/util.h>

#define MODULE_D7AP_MAX_CLIENT_COUNT         CONFIG_SUB_IOT_D7AP_MAX_CLIENT_COUNT
#define MODULE_D7AP_MAX_SESSION_COUNT        CONFIG_SUB_IOT_D7AP_MAX_SESSION_COUNT
#define MODULE_D7AP_MAX_REQUEST_COUNT        2
#define MODULE_D7AP_PACKET_QUEUE_SIZE        CONFIG_SUB_IOT_D7AP_PACKET_QUEUE_SIZE
#define MODULE_D7AP_FIFO_COMMAND_BUFFER_SIZE CONFIG_SUB_IOT_D7AP_FIFO_COMMAND_BUFFER_SIZE
#define MODULE_D7AP_FIFO_MAX_REQUESTS_COUNT  CONFIG_SUB_IOT_D7AP_FIFO_MAX_REQUESTS_COUNT

/*
 * Time from the start of a foreground scan until the radio receives, in timer ticks of 1/1024 s,
 * the TCXO start-up of the radio included. Sub-IoT sets 3, which the default gives without a
 * TCXO start-up time; the 5 ms of a CMWX1ZZABZ module make it 8.
 */
#define FG_SCAN_STARTUP_TIME                                                                       \
	DIV_ROUND_UP((CONFIG_SUB_IOT_D7AP_FG_SCAN_STARTUP_MS +                                     \
		      DT_PROP_OR(DT_ALIAS(lora0), tcxo_power_startup_delay_ms, 0)) *               \
			     1024,                                                                 \
		     1000)

/*
 * The start-up time background advertising leaves receivers, without a TCXO start-up time: 3 by
 * default, with which floods last as long as with Sub-IoT. Receivers start their scan early by
 * their own start-up time, FG_SCAN_STARTUP_TIME.
 */
#define BG_ADV_FG_SCAN_STARTUP_TIME                                                                \
	DIV_ROUND_UP(CONFIG_SUB_IOT_D7AP_FG_SCAN_STARTUP_MS * 1024, 1000)

#ifdef CONFIG_SUB_IOT_D7AP_NLS
#define MODULE_D7AP_NLS_ENABLED
#endif
#ifdef CONFIG_SUB_IOT_D7AP_ENGINEERING_MODE
#define MODULE_D7AP_EM_ENABLED
#endif
#ifdef CONFIG_SUB_IOT_LOG_DLL
#define MODULE_D7AP_DLL_LOG_ENABLED
#endif
#ifdef CONFIG_SUB_IOT_LOG_FWK
#define MODULE_D7AP_FWK_LOG_ENABLED
#endif
#ifdef CONFIG_SUB_IOT_LOG_NWL
#define MODULE_D7AP_NP_LOG_ENABLED
#endif
#ifdef CONFIG_SUB_IOT_LOG_TRANS
#define MODULE_D7AP_TP_LOG_ENABLED
#endif
#ifdef CONFIG_SUB_IOT_LOG_SESSION
#define MODULE_D7AP_SP_LOG_ENABLED
#endif
#ifdef CONFIG_SUB_IOT_LOG_D7AP
#define MODULE_D7AP_LOG_ENABLED
#endif
#ifdef CONFIG_SUB_IOT_LOG_PACKET
#define MODULE_D7AP_PACKET_LOG_ENABLED
#endif
#ifdef CONFIG_SUB_IOT_LOG_EM
#define MODULE_D7AP_EM_LOG_ENABLED
#endif

#endif /* SUB_IOT_ZEPHYR_CONFIG_MODULE_D7AP_DEFS_H_ */
