/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The emulators of the SX1276 and of the SX1262, whichever a radio of the devicetree is. The
 * back-ends of both take the same arguments.
 */

#ifndef SUB_IOT_ZEPHYR_TESTS_STACK_SRC_RADIO_EMUL_H_
#define SUB_IOT_ZEPHYR_TESTS_STACK_SRC_RADIO_EMUL_H_

#include <zephyr/devicetree.h>
#include <zephyr/drivers/emul.h>
#include <zephyr/drivers/lora/sx126x_emul.h>
#include <zephyr/drivers/lora/sx127x_emul.h>

/* The DASH7 radio */
#define RADIO_NODE      DT_ALIAS(lora0)
#define RADIO_IS_SX1262 DT_NODE_HAS_COMPAT(RADIO_NODE, semtech_sx1262)

/* The radio at the other end of the link, of the other kind, driven by the test */
#define PEER_NODE DT_ALIAS(peer_radio)

#if RADIO_IS_SX1262
#define RADIO_EMUL(fn) sx126x_emul_##fn
#define PEER_EMUL(fn)  sx127x_emul_##fn

#define RADIO_MODE_SLEEP   SX126X_EMUL_MODE_SLEEP
/* Its TCXO runs */
#define RADIO_MODE_STANDBY SX126X_EMUL_MODE_STDBY_XOSC
#define RADIO_MODE_RX      SX126X_EMUL_MODE_RX
#define RADIO_MODE_TX      SX126X_EMUL_MODE_TX
#else
#define RADIO_EMUL(fn) sx127x_emul_##fn
#define PEER_EMUL(fn)  sx126x_emul_##fn

#define RADIO_MODE_SLEEP   SX127X_EMUL_MODE_SLEEP
#define RADIO_MODE_STANDBY SX127X_EMUL_MODE_STANDBY
#define RADIO_MODE_RX      SX127X_EMUL_MODE_RX
#define RADIO_MODE_TX      SX127X_EMUL_MODE_TX
#endif

/* The radio sends no more than 255 bytes in a packet, and its driver says so */
#define RADIO_TX_LEN_LIMITED (RADIO_IS_SX1262 && !IS_ENABLED(CONFIG_LORA_SX126X_NATIVE_LONG_TX))

#endif /* SUB_IOT_ZEPHYR_TESTS_STACK_SRC_RADIO_EMUL_H_ */
