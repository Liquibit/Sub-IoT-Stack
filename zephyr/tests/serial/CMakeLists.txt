# SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.28.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(sub_iot_serial)

if(TEST_NO_UART)
  target_sources(app PRIVATE src/test_no_uart.c)
elseif(TEST_ALP)
  target_sources(app PRIVATE src/test_alp.c src/copy_lock.c)
  # Internal interface of the physical layer
  target_include_directories(app PRIVATE ${ZEPHYR_SUB_IOT_MODULE_DIR}/stack/modules/d7ap)
else()
  target_sources(app PRIVATE src/main.c src/copy_lock.c)
endif()

if(NOT TEST_NO_UART)
  # The copies made with the interrupts locked, see src/copy_lock.c
  target_link_options(app PUBLIC
    -Wl,--wrap=fifo_put
    -Wl,--wrap=fifo_pop
    -Wl,--wrap=fifo_peek
  )
endif()
