# SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.28.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(sub_iot_stack)

target_sources(app PRIVATE
  src/main.c
  src/test_atomic.c
  src/test_fs.c
  src/test_sched.c
  src/test_timer.c
)

if(CONFIG_SUB_IOT_D7AP)
  target_sources(app PRIVATE src/test_fec.c src/test_phy.c)
  # Internal interfaces of the D7AP layers and of the physical layer, see src/test_phy.c and
  # src/test_fec.c
  target_include_directories(app PRIVATE
    ${ZEPHYR_SUB_IOT_MODULE_DIR}/stack/modules/alp
    ${ZEPHYR_SUB_IOT_MODULE_DIR}/stack/modules/d7ap
    ${ZEPHYR_SUB_IOT_CMAKE_DIR}/platform
  )
endif()

if(CONFIG_SUB_IOT_MODEM_INTERFACE)
  target_sources(app PRIVATE src/test_uart.c)
endif()

if(CONFIG_SUB_IOT_FS_STORAGE_EEPROM)
  target_sources(app PRIVATE src/test_storage.c)
  # Internal interfaces of the Sub-IoT platform layer, see src/storage_internal.h
  target_include_directories(app PRIVATE ${ZEPHYR_SUB_IOT_CMAKE_DIR}/platform)
endif()
