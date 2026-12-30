DASH7 gateway
#############

Receive DASH7 messages and forward them to a host over a serial interface.

Overview
********

This sample implements a DASH7 gateway with the `Sub-IoT <../../README.rst>`__ module. The gateway
listens continuously on access class 0x01, which the sensor nodes, such as the `sensor_push
<../sensor_push/README.rst>`__ sample, address their messages to. It acknowledges the received
messages, and forwards their ALP commands to a host over the UART selected by the
``zephyr,sub-iot-uart`` chosen node. The host can also send ALP commands to the gateway, as with the
`modem <../modem/README.rst>`__ sample.

The LED of the ``led0`` alias, when present, blinks for every received command.

Requirements
************

* A board whose ``lora0`` devicetree alias is a radio that the `Sub-IoT <../../README.rst>`__ module
  supports, such as ``b_l072z_lrwan1`` or ``lora_e5_dev_board``, or ``native_sim`` with the emulated
  transceiver.

Building and Running
********************

.. code-block:: console

   west build -b b_l072z_lrwan1 modules/lib/sub-iot/zephyr/samples/gateway
   west flash

On the ``lora_e5_dev_board``, the UART to the host is the USB-C port, and the console is LPUART1, on
pins PC1 (TX) and PC0 (RX). The board has no EEPROM: the file system is stored in the last 16 KiB of
the flash. The CPU stops while a flash page is erased, for about 22 ms, and a command that the host
sends at that moment can get lost: a host should repeat a command that is not answered.

Several ``native_sim`` instances share a simulated radio channel when they are started with the same
``--sx127x-air-nodes`` option, each with its own ``--sx127x-air-id``, EEPROM file and entropy
``--seed``, so that the nodes draw different random numbers. For example, to run the gateway
together with the `sensor_push <../sensor_push/README.rst>`__ sample:

.. code-block:: console

   ./build-gateway/zephyr/zephyr.exe --rt --sx127x-air-nodes=2 --sx127x-air-id=0 \
       --device_id=1 --seed=1 --eeprom=gateway.bin
   ./build-sensor/zephyr/zephyr.exe --rt --sx127x-air-nodes=2 --sx127x-air-id=1 \
       --device_id=2 --seed=2 --eeprom=sensor.bin

Sample Output
=============

.. code-block:: console

   <inf> gateway: DASH7 gateway ready
   <inf> gateway: Command received from interface 0xd7
