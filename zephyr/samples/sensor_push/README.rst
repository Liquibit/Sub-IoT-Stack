DASH7 or LoRaWAN sensor push
############################

Periodically push a measurement to the DASH7 gateways in range, or to a LoRaWAN network.

Overview
********

This sample uses the `Sub-IoT <../../README.rst>`__ module to send a measurement to the DASH7
gateways listening on access class 0x01, such as the `gateway <../gateway/README.rst>`__ sample,
every ``CONFIG_SAMPLE_SENSOR_PUSH_INTERVAL`` seconds. The measurement is the die temperature when
the board has a ``die-temp0`` alias, and a counter otherwise. It is sent as the content of file 0x40
in an ALP command, with a request for an acknowledgment. The sample logs whether each push was
acknowledged.

The first push goes to all the gateways in range. The next ones go to the gateway that received it
best, until that one no longer answers.

Between the transmissions, the transceiver is in its sleep mode.

With ``overlay-lorawan.conf``, the same ALP command is sent over LoRaWAN, as a confirmed uplink on
port 2, instead of DASH7 (see `LoRaWAN <../../README.rst#lorawan>`__). The first push joins the
network with over-the-air activation and is reported as not acknowledged; the next ones are sent.
The sample logs the device EUI and stores the join EUI and application key defined at the top of
``src/main.c`` in the LoRaWAN keys file: replace them with the keys registered for the device in the
network server.

Requirements
************

* A board whose ``lora0`` devicetree alias is a radio that the `Sub-IoT <../../README.rst>`__ module
  supports, such as ``b_l072z_lrwan1`` or ``lora_e5_dev_board``, or ``native_sim`` with the emulated
  transceiver.
* A DASH7 gateway in range, such as the `gateway <../gateway/README.rst>`__ sample, or a LoRaWAN
  gateway and network server for the LoRaWAN variant.

Building and Running
********************

.. code-block:: console

   west build -b b_l072z_lrwan1 modules/lib/sub-iot/zephyr/samples/sensor_push
   west flash

See the `gateway <../gateway/README.rst>`__ sample to run both samples on ``native_sim``.

Build the LoRaWAN variant with:

.. code-block:: console

   west build -b b_l072z_lrwan1 modules/lib/sub-iot/zephyr/samples/sensor_push -- -DEXTRA_CONF_FILE=overlay-lorawan.conf
   west flash

The overlay uses the native LoRaWAN stack, with the AES tables of Mbed TLS in flash and only the
PSA key slots that the stack uses, so that it fits in the 20 KiB of RAM of the STM32L072. Use
``overlay-lorawan-loramac-node.conf`` instead for the LoRaMac-node backend, with which the network
can adapt the data rate of the device.

Low Power
=========

On ``lora_e5_dev_board``, the sample leaves the switched 3.3 V and 5 V rails off. Build it with
``overlay-low-power.conf`` to enter the Stop 2 mode of the microcontroller between the transmissions
(see `Power consumption <../../README.rst#power-consumption>`__). The console and the log are then
disabled: follow the measurements on the gateway.

.. code-block:: console

   west build -b lora_e5_dev_board modules/lib/sub-iot/zephyr/samples/sensor_push -- -DEXTRA_CONF_FILE=overlay-low-power.conf
   west flash

A debugger cannot attach in Stop 2, unless it connects while the board is held in reset.

Sample Output
=============

.. code-block:: console

   <inf> sensor_push: DASH7 sensor ready
   <inf> sensor_push: Pushing measurement 0
   <inf> sensor_push: Push with tag 0 acknowledged
