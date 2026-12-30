DASH7 modem
###########

Control a DASH7 modem with ALP commands over a serial interface.

Overview
********

This sample turns the device into a DASH7 modem, using the `Sub-IoT <../../README.rst>`__ module. A
host sends Application Layer Protocol (ALP) commands over the UART selected by the
``zephyr,sub-iot-uart`` chosen node, and receives the responses and the unsolicited messages from
the DASH7 network on the same interface. The command frames use the Sub-IoT serial interface
protocol, which is supported by the `pyd7a`_ Python library.

The file system of the modem is kept in the EEPROM selected by the ``zephyr,sub-iot-eeprom`` chosen
node, or in flash, in the partition selected by the ``zephyr,sub-iot-storage-partition`` chosen node,
as on the ``lora_e5_dev_board``. On that board, the CPU stops while a flash page is erased, for about
22 ms, and a command that the host sends at that moment can get lost.

A host should repeat a command that is not answered, and send a frame without pauses: the modem drops
a frame of which the next byte does not come within 1 to 2 seconds.

Requirements
************

* A board whose ``lora0`` devicetree alias is a radio that the `Sub-IoT <../../README.rst>`__ module
  supports, such as ``b_l072z_lrwan1`` or ``lora_e5_dev_board``, or ``native_sim`` with the emulated
  transceiver.
* A host application that talks ALP, such as `pyd7a`_.

Building and Running
********************

.. code-block:: console

   west build -b b_l072z_lrwan1 modules/lib/sub-iot/zephyr/samples/modem
   west flash

On ``lora_e5_dev_board``, the modem UART is the USB-C port, and the console is LPUART1, on pins PC1
(TX) and PC0 (RX).

On ``native_sim``, the modem UART is a pseudo-terminal, whose name is printed at startup:

.. code-block:: console

   west build -b native_sim modules/lib/sub-iot/zephyr/samples/modem
   west build -t run

Sample Output
=============

.. code-block:: console

   <inf> modem: DASH7 modem ready, UID 0000000000000001

.. _pyd7a:
   https://github.com/Sub-IoT/pyd7a
