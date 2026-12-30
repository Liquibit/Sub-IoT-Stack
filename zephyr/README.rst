Sub-IoT on Zephyr
#################

Overview
********

`DASH7 Alliance Protocol`_ (D7A) is a wireless protocol for sub-GHz networks of low power
devices, such as sensors and actuators that are queried or that report to gateways. Its devices
expose their data as files, which other devices read and write with commands of the Application
Layer Protocol (ALP).

Sub-IoT is an open source implementation of the D7A stack, ALP and the D7A file system. This
directory makes it a Zephyr module: it contains the integration of the stack with Zephyr, samples
and tests. ALP and the file system can also be used over `LoRaWAN
<https://docs.zephyrproject.org/latest/services/connectivity/lora_lorawan/index.html>`__ instead of
D7A, see `LoRaWAN`_.

DASH7 needs changes of the LoRa drivers that are not in Zephyr yet. Until they are, use the
``dash7`` branch of the LiQuiBit fork. For a new workspace, create
``dash7-workspace/manifest/west.yml`` with:

.. code-block:: yaml

   manifest:
     projects:
       - name: zephyr
         url: https://github.com/Liquibit/zephyr
         revision: dash7
         import: true
       - name: sub-iot
         url: https://github.com/Liquibit/Sub-IoT-Stack
         revision: zephyr
         path: modules/lib/sub-iot

Then fetch the projects. The commands of the samples are run from ``dash7-workspace``:

.. code-block:: console

   cd dash7-workspace
   west init -l manifest
   west update

In an existing application manifest, replace the ``zephyr`` project by this one and add ``sub-iot``.
They cannot be added to ``zephyr/west.yml``, the manifest of a workspace made with the Getting
Started Guide of Zephyr.

Zephyr builds only the protocol layers, ALP and the file system of the stack. The platform layer in
this directory implements the services they use on Zephyr: the task scheduler and timers, the radio
physical layer, the file system storage, CRC, random numbers, logging and the watchdog.

The stack runs on a dedicated work queue. A work item of that queue runs the posted tasks of the
Sub-IoT scheduler one at a time, the first posted task of the highest priority first, as the
Sub-IoT scheduler does, and a delayable work item posts the tasks of the timer events when they
expire, with the priority of their event. The application provides a
``bootstrap()`` function, which runs on the work queue once the file system storage is
initialized, and it uses the Sub-IoT API (``alp_layer.h``, ``d7ap.h``, ``d7ap_fs.h``,
``scheduler.h`` and ``timer.h``) from scheduler tasks only. Interrupt handlers and other threads
only post tasks to the scheduler.

The work queue has the highest preemptible priority by default (``CONFIG_SUB_IOT_WORKQ_PRIORITY``):
the application threads do not delay the receive windows and transmissions the stack schedules with
timer events, while the LoRa driver still handles the radio interrupts on the system work queue
during a stack task.

The Sub-IoT header files have generic names, such as ``timer.h``. They are added to the include path
of the application (``CONFIG_APP_LINK_WITH_SUB_IOT``) and of the libraries linking with the
``SUB_IOT`` CMake interface library only.

Enable the stack with ``CONFIG_SUB_IOT``.

Hardware
********

The D7AP interface (``CONFIG_SUB_IOT_D7AP``) sends and receives the DASH7 frames in GFSK mode with
the `LoRa driver
<https://docs.zephyrproject.org/latest/services/connectivity/lora_lorawan/index.html>`__ of the
radio with the ``lora0`` devicetree alias. The driver must support frames whose length the caller
decodes (``CONFIG_LORA_HAS_GFSK_PACKET_LEN_CB``), frames streamed while they are sent and received
(``CONFIG_LORA_HAS_GFSK_STREAM``) and RSSI measurements (``CONFIG_LORA_HAS_RSSI``). These native
LoRa drivers (``CONFIG_LORA_MODULE_BACKEND_NATIVE``) do:

* The SX127x driver, for the SX1276 and SX1278, such as in the CMWX1ZZABZ module of the
  ``b_l072z_lrwan1``.
* The SX126x driver, for the radio of the STM32WL, such as in the LoRa-E5 module of the
  ``lora_e5_dev_board``, and for the discrete SX1261, SX1262, SX1268 and LLCC68. See `STM32WL and
  SX126x radios`_ for their limits.

DASH7 has been run on boards with an SX1276 and on the LoRa-E5 module, whose STM32WLE5 is of silicon
revision Y. With a discrete SX126x radio, it has only been run in simulation.

The physical layer codes the frames in software, as D7A specifies them: the PN9 whitening and
the optional FEC cover the whole frame, length byte included, and the CRC is computed by the
data link layer. The radio sends the coded frames as they are, with its own whitening and CRC
disabled, and the physical layer decodes the length of a received frame from its first bytes.
Frames are coded while they are sent and decoded while they come in, with the FEC decoder of
Sub-IoT, so a FEC coded frame can be longer than the LoRa drivers hold: up to 255 bytes before
coding, as without FEC. An advertising flood is one transmission without gaps, its background
frames each carrying their own preamble and sync word, as with the Sub-IoT SX127x driver.

Sub-IoT also has a LoRa channel class, which is not in the DASH7 specification. It sends the
same coded frames as the payload of LoRa packets, with coding rate 4/5, a preamble of 8 symbols,
the sync word of private networks and without the CRC of the radio. The bandwidth and spreading
factor come from the factory settings file, 125 kHz and 9 by default. All devices of a network
need the same ones. The class has these limits:

* A frame holds at most 255 bytes after coding, so FEC halves the longest frame.
* Devices cannot be woken up: they must scan continuously, with a scan automation period of 0.
  A device with another period does not scan, and a frame for such a device is not sent.

The channel frequencies follow from the channel ID, and the sync words from the channel coding,
as in the Sub-IoT SX127x driver. The bit rates, frequency deviations, preamble lengths, preamble
detectors, receiver bandwidths and transmit gain offset come from the factory settings file
(0x01), as there. The differences with that driver are:

* The receiver bandwidth is the narrowest filter of the radio at least as wide as the factory
  settings ask for, less a tolerance of 1/32. With the default factory settings, this selects the
  same SX127x filters as the Sub-IoT driver.
* The RSSI smoothing factory setting is not supported. Radios other than the SX127x take the
  preamble detector length, if their driver supports it, but not its tolerance. A tolerance above
  the 31 the SX127x holds is taken as 31. The RSSI offset is added to the RSSI by the physical layer
  rather than by the radio, and not in the LoRa class, as with Sub-IoT.
* LoRa packets with a spreading factor of 11 or 12 at 125 kHz, and others with symbols longer than
  16 ms, use the low data rate optimization, which the Sub-IoT driver never does: they are not
  compatible with its devices.
* A LoRa packet whose size does not match the length of the frame in it is dropped.
* The transmit power goes up to ``CONFIG_SUB_IOT_D7AP_TX_POWER_MAX``, 20 dBm by default as on the
  Sub-IoT platforms that use the PA_BOOST output of the SX127x. The samples set 15 dBm on the
  B-L072Z-LRWAN1, as its Sub-IoT platform. The SX127x driver selects the output from the devicetree:
  with both outputs, PA_BOOST above 14 dBm, where Sub-IoT uses the RFO output up to 15 dBm, for the
  same power. It limits the current of the power amplifier to 100 mA, and to 240 mA above 17 dBm,
  where the Sub-IoT B-L072Z-LRWAN1 platform limits it to 45 mA and the LINK7 platform does not limit
  it.
* The LoRa drivers round an RSSI that falls on a half dB towards the stronger level, the Sub-IoT
  SX127x driver towards the weaker one: the same signal can read 1 dB stronger.
* A transmission the stack stops goes on with the bytes the radio driver holds already, up to 256. A
  LoRa packet goes on to its end, and the stack waits for it: 1.25 s for the longest one with the
  default factory settings.
* The LoRa drivers send a continuous wave for a set time and block the caller meanwhile. The
  physical layer sends it in chunks of one second from the work queue, so the stack stops it within
  a second and the watchdog is fed in between. The carrier drops for the time the driver takes to
  restart it between two chunks.
* Except in the LoRa class, the SX127x driver waits for the start-up time of the receiver filter and
  8 RSSI samples before it reads the RSSI, as the Sub-IoT driver does, see ``lora_rssi()``. The
  SX126x driver waits until the radio reports a level, 0.7 ms at low rate with the default factory
  settings. In the LoRa class, the wait depends on the bandwidth: 60 us and 25 of its periods with
  the SX127x driver, 0.26 ms at 125 kHz, and 150 us and 128 periods with the SX126x driver, 1.2 ms
  at 125 kHz. With both modems, an SX127x without TCXO that just left its sleep mode first takes up
  to 0.25 ms to start its crystal.
* The LoRa drivers wait for the TCXO start-up time of the devicetree each time the radio wakes,
  where the Sub-IoT driver switches the TCXO off when the radio sleeps and on again when it wakes,
  but never waits for it. The physical layer keeps the radio in standby, its TCXO running, with
  ``lora_keep_awake()``: from one operation to the next, and from a sleep the stack asks for until
  the stack has no task or expired timer event left to run. The stack asks for sleep right before an
  operation too, before a transmission and its CCA and to stop a scan, so these operations start as
  early as with the Sub-IoT driver: a response, or the dormant request a responder sends within the
  listen time it announced. An operation that comes later than that, a background scan, a CCA
  delayed to a random slot, or a request from a radio that slept, starts after the TCXO start-up
  time.
* A foreground scan for a frame that background frames announce starts earlier by
  ``CONFIG_SUB_IOT_D7AP_FG_SCAN_STARTUP_MS`` and the TCXO start-up time: 3 ticks by default without
  a TCXO start-up time, as with Sub-IoT, and 8 with the 5 ms that the devicetree gives the
  CMWX1ZZABZ and LoRa-E5 modules. A background frame announcing less time than that is dropped, so
  such a receiver follows fewer of the last frames of a flood than a Sub-IoT device.
* Advertising floods last one background frame longer than with Sub-IoT, 21 ticks at low rate with
  FEC. A background scan that starts within a frame needs the whole next one, which a flood of
  Sub-IoT can lack at its end: a device whose scan falls there misses the request. The TCXO start-up
  time of the receivers is not included.
* The scan statistics in the DLL status file (0x0B) are updated once every 100 scans, as with
  Sub-IoT, but only in RAM: a read returns the current ones, and a reset brings back those of the
  stored file. Writing them to an EEPROM or to flash would stop the CPU, for 13 to 26 ms on an
  STM32L0. Bytes from the host or a response that arrive meanwhile would be lost, and a receiver on
  a busy channel would wear the memory out within a few years. A device running the Sub-IoT driver
  writes them to its EEPROM before it starts the receiver, and misses the responses that start
  meanwhile. A responder which decodes a frame while it receives it, as this physical layer does,
  answers within that time.
* The default factory settings detect 2 bytes of the preamble at low rate, with a tolerance of 10,
  where existing devices running bare-metal Sub-IoT have 3 bytes and 15. Those keep the setting
  stored in their EEPROM, also when their bare-metal firmware is updated. The setting only affects
  how a device receives: nothing changes on the air, and devices with either setting work together.
  With the new one, an SX1276 loses fewer answers. To set it on an existing device, write 2 to byte
  40 of the factory settings file (0x01), and 10 to byte 43.
* Every background frame announces its ETA as the first one of a Sub-IoT flood does, to the end of
  the scheduling period. The later frames of Sub-IoT announce a few ticks less, about 5 at low rate:
  receivers start their foreground scan that much earlier, which devices running Sub-IoT rely on
  when their TCXO starts up.

The stack uses the following chosen nodes:

``zephyr,sub-iot-eeprom``
   EEPROM holding the file system, used when ``CONFIG_EEPROM`` is enabled.

``zephyr,sub-iot-storage-partition``
   Flash partition holding the file system, used when ``CONFIG_NVS`` is enabled and there is no
   EEPROM for it. See `File system`_. Without either of them, the file system is kept in RAM, and is
   reset to its default content at each boot.

``zephyr,sub-iot-uart``
   UART of the serial modem interface (``CONFIG_SUB_IOT_MODEM_INTERFACE``), used
   to exchange ALP commands with a host.

The random numbers come from the entropy driver.

Recovery from errors
====================

A device in the field must find its way back from any error. The module does its part by default;
the application has to enable two options:

``CONFIG_SUB_IOT_ASSERT_REBOOT``, enabled by default
   Log the reason and reboot when an assertion of the stack fails, or when the radio or the storage
   of the file system keeps failing. Without it, these errors halt the system with a kernel panic,
   which helps to debug.

``CONFIG_SUB_IOT_WATCHDOG``, enabled by default when the application enables ``CONFIG_WATCHDOG`` and the board has a ``watchdog0`` alias
   Start the watchdog at boot. It resets the system when the work queue of the stack or the system
   work queue, on which the LoRa driver handles the radio, is blocked for
   ``CONFIG_SUB_IOT_WATCHDOG_TIMEOUT`` seconds.

``CONFIG_RESET_ON_FATAL_ERROR``
   Reboot after a CPU fault, a stack overflow or a kernel panic, where Zephyr halts the system by
   default.

The samples enable these on boards with a watchdog, as bare-metal Sub-IoT does by default. A reboot
after an error reports a software reboot, and one by the watchdog a watchdog reset, in the
``REBOOTED`` frame of the serial interface.

The physical layer handles the errors of the radio as follows:

* A radio that does not start at boot is initialized again when the stack needs it, every ten seconds
  at most.
* A reception that does not start, or that stops by itself, is started again. With factory settings
  that the radio does not support, it waits for other ones instead.
* A transmission that does not start or that fails is reported to the stack as a frame lost on air.
* When ten receptions or ten transmissions in a row fail, or when the end of a transmission does not
  come, the device reboots. When none succeeds after that either, the device goes on without, so
  that the serial interface still answers, and tries the radio again from time to time. It then
  reboots once per hour at most.

Frames the stack cannot handle are dropped. This includes frames encrypted with another key,
except with AES-CTR, which has no integrity check: such a frame may be executed as garbage, and
may keep the device listening for minutes. Use AES-CBC-MAC or AES-CCM where that matters.

The unique identifier of the device, used as its D7A address, is read with the `hardware information
<https://docs.zephyrproject.org/latest/hardware/peripherals/hwinfo.html>`__ API. On STM32, it is the
same identifier as with the bare-metal Sub-IoT platforms, so devices keep their address when their
firmware moves to Zephyr.

STM32WL and SX126x radios
=========================

The radio of the STM32WL and the discrete SX126x radios differ from the SX127x, for which D7A
devices running bare-metal Sub-IoT are made, in the following ways:

* Silicon revision Z cannot send more than 255 bytes in one packet, preamble and sync word not
  included; revision Y can. The LoRa driver refuses longer transmissions on revision Z, and with a
  discrete radio unless ``CONFIG_LORA_SX126X_NATIVE_LONG_TX`` is enabled, which is not verified on
  these radios. This concerns advertising floods, which precede the requests to devices that scan in
  the background, from about 0.2 s at low rate on, and FEC coded frames of more than 124 bytes
  before coding. Nothing is sent then: the physical layer logs an error and reports the frame to the
  stack as it reports one lost on air. A request that asks for a response gets none, and one that
  does not is reported as successful. Reception has no such limit. The revision is in the ``REV_ID``
  field of the ``DBGMCU_IDCODE`` register: 0x1001 for revision Z, 0x1003 for revision Y, or 0x1002
  according to older errata sheets.
* The preamble detector has to be shorter than the sync word, so it detects 1 byte of the preamble,
  where the default factory settings ask for 2 at low rate. It has no tolerance setting.
* The receiver filters are other ones: at low rate, the default factory settings select the one of
  23.4 kHz across both sidebands, where they select 20.8 kHz on the SX127x.

Power consumption
*****************

The stack puts the transceiver to sleep when it has nothing to send or receive, except within a
dialog, where the transceiver can wait in standby for the next operation. With ``CONFIG_PM``, the
microcontroller enters its low power states when it is idle, also while the transceiver receives.
The scans and receive windows are timed with the system timer, which has to run in these states,
such as an LPTIM clocked by a 32.768 kHz crystal on an STM32.

How often the transceiver wakes depends on the access profile of the active access class:

* Without a scan, as with the default file system, the transceiver sleeps until the application
  sends.
* With a background scan, the transceiver wakes once per scan period, to start up and measure the
  RSSI, and goes back to sleep when the channel is free.
* With a foreground scan, as in the `gateway <samples/gateway/README.rst>`__ sample, the transceiver
  receives all the time.

The serial modem interface (``CONFIG_SUB_IOT_MODEM_INTERFACE``) keeps the microcontroller out of its
low power states as long as it receives.

A peripheral can lose its settings in a low power state, such as USART1 and USART2 of the STM32WL in
Stop 2: without ``CONFIG_PM_DEVICE``, a console on one of them stops working.

The `sensor_push <samples/sensor_push/README.rst>`__ sample has a low power configuration.

File system
***********

The default content of the file system is generated by Sub-IoT. With an EEPROM, the stack
writes it to the EEPROM when the EEPROM does not hold a file system created from the same
default content. Files changed at run time are therefore kept across resets, and across
firmware updates that do not change the default content. The last 8 bytes of the EEPROM identify
the default content and the offset of the file system.

The file system has the same layout as with bare-metal Sub-IoT, but the first start after a
bare-metal firmware replaces it with the default content: the settings and the LoRaWAN keys have
to be written again. This start can take several seconds, as an EEPROM is slow to write. A
bare-metal firmware does not change the last 8 bytes of the EEPROM. Erase them before returning
from it to the same Zephyr firmware, which otherwise keeps the files of the bare-metal one.

When the EEPROM cannot be used at boot, the device restarts once, and then logs an error and runs
with the default files. They cannot be changed, and the UID file is empty.

On a device without an EEPROM, the file system is stored in flash, with `Non-Volatile Storage (NVS)
<https://docs.zephyrproject.org/latest/services/storage/nvs/nvs.html>`__, when the board has a
partition for it:

.. code-block:: devicetree

   / {
           chosen {
                   zephyr,sub-iot-storage-partition = &storage_partition;
           };
   };

.. code-block:: cfg

   CONFIG_FLASH=y
   CONFIG_NVS=y

The files are then read from a copy in RAM, which needs about 4.9 kB, and a change is written to
flash at once, in blocks of 32 bytes. The partition holds nothing else: the settings of Zephyr, which
``CONFIG_LORAWAN_NVM_SETTINGS`` uses, need another one.

* When the power fails during a write, each block has its content of before or after it. A file in
  several blocks can have some of both, as in an EEPROM, where this is so for each byte. A file that
  is being created exists completely after it, or not at all.
* Default files that change with a firmware update replace all stored files, as in an EEPROM.
* A partition that does not hold a valid file system is erased. When the flash does not work, the
  device logs an error and runs with the default files: changed ones are then lost at a reset.
* A write that starts a new flash sector also erases one, which stops the CPU for the time of the
  erase, 22 ms on an STM32WL. Bytes that a UART receives meanwhile without DMA are lost.
* The 16 KiB partition of the LoRa-E5 takes 2 to 3 million block writes with the 10,000 erase cycles
  that its flash is specified for. The stack itself writes one block per 256 secured frames, for the
  frame counter. The files that an application writes often determine the lifetime: one write per
  minute gives 4 to 6 years, one every 10 seconds less than a year. Keep such files volatile.

LoRaWAN
*******

The LoRaWAN interface of ALP (``CONFIG_SUB_IOT_LORAWAN``) sends and receives ALP commands over the
Zephyr `LoRaWAN
<https://docs.zephyrproject.org/latest/services/connectivity/lora_lorawan/index.html>`__ stack,
instead of the LoRaMac-node integration of the Sub-IoT build. It is enabled with ``CONFIG_LORAWAN``.

A firmware has either this interface or the D7AP interface (``CONFIG_SUB_IOT_D7AP``): both use the
radio, and the LoRaWAN API cannot stop a join or an uplink in progress. Unlike with bare-metal
Sub-IoT, the interface control file (0x40) therefore cannot switch between them at run time, and has
to select the interface that is built in. The file system, ALP and the D7A action protocol work in
the same way with both.

The application forwards ALP commands to the interface with a forward action of interface
``ALP_ITF_ID_LORAWAN_OTAA`` (``alp_interface_config_lorawan_otaa_t`` of ``lorawan_stack.h``),
which selects the application port, the data rate, adaptive data rate and confirmed uplinks.
The device joins the network with over-the-air activation when the first command is forwarded:
that command completes with the join, without being sent, and the next ones are sent. The keys
are taken from the file system:

* The device EUI is the unique identifier of the device (UID file, 0x00).
* The join EUI and the application key are the 8 and 16 bytes of the LoRaWAN keys file (0x41).
  The device joins again when the file changes.

The downlinks are executed as ALP commands. As LoRaWAN has no request and response exchange, a
downlink requests a response with a tag request action with the EOP bit set: the
response is then sent as an uplink on the port of the downlink.

The data rate of the interface configuration is used for the uplinks. The LoRaWAN stack selects the
one of the join: only the LoRaMac-node backend uses the configured one, in the regions which do not
impose it, such as EU868. With adaptive data rate, it is used until the network selects another one.
A data rate below ``CONFIG_SUB_IOT_LORAWAN_MIN_DATARATE`` is raised to it. An ALP command is not
split: it has to fit in one uplink, for example 51 bytes at data rates 0 to 2 in EU868.

The join and send requests of the Zephyr LoRaWAN API wait for their completion, so they run on a
dedicated work queue (``CONFIG_SUB_IOT_LORAWAN_WORKQUEUE_STACK_SIZE``). The interface status differs
from the one of the LoRaMac-node integration of Sub-IoT where the API does not give the information:

* An acknowledged uplink is reported with one attempt, however often it was sent. An uplink which
  is not acknowledged is reported with all its attempts.
* The retransmissions of an uplink and the delays due to the duty cycle are not reported, and the
  duty cycle wait time is always 0.

The antenna gain file (0x46) is not supported.

Select one LoRaWAN region, or call ``lorawan_set_region()`` before the first command is forwarded.
The other settings depend on the LoRaWAN backend:

* The native backend delays the requests as the duty cycle requires with
  ``CONFIG_LORAWAN_NATIVE_DUTY_CYCLE``, which the interface enables in EU868. It does not answer the
  data rate requests of the network, so do not enable adaptive data rate, and does not store the
  state of the device: it joins again after a reset. At data rates 0 and 1 in EU868, which includes
  every join, its first receive window lasts until after the start of the second one: it misses the
  downlinks the network sends in the second window.
* The LoRaMac-node backend (``CONFIG_LORA_MODULE_BACKEND_LORAMAC_NODE``) supports adaptive data
  rate, and needs a ``CONFIG_SYSTEM_WORKQUEUE_STACK_SIZE`` of at least 2048 bytes. It refuses an
  uplink when the duty cycle does not allow it yet: the uplink is then reported with
  ``LORAWAN_STACK_ERROR_UNKNOWN`` and is not sent. The interface starts the LoRaWAN stack, which
  resets the settings the application made before, and a join restores the default channels: a
  channel mask set before the join is not kept. It has a single number of transmissions, for the
  confirmed uplinks and for the one the network selects with adaptive data rate: the interface sets
  it to ``CONFIG_SUB_IOT_LORAWAN_CONF_MSG_TRIES`` for each confirmed uplink and to 1 after it, so
  the number selected by the network is not kept.

A network server which lost the session of a device ignores its uplinks. After
``CONFIG_SUB_IOT_LORAWAN_REJOIN_UPLINKS`` confirmed uplinks in a row without an acknowledgement, the
next one joins the network again. A device which only sends unconfirmed uplinks cannot notice this.

Each join request has a random DevNonce, as with bare-metal Sub-IoT. A network server which requires
an increasing one, as LoRaWAN 1.0.4 specifies, needs the LoRaMac-node backend with
``CONFIG_LORAWAN_NVM_SETTINGS``. The largest record it stores takes 416 bytes, which has to fit in a
sector of the settings storage: with NVS on an STM32L0, for example, set
``CONFIG_SETTINGS_NVS_SECTOR_SIZE_MULT`` to 8.

On ``native_sim``, the LoRaWAN emulator (``CONFIG_LORAWAN_EMUL``) replaces the LoRaWAN stack.

Simulation
**********

On ``native_sim``, an emulator of the SX1276 (``CONFIG_LORA_SX127X_EMUL``) replaces the transceiver,
driven by the native SX127x driver. It models the registers, the FIFO, the DIO lines and the airtime
of the packets. An emulator of the SX1262 (``CONFIG_LORA_SX126X_EMUL``) takes its place when the
``lora0`` alias is a ``semtech,sx1262`` node.

Several native_sim processes, with either radio, exchange GFSK and LoRa packets over a simulated
radio channel (``CONFIG_LORA_SX127X_EMUL_AIR_NATIVE`` and ``CONFIG_LORA_SX126X_EMUL_AIR_NATIVE``),
configured with the following command line options:

``--sx127x-air-nodes=<count>``
   Number of processes sharing the channel.

``--sx127x-air-id=<id>``
   Index of this process, from 0 to the number of processes minus one.

``--sx127x-air-port=<port>``
   First of the local UDP ports used by the processes, 47000 by default.

``--sx127x-air-rssi=<dBm>``
   Received signal strength of the packets of this process at the other processes.

Run the processes with the ``--rt`` option, so they all run in real time, and give each its own
EEPROM file with ``--eeprom``, its own identifier with ``--device_id`` and its own entropy seed
with ``--seed``: the stack draws its random numbers, such as its CSMA-CA slots, from the entropy
driver.

Samples
*******

* `modem <samples/modem/README.rst>`__
* `gateway <samples/gateway/README.rst>`__
* `sensor_push <samples/sensor_push/README.rst>`__

.. _DASH7 Alliance Protocol:
   https://dash7-alliance.org
