# ESP USB to CAN – ESP-USB2CAN firmware

**ESP-USB2CAN firmware** – USB-to-CAN converter for **ESP32-C3**, using the built-in USB Serial/JTAG for the host link and TWAI (CAN) for the bus. A companion host app (ESP-USB2CAN app) uses the binary protocol described below.

## Hardware

- **MCU:** ESP32-C3 (native USB, no external USB-UART).
- **CAN:** External transceiver required (e.g. TJA1050/TJA1051). ESP32-C3 has no internal CAN transceiver.
- **Default TWAI pins:** TX = GPIO 0, RX = GPIO 1 (change in code or Kconfig if needed).
- For quick loopback tests you can short TX and RX (no transceiver).

## APP REPO

   https://github.com/hackeybabel/ESP-USB2CAN-app

## Build and flash

1. Set target and build:
   ```bash
   idf.py set-target esp32c3
   idf.py build
   idf.py -p COMx flash monitor
   ```
2. The device appears as a USB serial port. Use that port for the bridge protocol (see below).

## Binary protocol (for Windows tool)

All multi-byte values are **little-endian**. The host opens the COM port and sends/receives the following.

### Host → device (commands)

| Cmd byte | Name         | Payload              | Description |
|----------|--------------|----------------------|-------------|
| `0x01`   | CMD_OPEN     | none                 | Start CAN at current baud. Reply: ACK. |
| `0x02`   | CMD_CLOSE    | none                 | Stop CAN. Reply: ACK. |
| `0x03`   | CMD_SET_BAUD | 1 byte: baud index   | Set baud (only when CAN is closed). Reply: ACK. |
| `0x04`   | CMD_SET_MODE | 1 byte: mode         | Set controller mode while CAN is closed. `0` = normal, `1` = loopback/self-test. Reply: ACK. |
| `0x10`   | CMD_TX_FRAME | 14 bytes (see below) | Send one CAN frame. No ACK. |

**Baud index (for CMD_SET_BAUD):**  
`0` = 125 kbit/s, `1` = 250 kbit/s, `2` = 500 kbit/s, `3` = 1 Mbit/s.

**TX frame payload (14 bytes after `0x10`):**

- `id` (4 bytes, LE): 11‑bit or 29‑bit CAN ID.
- `flags` (1 byte): bit0 = extended ID (29‑bit), bit1 = RTR.
- `dlc` (1 byte): 0–8.
- `data` (8 bytes): payload (only used for data frames).

### Device → host (messages)

| First byte | Name        | Payload              | Description |
|------------|-------------|----------------------|-------------|
| `0x00`     | MSG_ACK     | 1 byte: 0=OK, 1=ERR | Response to OPEN / CLOSE / SET_BAUD. |
| `0x20`     | MSG_RX_FRAME| 14 bytes             | One received CAN frame (same layout as TX). |

### Typical host flow

1. Open COM port.
2. (Optional) Send `0x03` + baud index to set bitrate (must be done while CAN is closed).
3. (Optional) Send `0x04` + mode to choose normal or loopback mode while CAN is closed.
4. Send `0x01` (OPEN); wait for `0x00 0x00` (ACK OK).
5. Send `0x10` + 14-byte frame to transmit; read `0x20` + 14 bytes for received frames.
6. Send `0x02` (CLOSE) when done.

## Project layout

- `main/usb2can_bridge.c` – Bridge firmware (USB ↔ CAN, protocol handling).
- `sdkconfig.defaults` – Target `esp32c3`.

The **ESP-USB2CAN app** (separate repository) is the cross-platform host GUI that uses this binary protocol.

## Notes

- The firmware installs the USB Serial/JTAG driver for the bridge. If you need logs over USB, you can switch the console to UART in `sdkconfig` (e.g. Component config → ESP System Settings → Channel for console output).
- CAN is **not** started at boot; the host must send **CMD_OPEN** after setting baud if needed.
- In **loopback** mode, transmitted frames are self-received by the dongle. This is useful for bring-up when you want to verify the USB2CAN path without another CAN node.
