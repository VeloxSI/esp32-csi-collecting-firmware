# ESP32 CSI transmitter, receivers, and collector

This project contains four ESP-IDF firmware profiles for the ESP32 DevKit:

| Profile | Firmware |
| --- | --- |
| `tx_node` | Wi-Fi packet transmitter (`wifi_tx_node.c`) |
| `rx_node` | CSI receiver with SPI output (`wifi_rx_node.c`) |
| `collector` | SPI receiver and SD-card collector (`spi_sd_collector.c`) |
| `wifi_rssi_node` | RSSI/noise-floor receiver (`wifi_rssi_rx_node.c`) |

The C source files are copied unchanged from the original project. Build profiles
select each firmware through the dispatcher in `src/main.c`.

## Build

Install PlatformIO Core and the Espressif32 platform, then run from this
directory:

```sh
pio run -e tx_node
pio run -e rx_node
pio run -e collector
pio run -e wifi_rssi_node
```

To upload a profile, connect its ESP32 and run `pio run -e <profile> -t upload`.
To open a serial monitor, run `pio device monitor -e <profile>`.

The receiver and RSSI firmware listen for the transmitter's fixed source MAC on
Wi-Fi channel 1. The CSI receiver sends frames to the collector over SPI. The
collector profile defaults to three receivers and real SD-card storage; edit the
`CSI_RX_NODE_COUNT` or `CSI_MOCK_SD` build flags in `platformio.ini` for a
different setup. Set `CSI_MOCK_SD=1` to exercise the collector pipeline without
writing to a card.

## Included files

- `wifi_tx_node.c`: transmitter firmware.
- `wifi_rx_node.c`: CSI receiver firmware.
- `wifi_rssi_rx_node.c`: RSSI and noise-floor receiver firmware.
- `spi_sd_collector.c` and `src/`: collector firmware and its helper modules.
- `include/csi_spi_protocol.h`: shared receiver/collector SPI protocol.

Build products, generated ESP-IDF settings, and local editor files are excluded
from version control by `.gitignore`.
