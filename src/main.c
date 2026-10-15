/* Explicit board profiles select their firmware. Keep the manually selected
 * transmitter as the default when no enabled role flag is supplied. */
#if ((defined(CSI_FIRMWARE_RX) && CSI_FIRMWARE_RX) + \
     (defined(WIFI_FIRMWARE_RSSI_RX) && WIFI_FIRMWARE_RSSI_RX) + \
     (defined(CSI_FIRMWARE_COLLECTOR) && CSI_FIRMWARE_COLLECTOR) + \
     (defined(CSI_PIN_TEST_RX) && CSI_PIN_TEST_RX) + \
     (defined(CSI_PIN_TEST_COLLECTOR) && CSI_PIN_TEST_COLLECTOR)) > 1
#error "Select only one firmware role"
#elif defined(WIFI_FIRMWARE_RSSI_RX) && WIFI_FIRMWARE_RSSI_RX
#include "../wifi_rssi_rx_node.c"
#elif defined(CSI_FIRMWARE_COLLECTOR) && CSI_FIRMWARE_COLLECTOR
#include "../spi_sd_collector.c"
#elif defined(CSI_PIN_TEST_RX) && CSI_PIN_TEST_RX
#include "../spi_pin_test_receiver.c"
#elif defined(CSI_PIN_TEST_COLLECTOR) && CSI_PIN_TEST_COLLECTOR
#include "../spi_pin_test_collector.c"
#elif defined(CSI_FIRMWARE_RX) && CSI_FIRMWARE_RX
#include "../wifi_rx_node.c"
#else
#include "../wifi_tx_node.c"
#endif
