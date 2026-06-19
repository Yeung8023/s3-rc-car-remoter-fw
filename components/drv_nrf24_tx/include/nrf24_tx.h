#pragma once
/**
 * @file nrf24_tx.h
 * @brief NRF24L01+ transmit-only component — IDF v6.
 *
 * Enhanced ShockBurst TX with auto-ack so packets are received by a
 * matching receiver that also uses EN_AA=1 (like drv_nrf24l01 in codebase).
 *
 * TX_ADDR = RX_ADDR_P0 = 0xE7E7E7E7E7 (NRF24 power-on default).
 * Both sides must use the same address — this is the default on both.
 */
#include "esp_err.h"
#include <stdint.h>

typedef struct {
    int mosi, miso, sck, csn, ce;
    int spi_host;
    uint8_t channel;
    uint8_t payload_len;
} nrf24_tx_config_t;

esp_err_t nrf24_tx_init(const nrf24_tx_config_t *cfg);

/**
 * @brief Transmit one fixed-length payload.
 * Blocks until TX_DS or MAX_RT (≤ 2 ms).
 * Returns ESP_ERR_TIMEOUT if the car did not ACK (e.g. powered off).
 */
esp_err_t nrf24_tx_send(const uint8_t *data, uint8_t len);
