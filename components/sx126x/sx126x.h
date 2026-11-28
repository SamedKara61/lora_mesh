#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_err.h"

#define SX126X_MAX_PKT_LENGTH 255

typedef struct {
    spi_device_handle_t spi;
    int reset_pin;
    int busy_pin;
    long frequency;

    // Cached modulation/packet params, re-sent in full on every setter call
    // (SX126x commands set all fields at once, unlike SX127x's per-register writes).
    uint8_t sf;
    uint8_t bw_field;
    long bw_hz; // raw bandwidth, kept alongside bw_field to derive LDRO
    uint8_t cr_field;
    uint8_t ldro;
    uint16_t preamble_length;
    bool crc_on;

    // RX packet buffered here so sx126x_available()/sx126x_read() can stream it
    // byte-by-byte, matching the FIFO-drain idiom the caller already uses.
    uint8_t rx_buf[SX126X_MAX_PKT_LENGTH];
    uint8_t rx_len;
    uint8_t rx_index;

    // TX packet accumulated here by sx126x_write(), flushed in one WriteBuffer
    // command by sx126x_end_packet().
    uint8_t tx_buf[SX126X_MAX_PKT_LENGTH];
    uint8_t tx_len;
} sx126x_t;

// SPI bus + module init (SX1262, TCXO @ 1.8V via DIO3, antenna switch via DIO2).
// Returns ESP_OK and dev ready to use, or ESP_FAIL if the chip doesn't respond
// (wiring/power problem).
esp_err_t sx126x_init(sx126x_t *dev, spi_host_device_t host,
                       int sck, int miso, int mosi, int nss, int rst, int busy,
                       long frequency_hz);

bool sx126x_is_connected(sx126x_t *dev);

// RSSI/SNR of the most recently received packet (call right after a
// successful sx126x_parse_packet() > 0, before the next RX arms).
void sx126x_get_packet_status(sx126x_t *dev, int8_t *rssi_dbm, int8_t *snr_db);

void sx126x_idle(sx126x_t *dev);
void sx126x_sleep(sx126x_t *dev);

void sx126x_begin_packet(sx126x_t *dev);
size_t sx126x_write(sx126x_t *dev, const uint8_t *buffer, size_t size);
void sx126x_end_packet(sx126x_t *dev); // blocking until TX done

// Call periodically (polling, no DIO1 interrupt used). Returns payload length, 0 if none.
int sx126x_parse_packet(sx126x_t *dev);
int sx126x_available(sx126x_t *dev);
int sx126x_read(sx126x_t *dev);

void sx126x_set_frequency(sx126x_t *dev, long frequency_hz);
void sx126x_set_tx_power(sx126x_t *dev, int level);
void sx126x_set_spreading_factor(sx126x_t *dev, int sf);
void sx126x_set_signal_bandwidth(sx126x_t *dev, long sbw);
void sx126x_set_coding_rate4(sx126x_t *dev, int denominator);
void sx126x_set_preamble_length(sx126x_t *dev, long length);
void sx126x_set_sync_word(sx126x_t *dev, int sw);
void sx126x_enable_crc(sx126x_t *dev);
