#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_err.h"

typedef struct {
    spi_device_handle_t spi;
    int reset_pin;
    long frequency;
    uint8_t packet_index;
    uint8_t implicit_header_mode;
} sx127x_t;

// SPI bus + module init. host: e.g. SPI2_HOST. Returns ESP_OK and dev ready to use,
// or ESP_FAIL if chip version register doesn't match (wiring/power problem).
esp_err_t sx127x_init(sx127x_t *dev, spi_host_device_t host,
                       int sck, int miso, int mosi, int ss, int reset,
                       long frequency);

bool sx127x_is_connected(sx127x_t *dev);

void sx127x_idle(sx127x_t *dev);
void sx127x_sleep(sx127x_t *dev);

void sx127x_begin_packet(sx127x_t *dev);
size_t sx127x_write(sx127x_t *dev, const uint8_t *buffer, size_t size);
void sx127x_end_packet(sx127x_t *dev); // blocking until TX done

// Call periodically (polling, no DIO0 interrupt used). Returns payload length, 0 if none.
int sx127x_parse_packet(sx127x_t *dev);
int sx127x_available(sx127x_t *dev);
int sx127x_read(sx127x_t *dev);

void sx127x_set_frequency(sx127x_t *dev, long frequency);
void sx127x_set_tx_power(sx127x_t *dev, int level);
void sx127x_set_spreading_factor(sx127x_t *dev, int sf);
void sx127x_set_signal_bandwidth(sx127x_t *dev, long sbw);
void sx127x_set_coding_rate4(sx127x_t *dev, int denominator);
void sx127x_set_preamble_length(sx127x_t *dev, long length);
void sx127x_set_sync_word(sx127x_t *dev, int sw);
void sx127x_enable_crc(sx127x_t *dev);
