// Native ESP-IDF port of the SX127x register-level protocol used by
// Sandeep Mistry's arduino-LoRa library (same register map / sequences),
// but driven through esp-idf's spi_master + gpio drivers instead of Arduino.
#include "sx127x.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>

// ---- registers ----
#define REG_FIFO                 0x00
#define REG_OP_MODE              0x01
#define REG_FRF_MSB              0x06
#define REG_FRF_MID              0x07
#define REG_FRF_LSB              0x08
#define REG_PA_CONFIG            0x09
#define REG_OCP                  0x0b
#define REG_LNA                  0x0c
#define REG_FIFO_ADDR_PTR        0x0d
#define REG_FIFO_TX_BASE_ADDR    0x0e
#define REG_FIFO_RX_BASE_ADDR    0x0f
#define REG_FIFO_RX_CURRENT_ADDR 0x10
#define REG_IRQ_FLAGS            0x12
#define REG_RX_NB_BYTES          0x13
#define REG_MODEM_CONFIG_1       0x1d
#define REG_MODEM_CONFIG_2       0x1e
#define REG_PREAMBLE_MSB         0x20
#define REG_PREAMBLE_LSB         0x21
#define REG_PAYLOAD_LENGTH       0x22
#define REG_MODEM_CONFIG_3       0x26
#define REG_DETECTION_OPTIMIZE   0x31
#define REG_DETECTION_THRESHOLD  0x37
#define REG_SYNC_WORD            0x39
#define REG_VERSION               0x42
#define REG_PA_DAC                0x4d

// ---- modes ----
#define MODE_LONG_RANGE_MODE     0x80
#define MODE_SLEEP               0x00
#define MODE_STDBY               0x01
#define MODE_TX                  0x03
#define MODE_RX_SINGLE           0x06

#define PA_BOOST                 0x80

#define IRQ_TX_DONE_MASK           0x08
#define IRQ_PAYLOAD_CRC_ERROR_MASK 0x20
#define IRQ_RX_DONE_MASK           0x40

#define MAX_PKT_LENGTH           255

static uint8_t single_transfer(sx127x_t *dev, uint8_t address, uint8_t value)
{
    uint8_t tx[2] = { address, value };
    uint8_t rx[2] = { 0 };
    spi_transaction_t t = {
        .length = 16,
        .tx_buffer = tx,
        .rx_buffer = rx,
    };
    spi_device_polling_transmit(dev->spi, &t);
    return rx[1];
}

static uint8_t read_register(sx127x_t *dev, uint8_t address)
{
    return single_transfer(dev, address & 0x7f, 0x00);
}

static void write_register(sx127x_t *dev, uint8_t address, uint8_t value)
{
    single_transfer(dev, address | 0x80, value);
}

static void explicit_header_mode(sx127x_t *dev)
{
    dev->implicit_header_mode = 0;
    write_register(dev, REG_MODEM_CONFIG_1, read_register(dev, REG_MODEM_CONFIG_1) & 0xfe);
}

static long get_signal_bandwidth(sx127x_t *dev)
{
    uint8_t bw = read_register(dev, REG_MODEM_CONFIG_1) >> 4;
    switch (bw) {
        case 0: return 7800;
        case 1: return 10400;
        case 2: return 15600;
        case 3: return 20800;
        case 4: return 31250;
        case 5: return 41700;
        case 6: return 62500;
        case 7: return 125000;
        case 8: return 250000;
        case 9: return 500000;
    }
    return -1;
}

static int get_spreading_factor(sx127x_t *dev)
{
    return read_register(dev, REG_MODEM_CONFIG_2) >> 4;
}

static void set_ldo_flag(sx127x_t *dev)
{
    long symbol_duration = 1000 / (get_signal_bandwidth(dev) / (1L << get_spreading_factor(dev)));
    bool ldo_on = symbol_duration > 16;
    uint8_t config3 = read_register(dev, REG_MODEM_CONFIG_3);
    if (ldo_on) config3 |= (1 << 3);
    else config3 &= ~(1 << 3);
    write_register(dev, REG_MODEM_CONFIG_3, config3);
}

static void set_ocp(sx127x_t *dev, uint8_t mA)
{
    uint8_t ocp_trim = 27;
    if (mA <= 120) ocp_trim = (mA - 45) / 5;
    else if (mA <= 240) ocp_trim = (mA + 30) / 10;
    write_register(dev, REG_OCP, 0x20 | (0x1F & ocp_trim));
}

void sx127x_idle(sx127x_t *dev)
{
    write_register(dev, REG_OP_MODE, MODE_LONG_RANGE_MODE | MODE_STDBY);
}

void sx127x_sleep(sx127x_t *dev)
{
    write_register(dev, REG_OP_MODE, MODE_LONG_RANGE_MODE | MODE_SLEEP);
}

void sx127x_set_frequency(sx127x_t *dev, long frequency)
{
    dev->frequency = frequency;
    uint64_t frf = ((uint64_t)frequency << 19) / 32000000;
    write_register(dev, REG_FRF_MSB, (uint8_t)(frf >> 16));
    write_register(dev, REG_FRF_MID, (uint8_t)(frf >> 8));
    write_register(dev, REG_FRF_LSB, (uint8_t)(frf >> 0));
}

void sx127x_set_tx_power(sx127x_t *dev, int level)
{
    if (level > 17) {
        if (level > 20) level = 20;
        level -= 3;
        write_register(dev, REG_PA_DAC, 0x87);
        set_ocp(dev, 140);
    } else {
        if (level < 2) level = 2;
        write_register(dev, REG_PA_DAC, 0x84);
        set_ocp(dev, 100);
    }
    write_register(dev, REG_PA_CONFIG, PA_BOOST | (level - 2));
}

void sx127x_set_spreading_factor(sx127x_t *dev, int sf)
{
    if (sf < 6) sf = 6;
    else if (sf > 12) sf = 12;

    if (sf == 6) {
        write_register(dev, REG_DETECTION_OPTIMIZE, 0xc5);
        write_register(dev, REG_DETECTION_THRESHOLD, 0x0c);
    } else {
        write_register(dev, REG_DETECTION_OPTIMIZE, 0xc3);
        write_register(dev, REG_DETECTION_THRESHOLD, 0x0a);
    }
    write_register(dev, REG_MODEM_CONFIG_2, (read_register(dev, REG_MODEM_CONFIG_2) & 0x0f) | ((sf << 4) & 0xf0));
    set_ldo_flag(dev);
}

void sx127x_set_signal_bandwidth(sx127x_t *dev, long sbw)
{
    int bw;
    if (sbw <= 7800) bw = 0;
    else if (sbw <= 10400) bw = 1;
    else if (sbw <= 15600) bw = 2;
    else if (sbw <= 20800) bw = 3;
    else if (sbw <= 31250) bw = 4;
    else if (sbw <= 41700) bw = 5;
    else if (sbw <= 62500) bw = 6;
    else if (sbw <= 125000) bw = 7;
    else if (sbw <= 250000) bw = 8;
    else bw = 9;

    write_register(dev, REG_MODEM_CONFIG_1, (read_register(dev, REG_MODEM_CONFIG_1) & 0x0f) | (bw << 4));
    set_ldo_flag(dev);
}

void sx127x_set_coding_rate4(sx127x_t *dev, int denominator)
{
    if (denominator < 5) denominator = 5;
    else if (denominator > 8) denominator = 8;
    int cr = denominator - 4;
    write_register(dev, REG_MODEM_CONFIG_1, (read_register(dev, REG_MODEM_CONFIG_1) & 0xf1) | (cr << 1));
}

void sx127x_set_preamble_length(sx127x_t *dev, long length)
{
    write_register(dev, REG_PREAMBLE_MSB, (uint8_t)(length >> 8));
    write_register(dev, REG_PREAMBLE_LSB, (uint8_t)(length >> 0));
}

void sx127x_set_sync_word(sx127x_t *dev, int sw)
{
    write_register(dev, REG_SYNC_WORD, sw);
}

void sx127x_enable_crc(sx127x_t *dev)
{
    write_register(dev, REG_MODEM_CONFIG_2, read_register(dev, REG_MODEM_CONFIG_2) | 0x04);
}

bool sx127x_is_connected(sx127x_t *dev)
{
    return read_register(dev, REG_VERSION) == 0x12;
}

void sx127x_begin_packet(sx127x_t *dev)
{
    sx127x_idle(dev);
    explicit_header_mode(dev);
    write_register(dev, REG_FIFO_ADDR_PTR, 0);
    write_register(dev, REG_PAYLOAD_LENGTH, 0);
}

size_t sx127x_write(sx127x_t *dev, const uint8_t *buffer, size_t size)
{
    int current_length = read_register(dev, REG_PAYLOAD_LENGTH);
    if ((current_length + size) > MAX_PKT_LENGTH) {
        size = MAX_PKT_LENGTH - current_length;
    }
    for (size_t i = 0; i < size; i++) {
        write_register(dev, REG_FIFO, buffer[i]);
    }
    write_register(dev, REG_PAYLOAD_LENGTH, current_length + size);
    return size;
}

void sx127x_end_packet(sx127x_t *dev)
{
    write_register(dev, REG_OP_MODE, MODE_LONG_RANGE_MODE | MODE_TX);
    while ((read_register(dev, REG_IRQ_FLAGS) & IRQ_TX_DONE_MASK) == 0) {
        vTaskDelay(1);
    }
    write_register(dev, REG_IRQ_FLAGS, IRQ_TX_DONE_MASK);
}

int sx127x_parse_packet(sx127x_t *dev)
{
    int packet_length = 0;
    int irq_flags = read_register(dev, REG_IRQ_FLAGS);

    explicit_header_mode(dev);
    write_register(dev, REG_IRQ_FLAGS, irq_flags);

    if ((irq_flags & IRQ_RX_DONE_MASK) && (irq_flags & IRQ_PAYLOAD_CRC_ERROR_MASK) == 0) {
        dev->packet_index = 0;
        packet_length = dev->implicit_header_mode ? read_register(dev, REG_PAYLOAD_LENGTH)
                                                    : read_register(dev, REG_RX_NB_BYTES);
        write_register(dev, REG_FIFO_ADDR_PTR, read_register(dev, REG_FIFO_RX_CURRENT_ADDR));
        sx127x_idle(dev);
    } else if (read_register(dev, REG_OP_MODE) != (MODE_LONG_RANGE_MODE | MODE_RX_SINGLE)) {
        write_register(dev, REG_FIFO_ADDR_PTR, 0);
        write_register(dev, REG_OP_MODE, MODE_LONG_RANGE_MODE | MODE_RX_SINGLE);
    }
    return packet_length;
}

int sx127x_available(sx127x_t *dev)
{
    return read_register(dev, REG_RX_NB_BYTES) - dev->packet_index;
}

int sx127x_read(sx127x_t *dev)
{
    if (sx127x_available(dev) <= 0) return -1;
    dev->packet_index++;
    return read_register(dev, REG_FIFO);
}

esp_err_t sx127x_init(sx127x_t *dev, spi_host_device_t host,
                       int sck, int miso, int mosi, int ss, int reset,
                       long frequency)
{
    memset(dev, 0, sizeof(*dev));
    dev->reset_pin = reset;

    gpio_set_direction(reset, GPIO_MODE_OUTPUT);
    gpio_set_level(reset, 0);
    vTaskDelay(pdMS_TO_TICKS(10));
    gpio_set_level(reset, 1);
    vTaskDelay(pdMS_TO_TICKS(10));

    spi_bus_config_t buscfg = {
        .mosi_io_num = mosi,
        .miso_io_num = miso,
        .sclk_io_num = sck,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 64,
    };
    esp_err_t err = spi_bus_initialize(host, &buscfg, SPI_DMA_DISABLED);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        return err;
    }

    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = 8 * 1000 * 1000,
        .mode = 0,
        .spics_io_num = ss,
        .queue_size = 1,
    };
    err = spi_bus_add_device(host, &devcfg, &dev->spi);
    if (err != ESP_OK) {
        return err;
    }

    if (!sx127x_is_connected(dev)) {
        return ESP_FAIL;
    }

    sx127x_sleep(dev);
    sx127x_set_frequency(dev, frequency);
    write_register(dev, REG_FIFO_TX_BASE_ADDR, 0);
    write_register(dev, REG_FIFO_RX_BASE_ADDR, 0);
    write_register(dev, REG_LNA, read_register(dev, REG_LNA) | 0x03);
    write_register(dev, REG_MODEM_CONFIG_3, 0x04);
    sx127x_set_tx_power(dev, 17);
    sx127x_idle(dev);

    return ESP_OK;
}
