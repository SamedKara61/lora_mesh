// Native ESP-IDF SX1262 driver, hand-rolled in the same spirit as the SX127x
// port it replaces (no Arduino/RadioLib dependency). SX126x talks over SPI
// using opcodes + a mandatory BUSY-line handshake instead of SX127x's plain
// register reads, so this is a different protocol, not a register-map swap.
// Opcodes/field encodings below were cross-checked against RadioLib's and
// nopnop2002/esp-idf-sx126x's implementations (both trace back to the same
// Semtech SX1261/2/8 datasheet command tables) to reduce first-flash risk.
#include "sx126x.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>

// ---- commands ----
#define CMD_SET_SLEEP               0x84
#define CMD_SET_STANDBY             0x80
#define CMD_SET_TX                  0x83
#define CMD_SET_RX                  0x82
#define CMD_SET_REGULATOR_MODE      0x96
#define CMD_CALIBRATE                0x89
#define CMD_SET_PA_CONFIG           0x95
#define CMD_WRITE_REGISTER          0x0D
#define CMD_WRITE_BUFFER            0x0E
#define CMD_READ_BUFFER             0x1E
#define CMD_GET_IRQ_STATUS          0x12
#define CMD_CLEAR_IRQ_STATUS        0x02
#define CMD_SET_DIO2_AS_RF_SWITCH   0x9D
#define CMD_SET_DIO3_AS_TCXO_CTRL   0x97
#define CMD_SET_RF_FREQUENCY        0x86
#define CMD_SET_PACKET_TYPE         0x8A
#define CMD_SET_TX_PARAMS           0x8E
#define CMD_SET_MODULATION_PARAMS   0x8B
#define CMD_SET_PACKET_PARAMS       0x8C
#define CMD_SET_BUFFER_BASE_ADDRESS 0x8F
#define CMD_GET_STATUS              0xC0
#define CMD_GET_RX_BUFFER_STATUS    0x13
#define CMD_GET_PACKET_STATUS       0x14

#define PACKET_TYPE_LORA 0x01

#define STDBY_RC   0x00
#define STDBY_XOSC 0x01

// LoRa bandwidth field values (non-linear encoding, not a simple index).
#define BW_125_0 0x04
#define BW_250_0 0x05
#define BW_500_0 0x06
#define BW_062_5 0x03
#define BW_041_7 0x0A
#define BW_031_25 0x02
#define BW_020_8 0x09
#define BW_015_6 0x01
#define BW_010_4 0x08
#define BW_007_8 0x00

#define LDRO_OFF 0x00
#define LDRO_ON  0x01

#define IRQ_TX_DONE  0x0001
#define IRQ_RX_DONE  0x0002
#define IRQ_CRC_ERR  0x0040
#define IRQ_TIMEOUT  0x0200
#define IRQ_ALL      0xFFFF

#define REG_LORA_SYNC_WORD_MSB 0x0740
#define REG_LORA_SYNC_WORD_LSB 0x0741

#define XTAL_FREQ_HZ 32000000.0
#define FREQ_STEP (XTAL_FREQ_HZ / 33554432.0) // 2^25

static void wait_busy(sx126x_t *dev)
{
    // SX126x can hold BUSY high for up to a few ms after a command; give it
    // generous headroom (Calibrate can take longer than most commands).
    for (int i = 0; i < 1000 && gpio_get_level(dev->busy_pin) == 1; i++) {
        vTaskDelay(1);
    }
}

static void cmd_write(sx126x_t *dev, uint8_t opcode, const uint8_t *params, size_t paramLen)
{
    wait_busy(dev);
    uint8_t tx[1 + 256];
    tx[0] = opcode;
    if (paramLen > 0) {
        memcpy(tx + 1, params, paramLen);
    }
    spi_transaction_t t = {
        .length = (paramLen + 1) * 8,
        .tx_buffer = tx,
        .rx_buffer = NULL,
    };
    spi_device_polling_transmit(dev->spi, &t);
}

// Read-type command: opcode [+ paramLen param bytes] + 1 status byte + outLen data bytes.
static void cmd_read(sx126x_t *dev, uint8_t opcode, const uint8_t *params, size_t paramLen,
                      uint8_t *out, size_t outLen)
{
    wait_busy(dev);
    size_t total = 1 + paramLen + 1 + outLen;
    uint8_t tx[1 + 4 + 1 + 8] = {0};
    uint8_t rx[1 + 4 + 1 + 8] = {0};
    tx[0] = opcode;
    if (paramLen > 0) {
        memcpy(tx + 1, params, paramLen);
    }
    spi_transaction_t t = {
        .length = total * 8,
        .tx_buffer = tx,
        .rx_buffer = rx,
    };
    spi_device_polling_transmit(dev->spi, &t);
    memcpy(out, rx + 1 + paramLen + 1, outLen);
}

static void write_buffer(sx126x_t *dev, uint8_t offset, const uint8_t *data, size_t len)
{
    wait_busy(dev);
    uint8_t tx[1 + 1 + SX126X_MAX_PKT_LENGTH];
    tx[0] = CMD_WRITE_BUFFER;
    tx[1] = offset;
    memcpy(tx + 2, data, len);
    spi_transaction_t t = {
        .length = (2 + len) * 8,
        .tx_buffer = tx,
        .rx_buffer = NULL,
    };
    spi_device_polling_transmit(dev->spi, &t);
}

static void read_buffer(sx126x_t *dev, uint8_t offset, uint8_t *out, size_t len)
{
    uint8_t p[1] = { offset };
    wait_busy(dev);
    size_t total = 1 + 1 + 1 + len;
    uint8_t tx[1 + 1 + 1 + SX126X_MAX_PKT_LENGTH] = {0};
    uint8_t rx[1 + 1 + 1 + SX126X_MAX_PKT_LENGTH] = {0};
    tx[0] = CMD_READ_BUFFER;
    tx[1] = p[0];
    spi_transaction_t t = {
        .length = total * 8,
        .tx_buffer = tx,
        .rx_buffer = rx,
    };
    spi_device_polling_transmit(dev->spi, &t);
    memcpy(out, rx + 3, len);
}

static void write_register(sx126x_t *dev, uint16_t addr, uint8_t value)
{
    uint8_t p[3] = { (addr >> 8) & 0xFF, addr & 0xFF, value };
    cmd_write(dev, CMD_WRITE_REGISTER, p, 3);
}

static uint16_t get_irq_status(sx126x_t *dev)
{
    uint8_t r[2];
    cmd_read(dev, CMD_GET_IRQ_STATUS, NULL, 0, r, 2);
    return ((uint16_t)r[0] << 8) | r[1];
}

static void clear_irq_status(sx126x_t *dev, uint16_t mask)
{
    uint8_t p[2] = { (mask >> 8) & 0xFF, mask & 0xFF };
    cmd_write(dev, CMD_CLEAR_IRQ_STATUS, p, 2);
}

static uint8_t get_status(sx126x_t *dev)
{
    uint8_t r[1];
    cmd_read(dev, CMD_GET_STATUS, NULL, 0, r, 1);
    return r[0];
}

static void set_tx(sx126x_t *dev, uint32_t timeout)
{
    uint8_t p[3] = { (timeout >> 16) & 0xFF, (timeout >> 8) & 0xFF, timeout & 0xFF };
    cmd_write(dev, CMD_SET_TX, p, 3);
}

static void set_rx(sx126x_t *dev, uint32_t timeout)
{
    uint8_t p[3] = { (timeout >> 16) & 0xFF, (timeout >> 8) & 0xFF, timeout & 0xFF };
    cmd_write(dev, CMD_SET_RX, p, 3);
}

static void apply_modulation_params(sx126x_t *dev)
{
    uint8_t p[4] = { dev->sf, dev->bw_field, dev->cr_field, dev->ldro };
    cmd_write(dev, CMD_SET_MODULATION_PARAMS, p, 4);
}

// header type fixed to Explicit (0x00) / IQ fixed to Standard (0x00) — same
// choices the SX127x port always used (explicit_header_mode(), never implicit).
static void apply_packet_params(sx126x_t *dev, uint8_t payload_len)
{
    uint8_t p[6] = {
        (uint8_t)(dev->preamble_length >> 8), (uint8_t)(dev->preamble_length & 0xFF),
        0x00,
        payload_len,
        dev->crc_on ? 0x01 : 0x00,
        0x00,
    };
    cmd_write(dev, CMD_SET_PACKET_PARAMS, p, 6);
}

void sx126x_idle(sx126x_t *dev)
{
    uint8_t p[1] = { STDBY_RC };
    cmd_write(dev, CMD_SET_STANDBY, p, 1);
}

void sx126x_sleep(sx126x_t *dev)
{
    uint8_t p[1] = { 0x00 };
    cmd_write(dev, CMD_SET_SLEEP, p, 1);
}

void sx126x_set_frequency(sx126x_t *dev, long frequency_hz)
{
    dev->frequency = frequency_hz;
    uint32_t reg = (uint32_t)((double)frequency_hz / FREQ_STEP);
    uint8_t p[4] = {
        (uint8_t)(reg >> 24), (uint8_t)(reg >> 16), (uint8_t)(reg >> 8), (uint8_t)reg,
    };
    cmd_write(dev, CMD_SET_RF_FREQUENCY, p, 4);
}

void sx126x_set_tx_power(sx126x_t *dev, int level)
{
    if (level > 22) level = 22;
    if (level < -9) level = -9;
    uint8_t p[2] = { (uint8_t)(int8_t)level, 0x04 /* ramp 200us */ };
    cmd_write(dev, CMD_SET_TX_PARAMS, p, 2);
}

// LoRa spec recommends/requires LDRO once the symbol period exceeds 16ms
// (long symbols drift enough for timing/frequency error to matter); SF12 at
// BW250 already sits right at that edge, and SF12/BW125 is well past it.
static void update_ldro(sx126x_t *dev)
{
    if (dev->bw_hz <= 0 || dev->sf == 0) return;
    double symbol_ms = 1000.0 * (1L << dev->sf) / (double)dev->bw_hz;
    dev->ldro = (symbol_ms > 16.0) ? LDRO_ON : LDRO_OFF;
}

void sx126x_set_spreading_factor(sx126x_t *dev, int sf)
{
    if (sf < 6) sf = 6;
    else if (sf > 12) sf = 12;
    dev->sf = (uint8_t)sf;
    update_ldro(dev);
    apply_modulation_params(dev);
}

void sx126x_set_signal_bandwidth(sx126x_t *dev, long sbw)
{
    dev->bw_hz = sbw;
    if (sbw <= 7800) dev->bw_field = BW_007_8;
    else if (sbw <= 10400) dev->bw_field = BW_010_4;
    else if (sbw <= 15600) dev->bw_field = BW_015_6;
    else if (sbw <= 20800) dev->bw_field = BW_020_8;
    else if (sbw <= 31250) dev->bw_field = BW_031_25;
    else if (sbw <= 41700) dev->bw_field = BW_041_7;
    else if (sbw <= 62500) dev->bw_field = BW_062_5;
    else if (sbw <= 125000) dev->bw_field = BW_125_0;
    else if (sbw <= 250000) dev->bw_field = BW_250_0;
    else dev->bw_field = BW_500_0;
    update_ldro(dev);
    apply_modulation_params(dev);
}

void sx126x_set_coding_rate4(sx126x_t *dev, int denominator)
{
    if (denominator < 5) denominator = 5;
    else if (denominator > 8) denominator = 8;
    dev->cr_field = (uint8_t)(denominator - 4); // CR field: 1=4/5 .. 4=4/8
    apply_modulation_params(dev);
}

void sx126x_set_preamble_length(sx126x_t *dev, long length)
{
    dev->preamble_length = (uint16_t)length;
}

void sx126x_set_sync_word(sx126x_t *dev, int sw)
{
    // SX126x stores the sync word as nibble-packed bytes rather than a plain
    // register value; both ends run the same firmware/value so any private
    // (non-0x34xx) pairing works as long as it's consistent, which this is.
    write_register(dev, REG_LORA_SYNC_WORD_MSB, (uint8_t)((sw & 0xF0) | 0x04));
    write_register(dev, REG_LORA_SYNC_WORD_LSB, (uint8_t)(((sw & 0x0F) << 4) | 0x04));
}

void sx126x_enable_crc(sx126x_t *dev)
{
    dev->crc_on = true;
}

bool sx126x_is_connected(sx126x_t *dev)
{
    uint8_t status = get_status(dev);
    // No version register on SX126x like SX127x's 0x42; 0x00/0xFF means the
    // SPI bus is floating or the chip isn't responding at all.
    return status != 0x00 && status != 0xFF;
}

void sx126x_get_packet_status(sx126x_t *dev, int8_t *rssi_dbm, int8_t *snr_db)
{
    uint8_t r[3]; // [rssiPkt, snrPkt, signalRssiPkt]
    cmd_read(dev, CMD_GET_PACKET_STATUS, NULL, 0, r, 3);
    *rssi_dbm = (int8_t)(-(int)r[0] / 2);
    *snr_db = (int8_t)r[1] / 4;
}

void sx126x_begin_packet(sx126x_t *dev)
{
    sx126x_idle(dev);
    dev->tx_len = 0;
}

size_t sx126x_write(sx126x_t *dev, const uint8_t *buffer, size_t size)
{
    if ((size_t)dev->tx_len + size > SX126X_MAX_PKT_LENGTH) {
        size = SX126X_MAX_PKT_LENGTH - dev->tx_len;
    }
    memcpy(dev->tx_buf + dev->tx_len, buffer, size);
    dev->tx_len += size;
    return size;
}

void sx126x_end_packet(sx126x_t *dev)
{
    write_buffer(dev, 0, dev->tx_buf, dev->tx_len);
    apply_packet_params(dev, dev->tx_len);
    clear_irq_status(dev, IRQ_ALL);
    set_tx(dev, 0); // 0 = no timeout, wait for natural TxDone

    // GetIrqStatus's data bytes read back as 0x0000 on this hardware/build
    // regardless of what actually happened (verified with a raw byte dump —
    // GetStatus's chip-mode field is the one that reliably tracks reality),
    // so completion is detected via GetStatus instead: TX naturally returns
    // the chip to STBY_RC once the packet is fully sent.
    int guard = 0;
    uint8_t status;
    do {
        vTaskDelay(1);
        status = get_status(dev);
    } while (((status >> 4) & 0x07) == 0x06 /* TX */ && ++guard < 500);
    clear_irq_status(dev, IRQ_ALL);
    sx126x_idle(dev);
}

int sx126x_parse_packet(sx126x_t *dev)
{
    int packet_length = 0;
    // Same reasoning as sx126x_end_packet(): drive off GetStatus rather than
    // GetIrqStatus. In RxContinuous, "Data available" (command-status field
    // == 2) signals a packet arrived without the chip ever leaving RX mode.
    uint8_t status = get_status(dev);
    uint8_t chipMode = (status >> 4) & 0x07;
    uint8_t cmdStatus = (status >> 1) & 0x07;

    if (chipMode == 0x05 /* RX */ && cmdStatus == 0x02 /* data available */) {
        clear_irq_status(dev, IRQ_ALL);
        uint8_t rxStatus[2]; // [payloadLengthRx, rxStartBufferPointer]
        cmd_read(dev, CMD_GET_RX_BUFFER_STATUS, NULL, 0, rxStatus, 2);
        uint8_t len = rxStatus[0];
        if (len > 0 && len <= SX126X_MAX_PKT_LENGTH) {
            read_buffer(dev, rxStatus[1], dev->rx_buf, len);
            dev->rx_len = len;
            dev->rx_index = 0;
            packet_length = len;
        }
        sx126x_idle(dev); // re-armed on the next poll, same cadence as before
    } else if (chipMode != 0x05 /* RX */) {
        apply_packet_params(dev, SX126X_MAX_PKT_LENGTH); // max length hint for RX
        clear_irq_status(dev, IRQ_ALL);
        set_rx(dev, 0xFFFFFF); // continuous RX until we next go idle
    }
    return packet_length;
}

int sx126x_available(sx126x_t *dev)
{
    return dev->rx_len - dev->rx_index;
}

int sx126x_read(sx126x_t *dev)
{
    if (sx126x_available(dev) <= 0) return -1;
    return dev->rx_buf[dev->rx_index++];
}

esp_err_t sx126x_init(sx126x_t *dev, spi_host_device_t host,
                       int sck, int miso, int mosi, int nss, int rst, int busy,
                       long frequency_hz)
{
    memset(dev, 0, sizeof(*dev));
    dev->reset_pin = rst;
    dev->busy_pin = busy;
    dev->sf = 7;
    dev->bw_field = BW_125_0;
    dev->bw_hz = 125000;
    dev->cr_field = 1;
    dev->ldro = LDRO_OFF;
    dev->preamble_length = 8;
    dev->crc_on = false;

    gpio_set_direction(busy, GPIO_MODE_INPUT);
    gpio_set_direction(rst, GPIO_MODE_OUTPUT);

    gpio_set_level(rst, 0);
    vTaskDelay(pdMS_TO_TICKS(10));
    gpio_set_level(rst, 1);
    vTaskDelay(pdMS_TO_TICKS(10));

    spi_bus_config_t buscfg = {
        .mosi_io_num = mosi,
        .miso_io_num = miso,
        .sclk_io_num = sck,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 260,
    };
    // DMA is required here: WriteBuffer/ReadBuffer transfers can run past the
    // ~64-byte non-DMA FIFO ceiling (SX127x's port never hit this since it
    // wrote the FIFO one byte per SPI transaction instead of bulk transfers).
    esp_err_t err = spi_bus_initialize(host, &buscfg, SPI_DMA_CH_AUTO);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        return err;
    }

    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = 8 * 1000 * 1000,
        .mode = 0,
        .spics_io_num = nss,
        .queue_size = 1,
    };
    err = spi_bus_add_device(host, &devcfg, &dev->spi);
    if (err != ESP_OK) {
        return err;
    }

    wait_busy(dev);
    sx126x_idle(dev); // SetStandby(RC)

    uint8_t reg[1] = { 0x01 }; // DC-DC + LDO
    cmd_write(dev, CMD_SET_REGULATOR_MODE, reg, 1);

    // Wio-SX1262 feeds its TCXO from DIO3 @ 1.8V; voltage code 0x02 = 1.8V,
    // delay in 15.625us steps (~5ms warm-up).
    uint32_t delaySteps = (uint32_t)(5000.0 / 15.625);
    uint8_t tcxo[4] = {
        0x02,
        (uint8_t)(delaySteps >> 16), (uint8_t)(delaySteps >> 8), (uint8_t)delaySteps,
    };
    cmd_write(dev, CMD_SET_DIO3_AS_TCXO_CTRL, tcxo, 4);

    uint8_t calib[1] = { 0x7F }; // calibrate all blocks
    cmd_write(dev, CMD_CALIBRATE, calib, 1);
    vTaskDelay(pdMS_TO_TICKS(10));
    sx126x_idle(dev);

    if (!sx126x_is_connected(dev)) {
        return ESP_FAIL;
    }

    uint8_t packetType[1] = { PACKET_TYPE_LORA };
    cmd_write(dev, CMD_SET_PACKET_TYPE, packetType, 1);

    sx126x_set_frequency(dev, frequency_hz);

    uint8_t paConfig[4] = { 0x04, 0x07, 0x00, 0x01 }; // SX1262 (not SX1261) high-power PA
    cmd_write(dev, CMD_SET_PA_CONFIG, paConfig, 4);
    sx126x_set_tx_power(dev, 14);

    uint8_t baseAddr[2] = { 0x00, 0x00 };
    cmd_write(dev, CMD_SET_BUFFER_BASE_ADDRESS, baseAddr, 2);

    apply_modulation_params(dev);

    uint8_t dio2[1] = { 0x01 }; // this module's antenna switch is driven by DIO2
    cmd_write(dev, CMD_SET_DIO2_AS_RF_SWITCH, dio2, 1);

    // This Wio-SX1262-for-XIAO revision drives its antenna switch from a
    // dedicated GPIO rather than (or in addition to) DIO2 — confirmed on
    // real hardware: RX only started working once this was forced high.
    gpio_set_direction(38, GPIO_MODE_OUTPUT);
    gpio_set_level(38, 1);

    sx126x_idle(dev);
    return ESP_OK;
}
