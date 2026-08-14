#include "nrf24.h"

#define NRF24_CE_PIN  (&gpio_ext_pb2)
#define NRF24_CSN_PIN (&gpio_ext_pa4)
#define NRF24_SPI     (&furi_hal_spi_bus_handle_external)

// Registres nRF24L01+
#define NRF24_REG_CONFIG    0x00
#define NRF24_REG_EN_AA     0x01
#define NRF24_REG_EN_RXADDR 0x02
#define NRF24_REG_SETUP_AW  0x03
#define NRF24_REG_RF_CH     0x05
#define NRF24_REG_RF_SETUP  0x06
#define NRF24_REG_STATUS    0x07
#define NRF24_REG_RPD       0x09

#define NRF24_CMD_R_REGISTER 0x00
#define NRF24_CMD_W_REGISTER 0x20
#define NRF24_CMD_FLUSH_RX   0xE2

static void nrf24_ce(bool state) {
    furi_hal_gpio_write(NRF24_CE_PIN, state);
}

static uint8_t nrf24_reg_read(uint8_t reg) {
    uint8_t tx[2] = {(uint8_t)(NRF24_CMD_R_REGISTER | (reg & 0x1F)), 0xFF};
    uint8_t rx[2] = {0, 0};
    furi_hal_gpio_write(NRF24_CSN_PIN, false);
    furi_hal_spi_bus_trx(NRF24_SPI, tx, rx, 2, 1000);
    furi_hal_gpio_write(NRF24_CSN_PIN, true);
    return rx[1];
}

static void nrf24_reg_write(uint8_t reg, uint8_t value) {
    uint8_t tx[2] = {(uint8_t)(NRF24_CMD_W_REGISTER | (reg & 0x1F)), value};
    uint8_t rx[2] = {0, 0};
    furi_hal_gpio_write(NRF24_CSN_PIN, false);
    furi_hal_spi_bus_trx(NRF24_SPI, tx, rx, 2, 1000);
    furi_hal_gpio_write(NRF24_CSN_PIN, true);
}

static void nrf24_flush_rx(void) {
    uint8_t tx = NRF24_CMD_FLUSH_RX;
    uint8_t rx = 0;
    furi_hal_gpio_write(NRF24_CSN_PIN, false);
    furi_hal_spi_bus_trx(NRF24_SPI, &tx, &rx, 1, 1000);
    furi_hal_gpio_write(NRF24_CSN_PIN, true);
}

bool nrf24_init(Nrf24Handle* handle) {
    furi_hal_gpio_init_simple(NRF24_CSN_PIN, GpioModeOutputPushPull);
    furi_hal_gpio_write(NRF24_CSN_PIN, true);
    furi_hal_gpio_init(NRF24_CE_PIN, GpioModeOutputPushPull, GpioPullNo, GpioSpeedVeryHigh);
    nrf24_ce(false);

    furi_hal_spi_bus_handle_init(NRF24_SPI);
    furi_hal_spi_acquire(NRF24_SPI);

    // Config : PWR_UP=1, PRIM_RX=1 (mode reception), pas de CRC (on ne lit que RPD)
    nrf24_reg_write(NRF24_REG_CONFIG, 0x03);
    nrf24_reg_write(NRF24_REG_EN_AA, 0x00); // pas d'auto-ack
    nrf24_reg_write(NRF24_REG_EN_RXADDR, 0x00); // pas de pipe de reception ouvert
    nrf24_reg_write(NRF24_REG_SETUP_AW, 0x03);
    // RF_SETUP : 250 kbps, gain max -> seuil de detection de porteuse le plus sensible
    nrf24_reg_write(NRF24_REG_RF_SETUP, 0x27);
    nrf24_flush_rx();

    furi_delay_ms(2);

    uint8_t check = nrf24_reg_read(NRF24_REG_SETUP_AW);
    furi_hal_spi_release(NRF24_SPI);

    handle->present = (check == 0x03);
    return handle->present;
}

void nrf24_deinit(Nrf24Handle* handle) {
    if(handle->present) {
        furi_hal_spi_acquire(NRF24_SPI);
        nrf24_ce(false);
        nrf24_reg_write(NRF24_REG_CONFIG, 0x00);
        furi_hal_spi_release(NRF24_SPI);
    }
    furi_hal_spi_bus_handle_deinit(NRF24_SPI);
    handle->present = false;
}

Nrf24SweepResult nrf24_sweep(Nrf24Handle* handle) {
    Nrf24SweepResult result = {0};
    if(!handle->present) return result;

    furi_hal_spi_acquire(NRF24_SPI);

    for(uint8_t ch = NRF24_CHANNEL_MIN; ch <= NRF24_CHANNEL_MAX; ch++) {
        nrf24_ce(false);
        nrf24_reg_write(NRF24_REG_RF_CH, ch);
        nrf24_ce(true);
        // Le RPD n'est fiable qu'apres un court delai d'etablissement en RX
        furi_delay_us(180);
        uint8_t rpd = nrf24_reg_read(NRF24_REG_RPD) & 0x01;
        nrf24_ce(false);

        result.channels_scanned++;
        if(rpd) {
            result.channels_active++;
            if(ch == NRF24_BLE_ADV_CH0 || ch == NRF24_BLE_ADV_CH1 || ch == NRF24_BLE_ADV_CH2) {
                result.ble_adv_activity = true;
            }
        }
    }

    furi_hal_spi_release(NRF24_SPI);

    if(result.channels_scanned > 0) {
        result.activity_pct = (uint8_t)((result.channels_active * 100u) / result.channels_scanned);
    }
    return result;
}
