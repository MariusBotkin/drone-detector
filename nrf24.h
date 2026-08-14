#pragma once

#include <furi.h>
#include <furi_hal.h>
#include <stdint.h>
#include <stdbool.h>

// Cablage attendu (bus SPI externe "SPI D" du Flipper) :
//   NRF24 CE   -> Flipper pin 6  (PB2)
//   NRF24 CSN  -> Flipper pin 4  (PA4)
//   NRF24 SCK  -> Flipper pin 5  (PB3)
//   NRF24 MOSI -> Flipper pin 2  (PA7)
//   NRF24 MISO -> Flipper pin 3  (PA6)
//   NRF24 GND  -> Flipper pin 8/11/18 (GND)
//   NRF24 VCC  -> Flipper pin 9  (3V3)
//   NRF24 IRQ  -> non connecte

#define NRF24_CHANNEL_MIN 0
#define NRF24_CHANNEL_MAX 83 // couvre 2400-2483 MHz (WiFi/BT/BLE/ISM)
// Canaux d'annonce BLE (advertising) : 2402, 2426, 2480 MHz => RF_CH 2, 26, 80
#define NRF24_BLE_ADV_CH0 2
#define NRF24_BLE_ADV_CH1 26
#define NRF24_BLE_ADV_CH2 80

typedef struct {
    bool present;
} Nrf24Handle;

typedef struct {
    uint8_t channels_scanned;
    uint8_t channels_active;
    bool ble_adv_activity; // porteuse detectee sur au moins un canal d'annonce BLE
    uint8_t activity_pct; // 0-100
} Nrf24SweepResult;

bool nrf24_init(Nrf24Handle* handle);
void nrf24_deinit(Nrf24Handle* handle);

// Balaye tous les canaux 2.4 GHz une fois (~15-20 ms) et rend un rapport d'activite.
Nrf24SweepResult nrf24_sweep(Nrf24Handle* handle);
