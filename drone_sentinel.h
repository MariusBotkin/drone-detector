#pragma once

#include <furi.h>
#include <furi_hal.h>
#include <gui/gui.h>
#include <notification/notification_messages.h>
#include <input/input.h>
#include <storage/storage.h>
#include <subghz/devices/devices.h>

#include "nrf24.h"

#define TAG              "DroneSentinel"
#define CONFIG_FILE_PATH APP_DATA_PATH("settings.cfg")

// Bandes Sub-GHz surveillees : FPV/LRS/RC courants dans la couverture CC1101 (300-928 MHz)
#define SUBGHZ_FREQ_COUNT 6
static const uint32_t subghz_scan_freqs[SUBGHZ_FREQ_COUNT] = {
    433920000, // ISM 433 - RC/FPV analogique, jouets
    868350000, // ISM 868 - LRS EU (Crossfire/ExpressLRS)
    915000000, // ISM 915 - LRS US (ExpressLRS/Crossfire)
    923000000, // ISM 923
    390000000, // Telemetrie/RC divers
    868650000,
};

typedef enum {
    SceneMenu,
    SceneRunning,
} Scene;

typedef enum {
    ViewDashboard,
    ViewLog,
    ViewModeCount,
} ViewMode;

#define LOG_CAPACITY 8
typedef struct {
    uint32_t timestamp;
    char label[24];
} LogEntry;

typedef struct {
    float subghz_alarm_rssi; // dBm, ex: -75
    uint8_t nrf24_alarm_pct; // % de canaux actifs sur un sweep, ex: 15
    bool subghz_enabled;
    bool nrf24_enabled;
    bool sound_enabled;
    bool vibro_enabled;
} SentinelConfig;

typedef struct {
    Gui* gui;
    ViewPort* view_port;
    FuriMessageQueue* event_queue;
    NotificationApp* notification;

    Scene scene;
    ViewMode view_mode;
    uint8_t menu_cursor;
    bool show_splash;

    SentinelConfig config;

    // Etat Sub-GHz
    const SubGhzDevice* subghz_device;
    bool subghz_device_ready;
    uint8_t subghz_freq_idx;
    float subghz_rssi;
    float subghz_rssi_peak;
    bool subghz_alert;
    uint32_t subghz_last_hit;

    // Etat nRF24
    Nrf24Handle nrf24;
    bool nrf24_ready;
    Nrf24SweepResult nrf24_result;
    bool nrf24_alert;
    uint32_t nrf24_last_hit;
    uint32_t ble_last_log;

    LogEntry log[LOG_CAPACITY];
    uint8_t log_count;
    uint8_t log_head;

    uint32_t last_beep;
} SentinelApp;

void sentinel_log_add(SentinelApp* app, const char* label);
