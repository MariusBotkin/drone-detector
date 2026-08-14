#include "drone_sentinel.h"
#include <subghz/devices/devices.h>
#include <stdlib.h>
#include <string.h>

typedef enum {
    MenuSubghzEnable,
    MenuSubghzThresh,
    MenuNrf24Enable,
    MenuNrf24Thresh,
    MenuSound,
    MenuVibro,
    MenuStart,
    MenuCount
} MenuItem;

static const NotificationSequence sequence_alert_low = {
    &message_green_255,
    &message_note_c5,
    &message_delay_50,
    &message_sound_off,
    &message_do_not_reset,
    NULL,
};

static const NotificationSequence sequence_alert_high = {
    &message_red_255,
    &message_vibro_on,
    &message_note_c6,
    &message_delay_50,
    &message_sound_off,
    &message_vibro_off,
    &message_do_not_reset,
    NULL,
};

static const NotificationSequence sequence_alert_ble = {
    &message_blue_255,
    &message_vibro_on,
    &message_note_e6,
    &message_delay_25,
    &message_sound_off,
    &message_note_c6,
    &message_delay_25,
    &message_sound_off,
    &message_vibro_off,
    &message_do_not_reset,
    NULL,
};

// === CONFIGURATION ===

static void sentinel_config_set_defaults(SentinelConfig* config) {
    config->subghz_alarm_rssi = -75.0f;
    config->nrf24_alarm_pct = 15;
    config->subghz_enabled = true;
    config->nrf24_enabled = true;
    config->sound_enabled = true;
    config->vibro_enabled = true;
}

static void sentinel_config_load(SentinelConfig* config) {
    Storage* storage = furi_record_open(RECORD_STORAGE);
    storage_simply_mkdir(storage, APP_DATA_PATH(""));
    File* file = storage_file_alloc(storage);

    sentinel_config_set_defaults(config);
    if(storage_file_open(file, CONFIG_FILE_PATH, FSAM_READ, FSOM_OPEN_EXISTING)) {
        storage_file_read(file, config, sizeof(SentinelConfig));
        storage_file_close(file);
    }

    storage_file_free(file);
    furi_record_close(RECORD_STORAGE);
}

static void sentinel_config_save(const SentinelConfig* config) {
    Storage* storage = furi_record_open(RECORD_STORAGE);
    storage_simply_mkdir(storage, APP_DATA_PATH(""));
    File* file = storage_file_alloc(storage);

    if(storage_file_open(file, CONFIG_FILE_PATH, FSAM_WRITE, FSOM_CREATE_ALWAYS)) {
        storage_file_write(file, config, sizeof(SentinelConfig));
        storage_file_close(file);
    }

    storage_file_free(file);
    furi_record_close(RECORD_STORAGE);
}

// === JOURNAL ===

void sentinel_log_add(SentinelApp* app, const char* label) {
    uint8_t idx = (app->log_head + app->log_count) % LOG_CAPACITY;
    if(app->log_count == LOG_CAPACITY) {
        app->log_head = (app->log_head + 1) % LOG_CAPACITY;
    } else {
        app->log_count++;
    }
    app->log[idx].timestamp = furi_hal_rtc_get_timestamp();
    strncpy(app->log[idx].label, label, sizeof(app->log[idx].label) - 1);
    app->log[idx].label[sizeof(app->log[idx].label) - 1] = '\0';
}

// === SUB-GHZ ===
// Sequence calquee sur un scanner Flipper reel et fonctionnel (RocketGod
// Flipper-Zero-Radio-Scanner) : la reception se fait via start_async_rx
// (avec un callback qui ne fait rien, on ne veut que le RSSI), et un
// changement de frequence DOIT toujours suivre exactement cet ordre :
// flush_rx -> stop_async_rx -> idle -> set_frequency -> start_async_rx.
// Sauter une etape (ex: changer la frequence sans arreter l'async rx
// d'abord) est ce qui provoquait le crash/gel precedent.

static void subghz_noop_capture(bool level, uint32_t duration, void* context) {
    UNUSED(level);
    UNUSED(duration);
    UNUSED(context);
}

static bool sentinel_subghz_start(SentinelApp* app) {
    subghz_devices_init();
    // On utilise volontairement le CC1101 interne uniquement : un module
    // externe mal cable/connecte sur le port dedie a provoque des gels/crash
    // (SPI qui ne repond pas comme attendu). Voir README.md.
    app->subghz_device = subghz_devices_get_by_name("cc1101_int");
    if(!app->subghz_device) return false;

    subghz_devices_begin(app->subghz_device);
    subghz_devices_reset(app->subghz_device);
    subghz_devices_load_preset(app->subghz_device, FuriHalSubGhzPresetOok650Async, NULL);

    // Cherche la premiere frequence valide de la liste pour ce firmware/region.
    app->subghz_freq_idx = 0xFF;
    for(uint8_t i = 0; i < SUBGHZ_FREQ_COUNT; i++) {
        if(subghz_devices_is_frequency_valid(app->subghz_device, subghz_scan_freqs[i])) {
            app->subghz_freq_idx = i;
            break;
        }
    }
    if(app->subghz_freq_idx == 0xFF) {
        subghz_devices_end(app->subghz_device);
        app->subghz_device = NULL;
        return false;
    }

    subghz_devices_set_frequency(app->subghz_device, subghz_scan_freqs[app->subghz_freq_idx]);
    subghz_devices_start_async_rx(app->subghz_device, subghz_noop_capture, app);
    return true;
}

static void sentinel_subghz_stop(SentinelApp* app) {
    if(app->subghz_device) {
        subghz_devices_stop_async_rx(app->subghz_device);
        subghz_devices_end(app->subghz_device);
    }
    subghz_devices_deinit();
}

static void sentinel_subghz_hop(SentinelApp* app) {
    if(!app->subghz_device) return;

    app->subghz_freq_idx = (app->subghz_freq_idx + 1) % SUBGHZ_FREQ_COUNT;
    uint32_t freq = subghz_scan_freqs[app->subghz_freq_idx];

    if(subghz_devices_is_frequency_valid(app->subghz_device, freq)) {
        subghz_devices_flush_rx(app->subghz_device);
        subghz_devices_stop_async_rx(app->subghz_device);
        subghz_devices_idle(app->subghz_device);
        subghz_devices_set_frequency(app->subghz_device, freq);
        subghz_devices_start_async_rx(app->subghz_device, subghz_noop_capture, app);
    }

    app->subghz_rssi = subghz_devices_get_rssi(app->subghz_device);
    if(app->subghz_rssi > app->subghz_rssi_peak) {
        app->subghz_rssi_peak = app->subghz_rssi;
    }
}

// === RENDU ===

static void draw_bar(Canvas* canvas, uint8_t x, uint8_t y, uint8_t width, uint8_t pct, bool alert) {
    if(alert) {
        // Barre pleine et inversee = alarme active (evite une ligne de texte en plus)
        canvas_draw_box(canvas, x, y, width, 7);
        canvas_set_color(canvas, ColorWhite);
        canvas_draw_frame(canvas, x, y, width, 7);
        canvas_set_color(canvas, ColorBlack);
        return;
    }
    canvas_draw_frame(canvas, x, y, width, 7);
    uint8_t fill = (uint8_t)((width - 2) * pct / 100);
    if(fill > 0) canvas_draw_box(canvas, x + 1, y + 1, fill, 5);
}

static uint8_t rssi_to_pct(float rssi) {
    // -100 dBm (silence) -> 0%, -40 dBm (fort) -> 100%
    float pct = (rssi + 100.0f) * (100.0f / 60.0f);
    if(pct < 0) pct = 0;
    if(pct > 100) pct = 100;
    return (uint8_t)pct;
}

// Disposition fixe, verifiee pour ne pas superposer de texte :
//   titre        : y 0-12
//   bloc Sub-GHz : en-tete (baseline 22) + barre (25-32)      -> occupe jusqu'a y=32
//   bloc nRF24   : en-tete (baseline 44) + barre (47-54)      -> occupe jusqu'a y=54
//                  + ligne statut optionnelle (baseline 63)
// Les alarmes sont indiquees en inversant la barre (pas de ligne de texte en plus),
// ce qui laisse assez de marge verticale entre les deux blocs.
#define DASH_SUBGHZ_HEADER_Y 22
#define DASH_SUBGHZ_BAR_Y    25
#define DASH_NRF24_HEADER_Y  44
#define DASH_NRF24_BAR_Y     47
#define DASH_NRF24_STATUS_Y  63

static void draw_dashboard(Canvas* canvas, SentinelApp* app) {
    canvas_clear(canvas);
    canvas_set_font(canvas, FontPrimary);
    canvas_draw_str_aligned(canvas, 64, 2, AlignCenter, AlignTop, "Drone Sentinel");
    canvas_draw_line(canvas, 0, 12, 128, 12);

    canvas_set_font(canvas, FontSecondary);
    char buf[32];

    // --- Bloc Sub-GHz ---
    if(app->config.subghz_enabled) {
        snprintf(
            buf,
            sizeof(buf),
            "%lu.%02luMHz %ddBm",
            subghz_scan_freqs[app->subghz_freq_idx] / 1000000,
            (subghz_scan_freqs[app->subghz_freq_idx] / 10000) % 100,
            (int)app->subghz_rssi);
        canvas_draw_str(canvas, 2, DASH_SUBGHZ_HEADER_Y, buf);
        draw_bar(
            canvas, 2, DASH_SUBGHZ_BAR_Y, 124, rssi_to_pct(app->subghz_rssi), app->subghz_alert);
    } else {
        canvas_draw_str(canvas, 2, DASH_SUBGHZ_HEADER_Y, "Sub-GHz: OFF");
    }

    // --- Bloc nRF24 2.4GHz ---
    if(app->config.nrf24_enabled) {
        if(app->nrf24_ready) {
            snprintf(
                buf,
                sizeof(buf),
                "2.4GHz %u/%u ch (%u%%)",
                app->nrf24_result.channels_active,
                app->nrf24_result.channels_scanned,
                app->nrf24_result.activity_pct);
            canvas_draw_str(canvas, 2, DASH_NRF24_HEADER_Y, buf);
            draw_bar(
                canvas,
                2,
                DASH_NRF24_BAR_Y,
                124,
                app->nrf24_result.activity_pct,
                app->nrf24_alert);
            if(app->nrf24_result.ble_adv_activity) {
                canvas_draw_str(canvas, 2, DASH_NRF24_STATUS_Y, "BLE advertising seen");
            }
        } else {
            canvas_draw_str(canvas, 2, DASH_NRF24_HEADER_Y, "nRF24: not found");
        }
    } else {
        canvas_draw_str(canvas, 2, DASH_NRF24_HEADER_Y, "nRF24: OFF");
    }
}

static void draw_log(Canvas* canvas, SentinelApp* app) {
    canvas_clear(canvas);
    canvas_set_font(canvas, FontPrimary);
    canvas_draw_str_aligned(canvas, 64, 2, AlignCenter, AlignTop, "Log");
    canvas_draw_line(canvas, 0, 12, 128, 12);

    canvas_set_font(canvas, FontSecondary);
    if(app->log_count == 0) {
        canvas_draw_str_aligned(canvas, 64, 30, AlignCenter, AlignCenter, "No detections");
        return;
    }

    for(uint8_t i = 0; i < app->log_count && i < 5; i++) {
        uint8_t idx = (app->log_head + app->log_count - 1 - i) % LOG_CAPACITY;
        canvas_draw_str(canvas, 2, 22 + i * 10, app->log[idx].label);
    }
}

static void draw_menu(Canvas* canvas, SentinelApp* app) {
    canvas_clear(canvas);
    canvas_set_font(canvas, FontPrimary);
    canvas_draw_str_aligned(canvas, 64, 2, AlignCenter, AlignTop, "Drone Sentinel");
    canvas_set_font(canvas, FontSecondary);

    char labels[MenuCount][32];
    snprintf(
        labels[MenuSubghzEnable],
        32,
        "Sub-GHz scan: %s",
        app->config.subghz_enabled ? "ON" : "OFF");
    snprintf(
        labels[MenuSubghzThresh], 32, "Sub-GHz thresh: %ddBm", (int)app->config.subghz_alarm_rssi);
    snprintf(
        labels[MenuNrf24Enable], 32, "2.4GHz scan: %s", app->config.nrf24_enabled ? "ON" : "OFF");
    snprintf(labels[MenuNrf24Thresh], 32, "2.4GHz thresh: %u%%", app->config.nrf24_alarm_pct);
    snprintf(labels[MenuSound], 32, "Sound: %s", app->config.sound_enabled ? "ON" : "OFF");
    snprintf(labels[MenuVibro], 32, "Vibration: %s", app->config.vibro_enabled ? "ON" : "OFF");
    snprintf(labels[MenuStart], 32, "START");

    // Liste defilante : 4 lignes visibles a la fois, espacees de 12px (comme
    // flight_monitor.c) pour laisser assez de place a la police FontSecondary.
    const uint8_t visible_items = 4;
    uint8_t start_item = 0;
    if(app->menu_cursor >= visible_items) {
        start_item = app->menu_cursor - visible_items + 1;
    }

    for(uint8_t i = 0; i < visible_items && (start_item + i) < MenuCount; i++) {
        uint8_t item_idx = start_item + i;
        uint8_t y = 15 + i * 12;

        if(app->menu_cursor == item_idx) {
            canvas_draw_box(canvas, 0, y - 2, 128, 12);
            canvas_set_color(canvas, ColorWhite);
        } else {
            canvas_set_color(canvas, ColorBlack);
        }
        canvas_draw_str(canvas, 4, y + 7, labels[item_idx]);
        canvas_set_color(canvas, ColorBlack);
    }

    if(MenuCount > visible_items) {
        uint8_t scroll_height = 50;
        uint8_t scroll_y = 13;
        uint8_t slider_height = (visible_items * scroll_height) / MenuCount;
        uint8_t max_slider_pos = scroll_height - slider_height;
        uint8_t slider_pos = (start_item * max_slider_pos) / (MenuCount - visible_items);

        canvas_draw_frame(canvas, 125, scroll_y, 3, scroll_height);
        canvas_draw_box(canvas, 126, scroll_y + slider_pos, 1, slider_height);
    }
}

static void render_callback(Canvas* canvas, void* ctx) {
    SentinelApp* app = ctx;
    if(app->show_splash) {
        canvas_clear(canvas);
        canvas_set_font(canvas, FontPrimary);
        canvas_draw_str_aligned(canvas, 64, 20, AlignCenter, AlignCenter, "Drone Sentinel");
        canvas_set_font(canvas, FontSecondary);
        canvas_draw_str_aligned(canvas, 64, 36, AlignCenter, AlignCenter, "Passive RF scanner");
        canvas_draw_str_aligned(canvas, 64, 48, AlignCenter, AlignCenter, "Sub-GHz + nRF24");
        return;
    }

    if(app->scene == SceneMenu) {
        draw_menu(canvas, app);
        return;
    }

    switch(app->view_mode) {
    case ViewLog:
        draw_log(canvas, app);
        break;
    default:
        draw_dashboard(canvas, app);
        break;
    }
}

static void input_callback(InputEvent* input_event, void* ctx) {
    FuriMessageQueue* event_queue = ctx;
    furi_message_queue_put(event_queue, input_event, FuriWaitForever);
}

// === ALERTES ===

static void sentinel_check_alerts(SentinelApp* app) {
    uint32_t now = furi_get_tick();

    bool subghz_hit =
        app->config.subghz_enabled && app->subghz_rssi > app->config.subghz_alarm_rssi;
    bool nrf24_hit = app->config.nrf24_enabled && app->nrf24_ready &&
                      app->nrf24_result.activity_pct >= app->config.nrf24_alarm_pct;
    bool ble_hit = app->config.nrf24_enabled && app->nrf24_ready &&
                   app->nrf24_result.ble_adv_activity;

    app->subghz_alert = subghz_hit;
    app->nrf24_alert = nrf24_hit || ble_hit;

    if(!app->config.sound_enabled && !app->config.vibro_enabled) return;

    const NotificationSequence* seq = NULL;
    uint32_t interval = 0;

    if(ble_hit) {
        seq = &sequence_alert_ble;
        interval = 600;
        if(now - app->ble_last_log > 5000) {
            sentinel_log_add(app, "BLE adv activity");
            app->ble_last_log = now;
        }
    } else if(nrf24_hit) {
        seq = &sequence_alert_high;
        interval = 400;
        if(now - app->nrf24_last_hit > 3000) {
            char lbl[24];
            snprintf(lbl, sizeof(lbl), "2.4GHz %u%%", app->nrf24_result.activity_pct);
            sentinel_log_add(app, lbl);
            app->nrf24_last_hit = now;
        }
    } else if(subghz_hit) {
        seq = &sequence_alert_low;
        interval = 700;
        if(now - app->subghz_last_hit > 3000) {
            char lbl[24];
            snprintf(
                lbl,
                sizeof(lbl),
                "RF %lu MHz",
                subghz_scan_freqs[app->subghz_freq_idx] / 1000000);
            sentinel_log_add(app, lbl);
            app->subghz_last_hit = now;
        }
    }

    if(seq && (now - app->last_beep >= interval)) {
        notification_message(app->notification, seq);
        app->last_beep = now;
    }
}

// === CYCLE DE VIE ===

static SentinelApp* sentinel_alloc(void) {
    SentinelApp* app = malloc(sizeof(SentinelApp));
    memset(app, 0, sizeof(SentinelApp));

    app->view_port = view_port_alloc();
    app->event_queue = furi_message_queue_alloc(8, sizeof(InputEvent));
    app->notification = furi_record_open(RECORD_NOTIFICATION);
    app->gui = furi_record_open(RECORD_GUI);

    sentinel_config_load(&app->config);

    app->scene = SceneMenu;
    app->menu_cursor = 0;
    app->view_mode = ViewDashboard;
    app->show_splash = true;
    app->subghz_rssi = -100.0f;
    app->subghz_rssi_peak = -100.0f;

    gui_add_view_port(app->gui, app->view_port, GuiLayerFullscreen);
    view_port_draw_callback_set(app->view_port, render_callback, app);
    view_port_input_callback_set(app->view_port, input_callback, app->event_queue);

    return app;
}

static void sentinel_free(SentinelApp* app) {
    gui_remove_view_port(app->gui, app->view_port);
    view_port_free(app->view_port);
    furi_message_queue_free(app->event_queue);
    furi_record_close(RECORD_NOTIFICATION);
    furi_record_close(RECORD_GUI);
    free(app);
}

int32_t drone_sentinel_app(void* p) {
    UNUSED(p);
    SentinelApp* app = sentinel_alloc();

    view_port_update(app->view_port);
    furi_delay_ms(2000);
    app->show_splash = false;

    InputEvent event;
    uint32_t last_draw = 0;
    bool running = true;

    while(running) {
        if(furi_message_queue_get(app->event_queue, &event, 10) == FuriStatusOk) {
            if(event.type == InputTypeShort || event.type == InputTypeRepeat) {
                if(app->scene == SceneMenu) {
                    if(event.key == InputKeyUp) {
                        app->menu_cursor =
                            (app->menu_cursor == 0) ? MenuCount - 1 : app->menu_cursor - 1;
                    } else if(event.key == InputKeyDown) {
                        app->menu_cursor = (app->menu_cursor + 1) % MenuCount;
                    } else if(event.key == InputKeyLeft || event.key == InputKeyRight) {
                        int8_t dir = (event.key == InputKeyRight) ? 1 : -1;
                        switch(app->menu_cursor) {
                        case MenuSubghzEnable:
                            app->config.subghz_enabled = !app->config.subghz_enabled;
                            break;
                        case MenuSubghzThresh:
                            app->config.subghz_alarm_rssi += dir * 2.0f;
                            if(app->config.subghz_alarm_rssi < -95.0f)
                                app->config.subghz_alarm_rssi = -95.0f;
                            if(app->config.subghz_alarm_rssi > -30.0f)
                                app->config.subghz_alarm_rssi = -30.0f;
                            break;
                        case MenuNrf24Enable:
                            app->config.nrf24_enabled = !app->config.nrf24_enabled;
                            break;
                        case MenuNrf24Thresh:
                            app->config.nrf24_alarm_pct =
                                (uint8_t)CLAMP(app->config.nrf24_alarm_pct + dir * 5, 90, 5);
                            break;
                        case MenuSound:
                            app->config.sound_enabled = !app->config.sound_enabled;
                            break;
                        case MenuVibro:
                            app->config.vibro_enabled = !app->config.vibro_enabled;
                            break;
                        default:
                            break;
                        }
                        sentinel_config_save(&app->config);
                    } else if(event.key == InputKeyOk) {
                        if(app->menu_cursor == MenuStart) {
                            app->scene = SceneRunning;
                            app->view_mode = ViewDashboard;

                            if(app->config.subghz_enabled) {
                                app->subghz_device_ready = sentinel_subghz_start(app);
                            }
                            if(app->config.nrf24_enabled) {
                                app->nrf24_ready = nrf24_init(&app->nrf24);
                            }
                        }
                    } else if(event.key == InputKeyBack) {
                        running = false;
                    }
                } else {
                    // SceneRunning
                    if(event.key == InputKeyBack) {
                        if(app->subghz_device_ready) sentinel_subghz_stop(app);
                        if(app->nrf24_ready) nrf24_deinit(&app->nrf24);
                        app->subghz_device_ready = false;
                        app->nrf24_ready = false;
                        app->scene = SceneMenu;
                    } else if(event.key == InputKeyOk) {
                        app->view_mode = (app->view_mode + 1) % ViewModeCount;
                    }
                }
            }
        }

        if(app->scene == SceneRunning) {
            if(app->subghz_device_ready) {
                sentinel_subghz_hop(app);
            }
            if(app->nrf24_ready) {
                app->nrf24_result = nrf24_sweep(&app->nrf24);
            }
            sentinel_check_alerts(app);
        }

        uint32_t now = furi_get_tick();
        if(now - last_draw >= 100) {
            view_port_update(app->view_port);
            last_draw = now;
        }
    }

    if(app->subghz_device_ready) sentinel_subghz_stop(app);
    if(app->nrf24_ready) nrf24_deinit(&app->nrf24);

    sentinel_free(app);
    return 0;
}
