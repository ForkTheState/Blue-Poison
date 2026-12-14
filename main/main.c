#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_system.h"
#include "esp_mac.h"
#include "bootloader_random.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_log.h"
#include "esp_random.h"
#include "driver/gpio.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_http_server.h"
#include "esp_ota_ops.h"
#include "esp_app_format.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "web_config_html.h"

#ifndef CONFIG_BT_NIMBLE_EXT_ADV
    #error "BluePoison requires a BLE 5.0 target with CONFIG_BT_NIMBLE_EXT_ADV=y (esp32c3, esp32c5, esp32c6, esp32s3)"
#endif

#ifdef CONFIG_IDF_TARGET_ESP32C3
    #define BOOT_BTN_PIN 9
#endif

#ifdef CONFIG_IDF_TARGET_ESP32C6
    #define RF_SW_PWR_PIN  3
    #define RF_ANT_SEL_PIN 14
    #define HAS_LED
    #define USER_LED_PIN   15
    #define USER_LED_ON    0
    #define USER_LED_OFF   1
    #define BOOT_BTN_PIN   9
#endif

#ifdef CONFIG_IDF_TARGET_ESP32C5
    #define HAS_LED
    #define USER_LED_PIN 27
    #define USER_LED_ON  0
    #define USER_LED_OFF 1
    #define BOOT_BTN_PIN 28
#endif

#ifdef CONFIG_IDF_TARGET_ESP32S3
    #define HAS_LED
    #define USER_LED_PIN 21
    #define USER_LED_ON  0
    #define USER_LED_OFF 1
    #define BOOT_BTN_PIN 0
#endif

#ifndef BOOT_BTN_PIN
    #define BOOT_BTN_PIN 0
#endif

#if defined(CONFIG_IDF_TARGET_ESP32C3) || defined(CONFIG_IDF_TARGET_ESP32C5)
    #define MAX_LEGACY_GHOSTS      3000
    #define MAX_EXT_GHOSTS         64
    #define DEFAULT_RESERVE_TARGET 500
#else
    #define MAX_LEGACY_GHOSTS      4000
    #define MAX_EXT_GHOSTS         128
    #define DEFAULT_RESERVE_TARGET 1000
#endif

#define MAX_LEGACY_PAYLOAD 31
#define MAX_EXT_PAYLOAD    251

#define STATUS_LOG_TICKS pdMS_TO_TICKS(10000)

// Radio time-slicing base interval (ms)
#define SCAN_ITVL_MS             100
#define SCAN_CHARGE_WIN_1M_MS    80
#define SCAN_CHARGE_WIN_CODED_MS 20

#define ADV_ITVL_MIN BLE_GAP_ADV_ITVL_MS(20)
#define ADV_ITVL_MAX BLE_GAP_ADV_ITVL_MS(30)

#if defined(CONFIG_BT_NIMBLE_MAX_EXT_ADV_INSTANCES) && (CONFIG_BT_NIMBLE_MAX_EXT_ADV_INSTANCES >= 4)
    #define EXT_ADV_SLOT_COUNT 4
#else
    #define EXT_ADV_SLOT_COUNT 1
#endif

// Setup / OTA SoftAP settings
#define SETUP_AP_SSID              "BluePoison"
#define SETUP_AP_PASS              "BluePoison"
#define SETUP_TIMEOUT_MS           60000
#define SETUP_DISCONNECT_TIMEOUT_MS 10000

// NVS storage for runtime config
#define NVS_NS_CONFIG  "bluepoison"
#define NVS_KEY_CONFIG "cfg"
#define BP_CFG_MAGIC   0x42504347u // "BPCG"
#define BP_CFG_VERSION 1

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t listen_pct;        // 10..90 (% listen during STATE_ACTIVE)
    uint16_t adv_slots;         // 1..EXT_ADV_SLOT_COUNT
    uint16_t active_jitter_min; // ms
    uint16_t active_jitter_max; // ms
    uint16_t drain_jitter_min;  // ms
    uint16_t drain_jitter_max;  // ms
    uint16_t reserve_target;    // packets
    uint16_t drain_limit;       // packets
    uint16_t charge_fallback_s; // seconds
} bp_config_t;

typedef struct {
    uint8_t mac[6];
    uint8_t payload[MAX_LEGACY_PAYLOAD];
    uint8_t payload_len;
} legacy_ghost_t;

typedef struct {
    uint8_t mac[6];
    uint8_t payload[MAX_EXT_PAYLOAD];
    uint8_t payload_len;
    uint8_t prim_phy;
    uint8_t sec_phy;
    uint8_t sid;
} ext_ghost_t;

typedef struct {
    bool is_ext;
    union {
        legacy_ghost_t legacy;
        ext_ghost_t ext;
    };
} ghost_item_t;

typedef enum {
    STATE_CHARGING = 0,
    STATE_ACTIVE,
    STATE_DRAIN_ONLY
} sponge_state_t;

typedef struct {
    bool configured;
    uint8_t legacy_pdu;
    uint8_t prim_phy;
    uint8_t sec_phy;
    uint8_t sid;
} ext_slot_state_t;

static legacy_ghost_t *legacy_fleet = NULL;
static int legacy_count = 0;

static ext_ghost_t *ext_fleet = NULL;
static int ext_count = 0;

static ext_slot_state_t ext_slots[EXT_ADV_SLOT_COUNT];
static uint8_t next_ext_slot = 0;

static bp_config_t s_cfg;
static SemaphoreHandle_t fleet_mutex = NULL;
static TaskHandle_t sponge_task_handle = NULL;
static uint8_t factory_bt_mac_le[6];
static bool factory_bt_mac_known = false;
static uint32_t rx_packets_total = 0;
static uint32_t rx_packets_stored = 0;
static uint32_t tx_ghosts_sent = 0;

static volatile bool enter_setup_requested = false;
static volatile bool sponge_paused = false;
static volatile bool setup_client_connected = false;
static volatile bool setup_exit_requested = false;
static volatile bool ota_in_progress = false;
static const char *volatile setup_exit_status = "SAVED";
static httpd_handle_t s_httpd = NULL;
static esp_netif_t *s_ap_netif = NULL;

static const char *TAG = "BLUE_POISON";
static const char *SETUP_TAG = "BP_SETUP";

static void set_default_config(bp_config_t *cfg) {
    memset(cfg, 0, sizeof(*cfg));
    cfg->magic = BP_CFG_MAGIC;
    cfg->version = BP_CFG_VERSION;
    cfg->listen_pct = 50;
    cfg->adv_slots = EXT_ADV_SLOT_COUNT;
    cfg->active_jitter_min = 30;
    cfg->active_jitter_max = 50;
    cfg->drain_jitter_min = 15;
    cfg->drain_jitter_max = 35;
    cfg->reserve_target = DEFAULT_RESERVE_TARGET;
    cfg->drain_limit = MAX_LEGACY_GHOSTS;
    cfg->charge_fallback_s = 90;
}

static uint16_t clamp_u16(int v, int lo, int hi) {
    if (v < lo) return (uint16_t)lo;
    if (v > hi) return (uint16_t)hi;
    return (uint16_t)v;
}

static void clamp_config(bp_config_t *cfg) {
    cfg->magic = BP_CFG_MAGIC;
    cfg->version = BP_CFG_VERSION;
    cfg->listen_pct = clamp_u16(cfg->listen_pct, 10, 90);
    cfg->adv_slots = clamp_u16(cfg->adv_slots, 1, EXT_ADV_SLOT_COUNT);
    cfg->active_jitter_min = clamp_u16(cfg->active_jitter_min, 10, 1000);
    cfg->active_jitter_max = clamp_u16(cfg->active_jitter_max, cfg->active_jitter_min, 1000);
    cfg->drain_jitter_min = clamp_u16(cfg->drain_jitter_min, 10, 500);
    cfg->drain_jitter_max = clamp_u16(cfg->drain_jitter_max, cfg->drain_jitter_min, 500);
    cfg->reserve_target = clamp_u16(cfg->reserve_target, 50, MAX_LEGACY_GHOSTS);
    cfg->drain_limit = clamp_u16(cfg->drain_limit, cfg->reserve_target, MAX_LEGACY_GHOSTS);
    cfg->charge_fallback_s = clamp_u16(cfg->charge_fallback_s, 10, 300);
}

static void load_config_from_nvs(void) {
    set_default_config(&s_cfg);

    nvs_handle_t h;
    if (nvs_open(NVS_NS_CONFIG, NVS_READONLY, &h) != ESP_OK) {
        return;
    }

    bp_config_t loaded;
    size_t sz = sizeof(loaded);
    esp_err_t err = nvs_get_blob(h, NVS_KEY_CONFIG, &loaded, &sz);
    nvs_close(h);

    if (err == ESP_OK && sz == sizeof(loaded) &&
        loaded.magic == BP_CFG_MAGIC && loaded.version == BP_CFG_VERSION) {
        s_cfg = loaded;
        clamp_config(&s_cfg);
        ESP_LOGI(TAG, "Loaded NVS config: %u/%u split, %u slots, res=%u, max=%u",
                 s_cfg.listen_pct, 100 - s_cfg.listen_pct, s_cfg.adv_slots,
                 s_cfg.reserve_target, s_cfg.drain_limit);
    }
}

static esp_err_t save_config_to_nvs(const bp_config_t *cfg) {
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NS_CONFIG, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_set_blob(h, NVS_KEY_CONFIG, cfg, sizeof(*cfg));
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    return err;
}

static void compute_active_scan_windows(uint16_t *win_1m, uint16_t *win_coded) {
    uint16_t total_ms = s_cfg.listen_pct;
    uint16_t coded = (uint16_t)((total_ms * 3 + 5) / 10);
    if (coded < 5) {
        coded = 5;
    }
    if (coded > total_ms - 5) {
        coded = total_ms - 5;
    }
    *win_coded = coded;
    *win_1m = total_ms - coded;
}

static void absorb_legacy_packet(const uint8_t *mac, uint8_t len, const uint8_t *data) {
    if (legacy_fleet == NULL || legacy_count >= MAX_LEGACY_GHOSTS || len == 0 || len > MAX_LEGACY_PAYLOAD) {
        return;
    }
    memcpy(legacy_fleet[legacy_count].mac, mac, 6);
    legacy_fleet[legacy_count].payload_len = len;
    memcpy(legacy_fleet[legacy_count].payload, data, len);
    legacy_count++;
    rx_packets_stored++;
    ESP_LOGD(TAG, "Absorbed legacy %d / %d", legacy_count, MAX_LEGACY_GHOSTS);
}

static uint8_t sanitize_prim_phy(uint8_t phy) {
    return (phy == BLE_HCI_LE_PHY_CODED) ? BLE_HCI_LE_PHY_CODED : BLE_HCI_LE_PHY_1M;
}

static uint8_t sanitize_sec_phy(uint8_t phy) {
    if (phy == BLE_HCI_LE_PHY_2M || phy == BLE_HCI_LE_PHY_CODED) {
        return phy;
    }
    return BLE_HCI_LE_PHY_1M;
}

static void absorb_ext_packet(const struct ble_gap_ext_disc_desc *desc) {
    if (ext_fleet == NULL || ext_count >= MAX_EXT_GHOSTS) {
        return;
    }
    if (desc->data_status != BLE_GAP_EXT_ADV_DATA_STATUS_COMPLETE) {
        return;
    }
    uint8_t len = desc->length_data;
    if (len == 0 || len > MAX_EXT_PAYLOAD) {
        return;
    }
    memcpy(ext_fleet[ext_count].mac, desc->addr.val, 6);
    ext_fleet[ext_count].payload_len = len;
    memcpy(ext_fleet[ext_count].payload, desc->data, len);
    ext_fleet[ext_count].prim_phy = sanitize_prim_phy(desc->prim_phy);
    ext_fleet[ext_count].sec_phy = sanitize_sec_phy(desc->sec_phy);
    ext_fleet[ext_count].sid = (desc->sid <= 0x0F) ? desc->sid : 0;
    ext_count++;
    rx_packets_stored++;
    ESP_LOGD(TAG, "Absorbed ext %d / %d", ext_count, MAX_EXT_GHOSTS);
}

static int ble_sniff_cb(struct ble_gap_event *event, void *arg) {
    if (event->type != BLE_GAP_EVENT_EXT_DISC || enter_setup_requested) {
        return 0;
    }

    if (xSemaphoreTake(fleet_mutex, pdMS_TO_TICKS(10)) != pdTRUE) {
        return 0;
    }

    rx_packets_total++;

    const struct ble_gap_ext_disc_desc *d = &event->ext_disc;
    if (d->props & BLE_HCI_ADV_LEGACY_MASK) {
        absorb_legacy_packet(d->addr.val, d->length_data, d->data);
    } else {
        absorb_ext_packet(d);
    }

    xSemaphoreGive(fleet_mutex);
    return 0;
}

static int get_fleet_stats(int *out_legacy, int *out_ext, uint32_t *out_rx_total, uint32_t *out_rx_stored) {
    int total = 0;
    if (xSemaphoreTake(fleet_mutex, portMAX_DELAY) == pdTRUE) {
        if (out_legacy) {
            *out_legacy = legacy_count;
        }
        if (out_ext) {
            *out_ext = ext_count;
        }
        if (out_rx_total) {
            *out_rx_total = rx_packets_total;
        }
        if (out_rx_stored) {
            *out_rx_stored = rx_packets_stored;
        }
        total = legacy_count + ext_count;
        xSemaphoreGive(fleet_mutex);
    }
    return total;
}

static bool pop_random_ghost(ghost_item_t *out) {
    bool popped = false;
    if (xSemaphoreTake(fleet_mutex, portMAX_DELAY) == pdTRUE) {
        int total = legacy_count + ext_count;
        if (total > 0) {
            int r = esp_random() % total;
            if (r < legacy_count) {
                out->is_ext = false;
                out->legacy = legacy_fleet[r];
                int last = --legacy_count;
                if (r != last) {
                    legacy_fleet[r] = legacy_fleet[last];
                }
            } else {
                int er = r - legacy_count;
                out->is_ext = true;
                out->ext = ext_fleet[er];
                int last = --ext_count;
                if (er != last) {
                    ext_fleet[er] = ext_fleet[last];
                }
            }
            popped = true;
        }
        xSemaphoreGive(fleet_mutex);
    }
    return popped;
}

static bool is_valid_nimble_rnd_mac(const uint8_t *mac) {
    uint8_t type_bits = mac[5] & 0xC0;
    if (type_bits != 0x00 && type_bits != 0xC0) {
        return false;
    }
    bool all_zero = ((mac[0] | mac[1] | mac[2] | mac[3] | mac[4] | (mac[5] & 0x3F)) == 0);
    bool all_one  = ((mac[0] & mac[1] & mac[2] & mac[3] & mac[4] & (mac[5] | 0xC0)) == 0xFF);
    return !all_zero && !all_one;
}

static bool prepare_safe_random_mac(const uint8_t *src_mac, uint8_t *out_mac) {
    memcpy(out_mac, src_mac, 6);
    if (!is_valid_nimble_rnd_mac(out_mac)) {
        // NimBLE only accepts NRPA (00xxxxxx) or Static Random (11xxxxxx) with mixed random bits.
        out_mac[5] = (out_mac[5] & 0x3F) | 0xC0;
        if ((out_mac[0] | out_mac[1] | out_mac[2] | out_mac[3] | out_mac[4] | (out_mac[5] & 0x3F)) == 0) {
            out_mac[0] = 0x01;
        } else if ((out_mac[0] & out_mac[1] & out_mac[2] & out_mac[3] & out_mac[4] & (out_mac[5] | 0xC0)) == 0xFF) {
            out_mac[0] = 0xFE;
        }
    }
    if (factory_bt_mac_known && memcmp(out_mac, factory_bt_mac_le, 6) == 0) {
        return false;
    }
    return true;
}

static int set_playback_ext_addr(uint8_t instance, const uint8_t *mac) {
    ble_addr_t addr = { .type = BLE_ADDR_RANDOM };
    if (!prepare_safe_random_mac(mac, addr.val)) {
        return BLE_HS_EINVAL;
    }
    return ble_gap_ext_adv_set_addr(instance, &addr);
}

static int play_ghost(const ghost_item_t *item) {
    uint8_t slot_count = (uint8_t)s_cfg.adv_slots;
    uint8_t instance = next_ext_slot % slot_count;
    next_ext_slot = (instance + 1) % slot_count;
    ext_slot_state_t *slot = &ext_slots[instance];

    struct ble_gap_ext_adv_params ext_params;
    memset(&ext_params, 0, sizeof(ext_params));
    ext_params.own_addr_type = BLE_OWN_ADDR_RANDOM;
    ext_params.itvl_min = ADV_ITVL_MIN;
    ext_params.itvl_max = ADV_ITVL_MAX;
    ext_params.tx_power = 127; // Host has no preference

    const uint8_t *mac;
    const uint8_t *payload;
    uint8_t payload_len;

    if (!item->is_ext) {
        mac = item->legacy.mac;
        payload = item->legacy.payload;
        payload_len = item->legacy.payload_len;
        ext_params.legacy_pdu = 1;
        ext_params.primary_phy = BLE_HCI_LE_PHY_1M;
        ext_params.secondary_phy = BLE_HCI_LE_PHY_1M;
        ext_params.sid = 0;
    } else {
        mac = item->ext.mac;
        payload = item->ext.payload;
        payload_len = item->ext.payload_len;
        ext_params.legacy_pdu = 0;
        ext_params.primary_phy = item->ext.prim_phy;
        ext_params.secondary_phy = item->ext.sec_phy;
        ext_params.sid = item->ext.sid;
    }

    if (ble_gap_ext_adv_active(instance)) {
        int stop_rc = ble_gap_ext_adv_stop(instance);
        if (stop_rc != 0 && stop_rc != BLE_HS_EALREADY) {
            ESP_LOGW(TAG, "ble_gap_ext_adv_stop(%u) failed: rc=%d", instance, stop_rc);
        }
    }

    bool need_reconfig = !slot->configured ||
                         (ext_params.legacy_pdu != slot->legacy_pdu) ||
                         (ext_params.primary_phy != slot->prim_phy) ||
                         (ext_params.secondary_phy != slot->sec_phy) ||
                         (ext_params.sid != slot->sid);

    int rc = 0;
    if (need_reconfig) {
        // Clear previous set data/mode only when switching PDU mode/PHY/SID.
        int rm_rc = ble_gap_ext_adv_remove(instance);
        if (rm_rc != 0 && rm_rc != BLE_HS_EALREADY) {
            ESP_LOGW(TAG, "ble_gap_ext_adv_remove(%u) failed: rc=%d", instance, rm_rc);
        }
        slot->configured = false;

        rc = ble_gap_ext_adv_configure(instance, &ext_params, NULL, NULL, NULL);
        if (rc != 0) {
            ESP_LOGW(TAG, "ble_gap_ext_adv_configure(%u) failed: rc=%d", instance, rc);
            return rc;
        }
        slot->configured = true;
        slot->legacy_pdu = ext_params.legacy_pdu;
        slot->prim_phy = ext_params.primary_phy;
        slot->sec_phy = ext_params.secondary_phy;
        slot->sid = ext_params.sid;
    }

    rc = set_playback_ext_addr(instance, mac);
    if (rc != 0) {
        ESP_LOGW(TAG, "set_playback_ext_addr failed: rc=%d", rc);
        return rc;
    }

    struct os_mbuf *adv_data = ble_hs_mbuf_from_flat(payload, payload_len);
    if (adv_data == NULL) {
        ESP_LOGW(TAG, "ble_hs_mbuf_from_flat failed (len=%u)", payload_len);
        return BLE_HS_ENOMEM;
    }

    // ble_gap_ext_adv_set_data frees adv_data unconditionally (even on error).
    rc = ble_gap_ext_adv_set_data(instance, adv_data);
    if (rc != 0) {
        ESP_LOGW(TAG, "ble_gap_ext_adv_set_data failed: rc=%d", rc);
        return rc;
    }

    rc = ble_gap_ext_adv_start(instance, 0, 0);
    if (rc != 0) {
        ESP_LOGW(TAG, "ble_gap_ext_adv_start failed: rc=%d", rc);
    }
    return rc;
}

static void configure_scan_for_state(sponge_state_t state, bool force_restart) {
    if (state == STATE_DRAIN_ONLY) {
        if (ble_gap_disc_active()) {
            int cancel_rc = ble_gap_disc_cancel();
            if (cancel_rc != 0 && cancel_rc != BLE_HS_EALREADY) {
                ESP_LOGW(TAG, "ble_gap_disc_cancel failed: rc=%d", cancel_rc);
            }
            vTaskDelay(pdMS_TO_TICKS(20));
        }
        return;
    }

    if (force_restart && ble_gap_disc_active()) {
        int cancel_rc = ble_gap_disc_cancel();
        if (cancel_rc != 0 && cancel_rc != BLE_HS_EALREADY) {
            ESP_LOGW(TAG, "ble_gap_disc_cancel failed: rc=%d", cancel_rc);
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }

    if (ble_gap_disc_active()) {
        return;
    }

    ble_addr_t scan_addr;
    int rc = ble_hs_id_gen_rnd(1, &scan_addr);
    if (rc == 0) {
        rc = ble_hs_id_set_rnd(scan_addr.val);
    }
    if (rc != 0) {
        ESP_LOGE(TAG, "Failed to set random scan address: rc=%d", rc);
        return;
    }

    uint16_t win_1m = SCAN_CHARGE_WIN_1M_MS;
    uint16_t win_coded = SCAN_CHARGE_WIN_CODED_MS;
    if (state == STATE_ACTIVE) {
        compute_active_scan_windows(&win_1m, &win_coded);
    }

    struct ble_gap_ext_disc_params uncoded_params;
    memset(&uncoded_params, 0, sizeof(uncoded_params));
    uncoded_params.itvl = BLE_GAP_SCAN_ITVL_MS(SCAN_ITVL_MS);
    uncoded_params.window = BLE_GAP_SCAN_WIN_MS(win_1m);
    uncoded_params.passive = 1;

    struct ble_gap_ext_disc_params coded_params;
    memset(&coded_params, 0, sizeof(coded_params));
    coded_params.itvl = BLE_GAP_SCAN_ITVL_MS(SCAN_ITVL_MS);
    coded_params.window = BLE_GAP_SCAN_WIN_MS(win_coded);
    coded_params.passive = 1;

    const uint8_t filter_duplicates = 0;
    rc = ble_gap_ext_disc(BLE_OWN_ADDR_RANDOM, 0, 0, filter_duplicates, 0, 0,
                          &uncoded_params, &coded_params, ble_sniff_cb, NULL);

    if (rc != 0 && rc != BLE_HS_EALREADY) {
        ESP_LOGE(TAG, "Scan start failed: rc=%d", rc);
    }
}

static void stop_playback_adv(void) {
    for (uint8_t inst = 0; inst < EXT_ADV_SLOT_COUNT; inst++) {
        if (ble_gap_ext_adv_active(inst)) {
            int rc = ble_gap_ext_adv_stop(inst);
            if (rc != 0 && rc != BLE_HS_EALREADY) {
                ESP_LOGW(TAG, "ble_gap_ext_adv_stop(%u) failed: rc=%d", inst, rc);
            }
        }
    }
}

static int random_range_ms(uint16_t min_ms, uint16_t max_ms) {
    if (max_ms <= min_ms) {
        return (int)min_ms;
    }
    return (int)min_ms + (int)(esp_random() % (uint32_t)(max_ms - min_ms + 1));
}

void rolling_sponge_task(void *pvParameters) {
    sponge_state_t state = STATE_CHARGING;
    TickType_t charge_start = xTaskGetTickCount();
    TickType_t last_status_log = charge_start;

    uint16_t win_1m = 0, win_coded = 0;
    compute_active_scan_windows(&win_1m, &win_coded);
    ESP_LOGW(TAG, "=== FILLING RESERVOIR (target=%u, max=%u, split=%u/%u [%ums 1M + %ums Coded], slots=%u) ===",
             s_cfg.reserve_target, s_cfg.drain_limit,
             s_cfg.listen_pct, 100 - s_cfg.listen_pct, win_1m, win_coded, s_cfg.adv_slots);

    configure_scan_for_state(state, false);

    while (1) {
        if (enter_setup_requested) {
            stop_playback_adv();
            if (ble_gap_disc_active()) {
                ble_gap_disc_cancel();
            }
            sponge_paused = true;
            vTaskSuspend(NULL);
        }

        configure_scan_for_state(state, false);

        if (state == STATE_CHARGING) {
            int l_cnt = 0;
            int e_cnt = 0;
            uint32_t rx_tot = 0;
            uint32_t rx_str = 0;
            int total = get_fleet_stats(&l_cnt, &e_cnt, &rx_tot, &rx_str);
            bool target_hit = (total >= s_cfg.reserve_target);
            TickType_t fallback_ticks = pdMS_TO_TICKS((uint32_t)s_cfg.charge_fallback_s * 1000u);
            bool fallback_hit = (total > 0 && (xTaskGetTickCount() - charge_start) >= fallback_ticks);

            if (target_hit || fallback_hit) {
                ESP_LOGW(TAG, "=== RESERVOIR FULL (%d legacy + %d ext, rx_raw=%lu, rx_stored=%lu). ENTERING ACTIVE (%u/%u, %u slots) ===",
                         l_cnt, e_cnt, (unsigned long)rx_tot, (unsigned long)rx_str,
                         s_cfg.listen_pct, 100 - s_cfg.listen_pct, s_cfg.adv_slots);
                state = STATE_ACTIVE;
                configure_scan_for_state(state, true);
                last_status_log = xTaskGetTickCount();
#ifdef HAS_LED
                // Solid LED during active drain + refill
                gpio_set_level(USER_LED_PIN, USER_LED_ON);
#endif
                continue;
            }

#ifdef HAS_LED
            // Blink LED while charging reservoir (500ms on, 500ms off)
            gpio_set_level(USER_LED_PIN, USER_LED_ON);
            vTaskDelay(pdMS_TO_TICKS(500));
            if (enter_setup_requested) {
                continue;
            }
            gpio_set_level(USER_LED_PIN, USER_LED_OFF);
            vTaskDelay(pdMS_TO_TICKS(500));
#else
            vTaskDelay(pdMS_TO_TICKS(200));
#endif
        } else {
            // STATE_ACTIVE (user split) or STATE_DRAIN_ONLY (100% broadcast down to reserve_target)
            int l_cnt = 0;
            int e_cnt = 0;
            uint32_t rx_tot = 0;
            uint32_t rx_str = 0;
            int total = get_fleet_stats(&l_cnt, &e_cnt, &rx_tot, &rx_str);

            if (state == STATE_ACTIVE && total >= s_cfg.drain_limit) {
                ESP_LOGW(TAG, "=== RESERVOIR LIMIT REACHED (%d legacy + %d ext). DRAINING TO %u  ===",
                         l_cnt, e_cnt, s_cfg.reserve_target);
                state = STATE_DRAIN_ONLY;
                configure_scan_for_state(state, true);
                last_status_log = xTaskGetTickCount();
            } else if (state == STATE_DRAIN_ONLY && total > 0 && total <= s_cfg.reserve_target) {
                ESP_LOGW(TAG, "=== RESERVOIR DRAINED TO %d (%d legacy + %d ext). RESUMING ACTIVE (%u/%u) ===",
                         total, l_cnt, e_cnt, s_cfg.listen_pct, 100 - s_cfg.listen_pct);
                state = STATE_ACTIVE;
                configure_scan_for_state(state, true);
                last_status_log = xTaskGetTickCount();
            }

            ghost_item_t item;
            if (!pop_random_ghost(&item)) {
                stop_playback_adv();
#ifdef HAS_LED
                gpio_set_level(USER_LED_PIN, USER_LED_OFF);
#endif
                get_fleet_stats(NULL, NULL, &rx_tot, &rx_str);
                ESP_LOGW(TAG, "=== RESERVOIR EMPTY (rx_raw=%lu, rx_stored=%lu, tx_sent=%lu). FILLING RESERVOIR ===",
                         (unsigned long)rx_tot, (unsigned long)rx_str, (unsigned long)tx_ghosts_sent);
                state = STATE_CHARGING;
                configure_scan_for_state(state, true);
                charge_start = xTaskGetTickCount();
                vTaskDelay(pdMS_TO_TICKS(50));
                continue;
            }

            int rc = play_ghost(&item);
            if (rc != 0) {
                vTaskDelay(pdMS_TO_TICKS(50));
                continue;
            }
            tx_ghosts_sent++;

            TickType_t now = xTaskGetTickCount();
            if ((now - last_status_log) >= STATUS_LOG_TICKS) {
                get_fleet_stats(&l_cnt, &e_cnt, &rx_tot, &rx_str);
                ESP_LOGW(TAG, "[%s] pool=%d legacy + %d ext | rx_raw=%lu rx_stored=%lu tx_sent=%lu",
                         (state == STATE_DRAIN_ONLY) ? "DRAIN" : "ACTIVE",
                         l_cnt, e_cnt, (unsigned long)rx_tot, (unsigned long)rx_str, (unsigned long)tx_ghosts_sent);
                last_status_log = now;
            }

            int jitter_ms = (state == STATE_DRAIN_ONLY)
                                ? random_range_ms(s_cfg.drain_jitter_min, s_cfg.drain_jitter_max)
                                : random_range_ms(s_cfg.active_jitter_min, s_cfg.active_jitter_max);
            vTaskDelay(pdMS_TO_TICKS(jitter_ms));
        }
    }
}

/* ========================================================================== *
 * SETUP / OTA WEB SERVER (triggered by BOOT button)                          *
 * ========================================================================== */

static esp_err_t root_get_handler(httpd_req_t *req) {
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, WEB_CONFIG_HTML, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t favicon_get_handler(httpd_req_t *req) {
    httpd_resp_set_status(req, "204 No Content");
    return httpd_resp_send(req, NULL, 0);
}

static esp_err_t api_info_get_handler(httpd_req_t *req) {
    const esp_app_desc_t *desc = esp_app_get_description();
    const esp_partition_t *running = esp_ota_get_running_partition();
    char info[96];
    snprintf(info, sizeof(info), "%s (%s, %s)",
             desc->version, CONFIG_IDF_TARGET, running ? running->label : "app");
    httpd_resp_set_type(req, "text/plain");
    return httpd_resp_sendstr(req, info);
}

static esp_err_t api_config_get_handler(httpd_req_t *req) {
    char body[320];
    snprintf(body, sizeof(body),
             "max_cap=%d\n"
             "max_slots=%d\n"
             "listen_pct=%u\n"
             "adv_slots=%u\n"
             "act_min=%u\n"
             "act_max=%u\n"
             "drn_min=%u\n"
             "drn_max=%u\n"
             "reserve=%u\n"
             "drain_limit=%u\n"
             "fallback_s=%u\n",
             MAX_LEGACY_GHOSTS,
             EXT_ADV_SLOT_COUNT,
             s_cfg.listen_pct,
             s_cfg.adv_slots,
             s_cfg.active_jitter_min,
             s_cfg.active_jitter_max,
             s_cfg.drain_jitter_min,
             s_cfg.drain_jitter_max,
             s_cfg.reserve_target,
             s_cfg.drain_limit,
             s_cfg.charge_fallback_s);
    httpd_resp_set_type(req, "text/plain");
    return httpd_resp_sendstr(req, body);
}

static esp_err_t api_config_post_handler(httpd_req_t *req) {
    if (req->content_len <= 0 || req->content_len > 1024) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid payload size");
        return ESP_FAIL;
    }

    char *buf = malloc((size_t)req->content_len + 1);
    if (buf == NULL) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");
        return ESP_FAIL;
    }

    int received = 0;
    while (received < req->content_len) {
        int r = httpd_req_recv(req, buf + received, (size_t)(req->content_len - received));
        if (r <= 0) {
            if (r == HTTPD_SOCK_ERR_TIMEOUT) continue;
            free(buf);
            httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Receive failed");
            return ESP_FAIL;
        }
        received += r;
    }
    buf[received] = '\0';

    bp_config_t next = s_cfg;
    char *saveptr = NULL;
    for (char *line = strtok_r(buf, "\r\n", &saveptr); line != NULL; line = strtok_r(NULL, "\r\n", &saveptr)) {
        char *eq = strchr(line, '=');
        if (eq == NULL) continue;
        *eq = '\0';
        const char *k = line;
        int val = atoi(eq + 1);

        if (strcmp(k, "listen_pct") == 0) next.listen_pct = (uint16_t)val;
        else if (strcmp(k, "adv_slots") == 0) next.adv_slots = (uint16_t)val;
        else if (strcmp(k, "act_min") == 0) next.active_jitter_min = (uint16_t)val;
        else if (strcmp(k, "act_max") == 0) next.active_jitter_max = (uint16_t)val;
        else if (strcmp(k, "drn_min") == 0) next.drain_jitter_min = (uint16_t)val;
        else if (strcmp(k, "drn_max") == 0) next.drain_jitter_max = (uint16_t)val;
        else if (strcmp(k, "reserve") == 0) next.reserve_target = (uint16_t)val;
        else if (strcmp(k, "drain_limit") == 0) next.drain_limit = (uint16_t)val;
        else if (strcmp(k, "fallback_s") == 0) next.charge_fallback_s = (uint16_t)val;
    }
    free(buf);

    clamp_config(&next);
    esp_err_t err = save_config_to_nvs(&next);
    if (err != ESP_OK) {
        ESP_LOGE(SETUP_TAG, "NVS save failed (%s)", esp_err_to_name(err));
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Failed to save to NVS");
        return ESP_FAIL;
    }

    s_cfg = next;
    char msg[128];
    snprintf(msg, sizeof(msg), "Saved (%u/%u split, %u slots, reserve=%u, max=%u).",
             s_cfg.listen_pct, 100 - s_cfg.listen_pct, s_cfg.adv_slots,
             s_cfg.reserve_target, s_cfg.drain_limit);
    ESP_LOGI(SETUP_TAG, "%s", msg);
    httpd_resp_set_type(req, "text/plain");
    return httpd_resp_sendstr(req, msg);
}

static esp_err_t api_reset_post_handler(httpd_req_t *req) {
    bp_config_t def;
    set_default_config(&def);
    esp_err_t err = save_config_to_nvs(&def);
    if (err != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Failed to save defaults");
        return ESP_FAIL;
    }
    s_cfg = def;
    httpd_resp_set_type(req, "text/plain");
    return httpd_resp_sendstr(req, "Restored defaults (50/50 split, 4 slots).");
}

static esp_err_t api_exit_post_handler(httpd_req_t *req) {
    ESP_LOGI(SETUP_TAG, "Exit requested via web UI");
    httpd_resp_set_type(req, "text/plain");
    esp_err_t res = httpd_resp_sendstr(req, "Rebooting into BLE mode...");
    setup_exit_status = "EXITING";
    setup_exit_requested = true;
    return res;
}

static esp_err_t api_ota_post_handler(httpd_req_t *req) {
    const esp_partition_t *update_part = esp_ota_get_next_update_partition(NULL);
    if (update_part == NULL) {
        ESP_LOGE(SETUP_TAG, "OTA failed: no next OTA partition found");
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "No OTA partition available");
        return ESP_FAIL;
    }
    if (req->content_len <= 256 || (uint32_t)req->content_len > update_part->size) {
        ESP_LOGW(SETUP_TAG, "OTA rejected: size=%d max=%lu", req->content_len, (unsigned long)update_part->size);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid firmware image size");
        return ESP_FAIL;
    }

    char *buf = malloc(2048);
    if (buf == NULL) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");
        return ESP_FAIL;
    }

    esp_ota_handle_t ota_handle = 0;
    bool ota_started = false;
    int remaining = req->content_len;
    int received_total = 0;

    ota_in_progress = true;

    while (remaining > 0) {
        int to_read = remaining < 2048 ? remaining : 2048;
        int r = httpd_req_recv(req, buf, (size_t)to_read);
        if (r <= 0) {
            if (r == HTTPD_SOCK_ERR_TIMEOUT) continue;
            ESP_LOGE(SETUP_TAG, "OTA recv failed at %d/%d", received_total, req->content_len);
            if (ota_started) esp_ota_abort(ota_handle);
            ota_in_progress = false;
            free(buf);
            httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Receive failed");
            return ESP_FAIL;
        }

        if (!ota_started) {
            if ((uint8_t)buf[0] != ESP_IMAGE_HEADER_MAGIC) {
                ota_in_progress = false;
                free(buf);
                httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid firmware binary (bad magic)");
                return ESP_FAIL;
            }
            esp_err_t err = esp_ota_begin(update_part, OTA_WITH_SEQUENTIAL_WRITES, &ota_handle);
            if (err != ESP_OK) {
                ESP_LOGE(SETUP_TAG, "esp_ota_begin failed (%s)", esp_err_to_name(err));
                ota_in_progress = false;
                free(buf);
                httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Failed to start OTA");
                return ESP_FAIL;
            }
            ota_started = true;
            ESP_LOGI(SETUP_TAG, "OTA writing %d bytes to %s", req->content_len, update_part->label);
        }

        esp_err_t err = esp_ota_write(ota_handle, buf, (size_t)r);
        if (err != ESP_OK) {
            ESP_LOGE(SETUP_TAG, "esp_ota_write failed (%s)", esp_err_to_name(err));
            esp_ota_abort(ota_handle);
            ota_in_progress = false;
            free(buf);
            httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Flash write failed");
            return ESP_FAIL;
        }
        remaining -= r;
        received_total += r;
    }

    free(buf);

    esp_err_t err = esp_ota_end(ota_handle);
    if (err != ESP_OK) {
        ESP_LOGE(SETUP_TAG, "esp_ota_end failed (%s)", esp_err_to_name(err));
        ota_in_progress = false;
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Firmware validation failed");
        return ESP_FAIL;
    }

    err = esp_ota_set_boot_partition(update_part);
    if (err != ESP_OK) {
        ESP_LOGE(SETUP_TAG, "esp_ota_set_boot_partition failed (%s)", esp_err_to_name(err));
        ota_in_progress = false;
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Failed to switch boot partition");
        return ESP_FAIL;
    }

    ota_in_progress = false;
    char msg[80];
    snprintf(msg, sizeof(msg), "Firmware updated (%d bytes). Rebooting...", received_total);
    ESP_LOGI(SETUP_TAG, "OTA succeeded (%d bytes -> %s) - rebooting", received_total, update_part->label);
    httpd_resp_set_type(req, "text/plain");
    esp_err_t res = httpd_resp_sendstr(req, msg);
    setup_exit_status = "OTA UPDATED";
    setup_exit_requested = true;
    return res;
}

static void wifi_ap_event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data) {
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_AP_STACONNECTED) {
        wifi_sta_list_t sta_list;
        int count = 1;
        if (esp_wifi_ap_get_sta_list(&sta_list) == ESP_OK) {
            count = sta_list.num;
        }
        setup_client_connected = (count > 0);
        ESP_LOGI(SETUP_TAG, "Client connected (clients=%d) - timeout paused", count);
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_AP_STADISCONNECTED) {
        wifi_sta_list_t sta_list;
        int count = 0;
        if (esp_wifi_ap_get_sta_list(&sta_list) == ESP_OK) {
            count = sta_list.num;
        }
        setup_client_connected = (count > 0);
        if (count == 0) {
            ESP_LOGW(SETUP_TAG, "Client disconnected (clients=0) - starting %ds timeout", SETUP_DISCONNECT_TIMEOUT_MS / 1000);
        }
    }
}

static void start_setup_mode(void) {
    setup_client_connected = false;
    setup_exit_requested = false;
    ota_in_progress = false;
    setup_exit_status = "SAVED";

    enter_setup_requested = true;
    for (int i = 0; i < 40 && !sponge_paused; i++) {
        vTaskDelay(pdMS_TO_TICKS(25));
    }

    if (nimble_port_stop() == 0) {
        vTaskDelay(pdMS_TO_TICKS(20));
        nimble_port_deinit();
    }

    if (xSemaphoreTake(fleet_mutex, portMAX_DELAY) == pdTRUE) {
        free(legacy_fleet);
        legacy_fleet = NULL;
        legacy_count = 0;
        free(ext_fleet);
        ext_fleet = NULL;
        ext_count = 0;
        xSemaphoreGive(fleet_mutex);
    }

    ESP_ERROR_CHECK(esp_netif_init());
    esp_err_t ev_err = esp_event_loop_create_default();
    if (ev_err != ESP_OK && ev_err != ESP_ERR_INVALID_STATE) {
        ESP_ERROR_CHECK(ev_err);
    }
    if (s_ap_netif == NULL) {
        s_ap_netif = esp_netif_create_default_wifi_ap();
    }

    esp_log_level_set("wifi", ESP_LOG_WARN);
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_ap_event_handler, NULL, NULL));

    wifi_config_t ap_cfg = {
        .ap = {
            .ssid = SETUP_AP_SSID,
            .ssid_len = sizeof(SETUP_AP_SSID) - 1,
            .channel = 6,
            .password = SETUP_AP_PASS,
            .max_connection = 4,
            .authmode = WIFI_AUTH_WPA2_PSK,
        },
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap_cfg));
    ESP_ERROR_CHECK(esp_wifi_start());

    httpd_config_t httpd_cfg = HTTPD_DEFAULT_CONFIG();
    httpd_cfg.max_uri_handlers = 10;
    httpd_cfg.stack_size = 6144;
    httpd_cfg.recv_wait_timeout = 15;
    if (httpd_start(&s_httpd, &httpd_cfg) == ESP_OK) {
        static const httpd_uri_t uri_root     = { .uri = "/",            .method = HTTP_GET,  .handler = root_get_handler };
        static const httpd_uri_t uri_favicon  = { .uri = "/favicon.ico", .method = HTTP_GET,  .handler = favicon_get_handler };
        static const httpd_uri_t uri_info     = { .uri = "/api/info",    .method = HTTP_GET,  .handler = api_info_get_handler };
        static const httpd_uri_t uri_cfg_get  = { .uri = "/api/config",  .method = HTTP_GET,  .handler = api_config_get_handler };
        static const httpd_uri_t uri_cfg_post = { .uri = "/api/config",  .method = HTTP_POST, .handler = api_config_post_handler };
        static const httpd_uri_t uri_reset    = { .uri = "/api/reset",   .method = HTTP_POST, .handler = api_reset_post_handler };
        static const httpd_uri_t uri_exit     = { .uri = "/api/exit",    .method = HTTP_POST, .handler = api_exit_post_handler };
        static const httpd_uri_t uri_ota      = { .uri = "/api/ota",     .method = HTTP_POST, .handler = api_ota_post_handler };

        httpd_register_uri_handler(s_httpd, &uri_root);
        httpd_register_uri_handler(s_httpd, &uri_favicon);
        httpd_register_uri_handler(s_httpd, &uri_info);
        httpd_register_uri_handler(s_httpd, &uri_cfg_get);
        httpd_register_uri_handler(s_httpd, &uri_cfg_post);
        httpd_register_uri_handler(s_httpd, &uri_reset);
        httpd_register_uri_handler(s_httpd, &uri_exit);
        httpd_register_uri_handler(s_httpd, &uri_ota);
    }

    ESP_LOGW(SETUP_TAG, "=== SETUP / OTA MODE ===");
    ESP_LOGW(SETUP_TAG, "Wi-Fi SSID: %s | Password: %s", SETUP_AP_SSID, SETUP_AP_PASS);
    ESP_LOGW(SETUP_TAG, "Web URL:    http://192.168.4.1/");
}

static void exit_setup_and_restart(const char *status_line) {
    ESP_LOGW(SETUP_TAG, "Leaving setup mode (%s) - restarting into BLE mode", status_line);
    vTaskDelay(pdMS_TO_TICKS(250));
    if (s_httpd != NULL) {
        httpd_stop(s_httpd);
        s_httpd = NULL;
    }
    esp_wifi_stop();
    esp_restart();
}

static bool poll_boot_button_pressed(void) {
    if (gpio_get_level(BOOT_BTN_PIN) == 0) {
        vTaskDelay(pdMS_TO_TICKS(50));
        if (gpio_get_level(BOOT_BTN_PIN) == 0) {
            while (gpio_get_level(BOOT_BTN_PIN) == 0) {
                vTaskDelay(pdMS_TO_TICKS(25));
            }
            return true;
        }
    }
    return false;
}

static void button_setup_task(void *pvParameters) {
    gpio_config_t btn_cfg = {
        .pin_bit_mask = (1ULL << BOOT_BTN_PIN),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&btn_cfg);

    while (gpio_get_level(BOOT_BTN_PIN) == 0) {
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    while (1) {
        if (poll_boot_button_pressed()) {
            ESP_LOGW(SETUP_TAG, "BOOT button (GPIO%d) pressed - entering setup/OTA mode", BOOT_BTN_PIN);
            start_setup_mode();

            TickType_t start_tick = xTaskGetTickCount();
#ifdef HAS_LED
            TickType_t next_blink_tick = start_tick;
            TickType_t led_off_tick = start_tick;
            bool led_is_on = false;
#endif
            bool was_connected = false;
            bool ever_connected = false;

            while (1) {
                TickType_t now = xTaskGetTickCount();
#ifdef HAS_LED
                if ((int32_t)(now - next_blink_tick) >= 0) {
                    gpio_set_level(USER_LED_PIN, USER_LED_ON);
                    led_off_tick = now + pdMS_TO_TICKS(50);
                    next_blink_tick = now + pdMS_TO_TICKS(300);
                    led_is_on = true;
                } else if (led_is_on && (int32_t)(now - led_off_tick) >= 0) {
                    gpio_set_level(USER_LED_PIN, USER_LED_OFF);
                    led_is_on = false;
                }
#endif
                if (setup_exit_requested) {
                    exit_setup_and_restart(setup_exit_status);
                }
                if (!ota_in_progress && poll_boot_button_pressed()) {
                    exit_setup_and_restart("EXITING");
                }
                bool connected = setup_client_connected || ota_in_progress;
                if (!connected) {
                    if (was_connected) {
                        was_connected = false;
                        start_tick = now;
                    }
                    uint32_t timeout_ms = ever_connected ? SETUP_DISCONNECT_TIMEOUT_MS : SETUP_TIMEOUT_MS;
                    uint32_t elapsed_ms = (uint32_t)((now - start_tick) * portTICK_PERIOD_MS);
                    if (elapsed_ms >= timeout_ms) {
                        ESP_LOGW(SETUP_TAG, "Setup timed out after %lus with no client", (unsigned long)(timeout_ms / 1000));
                        exit_setup_and_restart("TIMEOUT");
                    }
                } else if (!was_connected) {
                    was_connected = true;
                    ever_connected = true;
                }
                vTaskDelay(pdMS_TO_TICKS(25));
            }
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

void ble_on_sync(void) {
    if (sponge_task_handle == NULL) {
        xTaskCreate(rolling_sponge_task, "rolling_sponge", 6144, NULL, 5, &sponge_task_handle);
    }
}

void ble_host_task(void *param) {
    nimble_port_run();
    nimble_port_freertos_deinit();
}

static void generate_random_unicast_mac(uint8_t *out_mac, const uint8_t *avoid_mac) {
    do {
        esp_fill_random(out_mac, 6);
        out_mac[0] = (out_mac[0] & 0xFE) | 0x02; // Unicast, locally administered
    } while (avoid_mac != NULL && memcmp(out_mac, avoid_mac, 6) == 0);
}

void app_main(void) {
    esp_ota_mark_app_valid_cancel_rollback();

#ifdef HAS_LED
    // Initialize User LED
    gpio_reset_pin(USER_LED_PIN);
    gpio_set_direction(USER_LED_PIN, GPIO_MODE_OUTPUT);
    gpio_set_level(USER_LED_PIN, USER_LED_OFF); // Start with LED off
#endif

#ifdef CONFIG_IDF_TARGET_ESP32C6
    // Seeed XIAO ESP32-C6: Route RF to the external U.FL connector
    gpio_reset_pin(RF_SW_PWR_PIN);
    gpio_set_direction(RF_SW_PWR_PIN, GPIO_MODE_OUTPUT);
    gpio_set_level(RF_SW_PWR_PIN, 0); // LOW = Power ON the RF switch

    // Allow RF switch voltage to stabilize
    vTaskDelay(pdMS_TO_TICKS(100));

    gpio_reset_pin(RF_ANT_SEL_PIN);
    gpio_set_direction(RF_ANT_SEL_PIN, GPIO_MODE_OUTPUT);
    gpio_set_level(RF_ANT_SEL_PIN, 1); // HIGH = Select External Antenna
#endif

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    load_config_from_nvs();

    fleet_mutex = xSemaphoreCreateMutex();
    configASSERT(fleet_mutex != NULL);

    legacy_fleet = calloc(MAX_LEGACY_GHOSTS, sizeof(legacy_ghost_t));
    ext_fleet = calloc(MAX_EXT_GHOSTS, sizeof(ext_ghost_t));
    configASSERT(legacy_fleet != NULL && ext_fleet != NULL);

    // Record the hardware BT MAC (to block replaying it) and randomize both BT and SoftAP MACs.
    uint8_t factory_bt_mac[6];
    if (esp_read_mac(factory_bt_mac, ESP_MAC_BT) == ESP_OK) {
        for (int i = 0; i < 6; i++) {
            factory_bt_mac_le[i] = factory_bt_mac[5 - i];
        }
        factory_bt_mac_known = true;
    }

    uint8_t rand_bt_mac[6];
    uint8_t rand_ap_mac[6];
    bootloader_random_enable();
    generate_random_unicast_mac(rand_bt_mac, factory_bt_mac_known ? factory_bt_mac : NULL);
    generate_random_unicast_mac(rand_ap_mac, NULL);
    bootloader_random_disable();
    ESP_ERROR_CHECK(esp_iface_mac_addr_set(rand_bt_mac, ESP_MAC_BT));
    ESP_ERROR_CHECK(esp_iface_mac_addr_set(rand_ap_mac, ESP_MAC_WIFI_SOFTAP));

    nimble_port_init();
    ble_hs_cfg.sync_cb = ble_on_sync;
    nimble_port_freertos_init(ble_host_task);

    xTaskCreate(button_setup_task, "setup_btn", 4096, NULL, 6, NULL);
}
