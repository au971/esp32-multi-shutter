// Multi-phone camera shutter firmware.
// Boards: ESP32-S3 (M5StickS3) and ESP32-C6.
// BLE HID consumer control: Volume Up triggers the stock camera app on
// iOS/iPadOS/Android; up to 8 phones per board.
// Buttons: A = photo, B = video (press and hold, release to stop).
// Boards sync triggers and state over ESP-NOW broadcast (no pairing).

#include <M5Unified.h>
#include <NimBLEDevice.h>
#include <NimBLEHIDDevice.h>
#include <esp_mac.h>
#include <Preferences.h>

#define ENABLE_ESPNOW 1

#include <esp_system.h>

#if ENABLE_ESPNOW
#include <WiFi.h>
#include <esp_now.h>
#endif

// ---- constants ----
#ifndef BOARD_ROLE
#define BOARD_ROLE "S3"
#endif
static char g_dev_name[16];
static const uint8_t KEY_VOL_UP = 0x00E9;   // Volume Increment; the stock camera maps it to shutter

// ---- serial log guard ----
// A full HWCDC TX ring with no host reading can storm interrupts and reset
// the chip via the watchdog; log only while a host listens.
static inline bool ser_ok() {
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
    return (bool)Serial;
#else
    return true;
#endif
}
#define LOGF(...) do { if (ser_ok()) Serial.printf(__VA_ARGS__); } while (0)
#define LOGLN(x)  do { if (ser_ok()) Serial.println(x); } while (0)
#define LOGS(x)   do { if (ser_ok()) Serial.print(x); } while (0)

static const uint8_t REPORT_MAP[] = {
    0x05, 0x0C,
    0x09, 0x01,
    0xA1, 0x01,
    0x85, 0x01,
    0x15, 0x00,
    0x26, 0xFF, 0x03,
    0x19, 0x00,
    0x2A, 0xFF, 0x03,
    0x75, 0x10,
    0x95, 0x01,
    0x81, 0x00,
    0xC0,
};

// ---- device slots ----
#define MAX_SLOTS 10
#define NUM_MAX 21
struct DevSlot {
    bool used;
    uint8_t addr[6];
    uint8_t type;
    uint8_t num;
    bool conn;
    bool sub;
    uint32_t offline_since;
};
static DevSlot g_slots[MAX_SLOTS];
static int g_slot_count = 0;
static uint16_t g_pending_sub_handle = 0xFFFF;   // subscribe arrived before the connection was registered
static bool g_pending_sub_value = false;

// ---- number table (NVS) ----
struct SlotEntry {
    uint8_t addr[6];
    uint8_t type;
    uint8_t num;
    uint8_t miss;
};
static Preferences g_prefs;
static SlotEntry g_nvs_table[MAX_SLOTS];
static int g_nvs_count = 0;

static void nums_save() {
    uint8_t buf[1 + MAX_SLOTS * 8];
    buf[0] = (uint8_t)g_nvs_count;
    for (int i = 0; i < g_nvs_count; i++) {
        memcpy(buf + 1 + i * 8, g_nvs_table[i].addr, 6);
        buf[1 + i * 8 + 6] = g_nvs_table[i].type;
        buf[1 + i * 8 + 7] = g_nvs_table[i].num;
    }
    g_prefs.putBytes("nums", buf, 1 + g_nvs_count * 8);
}

static void nums_load() {
    g_prefs.begin("capture", false);
    g_nvs_count = 0;
    size_t len = g_prefs.getBytesLength("nums");
    if (len >= 1 && len <= (size_t)(1 + MAX_SLOTS * 8)) {
        uint8_t buf[1 + MAX_SLOTS * 8];
        g_prefs.getBytes("nums", buf, len);
        int n = buf[0];
        if (n > MAX_SLOTS) n = MAX_SLOTS;
        for (int i = 0; i < n; i++) {
            memcpy(g_nvs_table[i].addr, buf + 1 + i * 8, 6);
            g_nvs_table[i].type = buf[1 + i * 8 + 6];
            g_nvs_table[i].num = buf[1 + i * 8 + 7];
            g_nvs_table[i].miss = 0;
        }
        g_nvs_count = n;
    }
    LOGF("[num] loaded %d entries\n", g_nvs_count);
}

static int nums_find_addr(const uint8_t *a) {
    for (int i = 0; i < g_nvs_count; i++) {
        if (memcmp(g_nvs_table[i].addr, a, 6) == 0) return i;
    }
    return -1;
}

static void nums_add(const uint8_t *a, uint8_t type) {
    if (g_nvs_count >= MAX_SLOTS) return;
    bool used[NUM_MAX + 1] = {false};
    for (int i = 0; i < g_nvs_count; i++) {
        if (g_nvs_table[i].num <= NUM_MAX) used[g_nvs_table[i].num] = true;
    }
    int num = 0;
    for (int k = 1; k <= NUM_MAX; k++) {
        if (!used[k]) { num = k; break; }
    }
    if (!num) num = NUM_MAX;
    memcpy(g_nvs_table[g_nvs_count].addr, a, 6);
    g_nvs_table[g_nvs_count].type = type;
    g_nvs_table[g_nvs_count].num = (uint8_t)num;
    g_nvs_table[g_nvs_count].miss = 0;
    g_nvs_count++;
    nums_save();
    LOGF("[num] assigned %d\n", num);
}

static void nums_remove_index(int i) {
    if (i < 0 || i >= g_nvs_count) return;
    g_nvs_table[i] = g_nvs_table[g_nvs_count - 1];
    g_nvs_count--;
    nums_save();
}

static void nums_clear() {
    g_nvs_count = 0;
    nums_save();
}

// Do not use NimBLEServer::getPeerInfo(index): its index bug returns a wrong
// handle after a disconnect leaves a hole; use getPeerInfoByHandle(handle).
#define MAX_ACTIVE 12
static uint16_t g_active_handles[MAX_ACTIVE];

static void active_add(uint16_t h) {
    for (int i = 0; i < MAX_ACTIVE; i++) {
        if (g_active_handles[i] == h) return;
        if (g_active_handles[i] == 0xFFFF) {
            g_active_handles[i] = h;
            return;
        }
    }
}

static void active_remove(uint16_t h) {
    for (int i = 0; i < MAX_ACTIVE; i++) {
        if (g_active_handles[i] == h) g_active_handles[i] = 0xFFFF;
    }
}

// ---- remote boards ----
#if ENABLE_ESPNOW
#define MAX_REMOTE 4
struct __attribute__((packed)) BoardMsg {
    uint16_t magic;
    uint8_t  board;
    uint8_t  role;
    uint8_t  ready;
    uint8_t  total;
    uint16_t shots;
};
struct __attribute__((packed)) FireMsg {
    uint16_t magic;
    uint8_t  board;
    uint8_t  seq;
    uint8_t  kind;
    uint16_t t_ms;
};
struct RemoteBoard {
    bool used;
    uint8_t id;
    uint8_t role;
    uint8_t ready;
    uint8_t total;
    uint16_t shots;
    uint32_t last_ms;
};
static RemoteBoard g_remote[MAX_REMOTE];
static uint8_t g_board_id = 0;
static uint8_t g_role_num =
    (BOARD_ROLE[0] == 'N' && BOARD_ROLE[1] >= '1' && BOARD_ROLE[1] <= '9')
        ? (uint8_t)(BOARD_ROLE[1] - '0')
        : 0;
static uint32_t g_last_bcast = 0;
static bool g_espnow_ok = false;
static volatile uint8_t g_rx_fire = 0;
static uint8_t g_fire_seq = 0;
static uint8_t g_fire_last_seq[256];
static uint32_t g_fire_last_ms[256];
#endif

// ---- BLE state ----
static NimBLEHIDDevice *g_hid = nullptr;
static NimBLECharacteristic *g_input = nullptr;
static uint32_t g_fires = 0;
static bool g_vol_held = false;
static uint32_t g_last_a = 0, g_last_b = 0;
static bool g_a_long_done = false;
static uint32_t g_last_adv_try = 0;
static uint32_t g_adv_fail = 0;
static uint32_t g_adv_quiet_until = 0;
static char g_addr_str[20] = "??:??:??:??:??:??";
static char g_addr_nc[14] = "????????????";

// ---- UI layout ----
static const int PILL_W = 42, PILL_H = 18, PILL_R = 5;
static const int PILL_X = 3, PILL_GAP_X = 2;
static const int PILL_Y = 38, PILL_PITCH_Y = 19;
static const int GRID_COLS = 3;
static const int SHOTS_Y = 178;
static const int BATT_ZONE_X = 92;
static const int REMOTE_Y = 196;
static const int FOOTER_Y = 214;

// Battery: median of 5 samples, 4% hysteresis; plugged state comes from VBUS.
static int g_batt = -1;
static bool g_plugged = false;
static int g_vbus_last = -1;
static int g_chg_votes_last = 0;
static int g_batt_key = -2;
static uint32_t g_batt_at = 0;

static void read_battery() {
    int s[5];
    int chg_votes = 0;
    for (int i = 0; i < 5; i++) {
        s[i] = M5.Power.getBatteryLevel();
        if (M5.Power.isCharging()) chg_votes++;
        delay(40);
    }
    for (int i = 1; i < 5; i++) {
        int v = s[i], j = i - 1;
        while (j >= 0 && s[j] > v) { s[j + 1] = s[j]; j--; }
        s[j + 1] = v;
    }
    int med = s[2];

    // VBUS > 4300 mV means plugged, < 4000 mV unplugged; between keeps state.
    int vbus = M5.Power.getVBUSVoltage();
    g_vbus_last = vbus;
    g_chg_votes_last = chg_votes;
    if (vbus > 4300) {
        g_plugged = true;
    } else if (vbus >= 0 && vbus < 4000) {
        g_plugged = false;
    }

    if (g_batt < 0 || abs(med - g_batt) >= 4) {
        g_batt = med;
    }
}

// ---- slot maintenance ----
static int slot_find_addr(const uint8_t *addr) {
    for (int i = 0; i < g_slot_count; i++) {
        if (g_slots[i].used && memcmp(g_slots[i].addr, addr, 6) == 0) return i;
    }
    return -1;
}

// Numbers live in NVS; rebuild RAM slots by number and keep conn state by address.
static void slots_sync() {
    int n = NimBLEDevice::getNumBonds();
    if (n > MAX_SLOTS) n = MAX_SLOTS;
    for (int i = 0; i < n; i++) {
        NimBLEAddress a = NimBLEDevice::getBondedAddress(i);
        const uint8_t *p = a.getVal();
        bool zero = true;
        for (int k = 0; k < 6; k++) {
            if (p[k]) { zero = false; break; }
        }
        if (zero) continue;
        if (nums_find_addr(p) < 0) nums_add(p, a.getType());
    }
    // No auto-pruning: getBondedAddress can return an incomplete list mid-write.
    for (int i = 1; i < g_nvs_count; i++) {
        SlotEntry t = g_nvs_table[i];
        int j = i - 1;
        while (j >= 0 && g_nvs_table[j].num > t.num) {
            g_nvs_table[j + 1] = g_nvs_table[j];
            j--;
        }
        g_nvs_table[j + 1] = t;
    }

    DevSlot old[MAX_SLOTS];
    memcpy(old, g_slots, sizeof(old));
    int old_count = g_slot_count;
    g_slot_count = g_nvs_count;
    for (int i = 0; i < g_slot_count; i++) {
        memset(&g_slots[i], 0, sizeof(DevSlot));
        memcpy(g_slots[i].addr, g_nvs_table[i].addr, 6);
        g_slots[i].type = g_nvs_table[i].type;
        g_slots[i].num = g_nvs_table[i].num;
        g_slots[i].used = true;
        for (int j = 0; j < old_count; j++) {
            if (old[j].used && memcmp(old[j].addr, g_slots[i].addr, 6) == 0) {
                g_slots[i].conn = old[j].conn;
                g_slots[i].sub = old[j].sub;
                g_slots[i].offline_since = old[j].offline_since;
                break;
            }
        }
    }
}

static int ready_count() {
    int c = 0;
    for (int i = 0; i < g_slot_count; i++) {
        if (g_slots[i].conn && g_slots[i].sub) c++;
    }
    return c;
}

// conn is polled by identity address; iOS private addresses resolve late.
static void slots_rematch() {
    NimBLEServer *srv = NimBLEDevice::getServer();
    if (!srv) return;
    for (int i = 0; i < g_slot_count; i++) {
        g_slots[i].conn = false;
    }

    for (int i = 0; i < MAX_ACTIVE; i++) {
        uint16_t h = g_active_handles[i];
        if (h == 0xFFFF) continue;
        NimBLEConnInfo ci = srv->getPeerInfoByHandle(h);
        int idx = slot_find_addr(ci.getIdAddress().getVal());
        if (idx < 0) continue;
        g_slots[idx].conn = true;
        g_slots[idx].offline_since = 0;

        if (g_pending_sub_handle == h) {
            g_slots[idx].sub = g_pending_sub_value;
            g_pending_sub_handle = 0xFFFF;
            LOGF("[slot] pending-sub resolved slot=%d\n", idx);
        }
    }
    // 8 s grace: brief drops and address-resolution delays must not clear sub.
    uint32_t now = millis();
    for (int i = 0; i < g_slot_count; i++) {
        if (g_slots[i].conn) continue;
        if (g_slots[i].offline_since == 0) {
            g_slots[i].offline_since = now;
        } else if (now - g_slots[i].offline_since > 8000) {
            g_slots[i].sub = false;
        }
    }
}

// ---- UI drawing ----
static uint32_t g_grid_key = 0xFFFFFFFF;
static int g_ready_key = -1;
static uint32_t g_shots_key = 0xFFFFFFFF;
static char g_remote_key[40] = "";

static void paint_battery() {
    int k = g_batt * 2 + (g_plugged ? 1 : 0);
    if (k == g_batt_key) return;
    g_batt_key = k;

    char buf[8];
    int lvl = g_batt < 0 ? 0 : (g_batt > 100 ? 100 : g_batt);
    snprintf(buf, sizeof(buf), "%d%%%s", lvl, g_plugged ? "+" : "");

    M5.Lcd.fillRect(BATT_ZONE_X, SHOTS_Y, 135 - BATT_ZONE_X, 20, TFT_BLACK);
    M5.Lcd.setFont(&fonts::DejaVu12);
    int tw = M5.Lcd.textWidth(buf);
    M5.Lcd.setTextColor(g_plugged ? TFT_GREEN : TFT_WHITE);
    M5.Lcd.setCursor(135 - 2 - tw, SHOTS_Y + 2);
    M5.Lcd.print(buf);
}

static void paint_ready() {
    int r = ready_count(), t = g_slot_count;
    int key = r * 100 + t;
    if (key == g_ready_key) return;
    g_ready_key = key;
    M5.Lcd.fillRect(0, 4, 135, 26, TFT_BLACK);
    M5.Lcd.setFont(&fonts::DejaVu18);
    M5.Lcd.setCursor(2, 8);
    M5.Lcd.setTextColor((t > 0 && r == t) ? TFT_GREEN : TFT_ORANGE);
    M5.Lcd.printf("READY %d/%d", r, t);
}

static void paint_grid() {
    uint32_t key = (uint32_t)g_slot_count;
    for (int i = 0; i < g_slot_count; i++) {
        uint8_t s = g_slots[i].conn ? (g_slots[i].sub ? 2 : 1) : 0;
        key = key * 97 + g_slots[i].num * 3 + s;
    }
    if (key == g_grid_key) return;
    g_grid_key = key;

    M5.Lcd.fillRect(0, PILL_Y - 2, 135, 7 * PILL_PITCH_Y + 4, TFT_BLACK);
    for (int i = 0; i < g_slot_count; i++) {
        int cell = g_slots[i].num - 1;
        if (cell < 0 || cell >= 21) continue;
        int col = cell % GRID_COLS, row = cell / GRID_COLS;
        int x = PILL_X + col * (PILL_W + PILL_GAP_X);
        int y = PILL_Y + row * PILL_PITCH_Y;

        char buf[4];
        snprintf(buf, sizeof(buf), "%02d", g_slots[i].num);
        M5.Lcd.setFont(&fonts::DejaVu12);
        int tw = M5.Lcd.textWidth(buf);
        if (g_slots[i].conn && g_slots[i].sub) {
            M5.Lcd.fillRoundRect(x, y, PILL_W, PILL_H, PILL_R, TFT_GREEN);
            M5.Lcd.setTextColor(TFT_BLACK);
        } else if (g_slots[i].conn) {
            M5.Lcd.fillRoundRect(x, y, PILL_W, PILL_H, PILL_R, TFT_YELLOW);
            M5.Lcd.setTextColor(TFT_BLACK);
        } else {
            M5.Lcd.drawRoundRect(x, y, PILL_W, PILL_H, PILL_R, TFT_DARKGREY);
            M5.Lcd.setTextColor(TFT_DARKGREY);
        }
        M5.Lcd.setCursor(x + (PILL_W - tw) / 2, y + 3);
        M5.Lcd.print(buf);
    }
}

static void paint_shots() {
    if (g_fires == g_shots_key) return;
    g_shots_key = g_fires;
    char buf[16];
    snprintf(buf, sizeof(buf), "shots %u", g_fires);
    M5.Lcd.fillRect(0, SHOTS_Y, BATT_ZONE_X, 20, TFT_BLACK);
    M5.Lcd.setFont(&fonts::DejaVu12);
    M5.Lcd.setCursor(2, SHOTS_Y + 2);
    M5.Lcd.setTextColor(TFT_WHITE);
    M5.Lcd.print(buf);
}

static void paint_remote() {
#if ENABLE_ESPNOW
    char buf[40] = "";
    uint32_t now = millis();
    for (int i = 0; i < MAX_REMOTE; i++) {
        if (!g_remote[i].used) continue;
        if (now - g_remote[i].last_ms > 10000) continue;
        char one[14];
        if (g_remote[i].role >= 1 && g_remote[i].role <= 9) {
            snprintf(one, sizeof(one), "N%u %d/%d %u", (unsigned)g_remote[i].role,
                     g_remote[i].ready, g_remote[i].total, (unsigned)g_remote[i].shots);
        } else {
            snprintf(one, sizeof(one), "%02X %d/%d %u", g_remote[i].id,
                     g_remote[i].ready, g_remote[i].total, (unsigned)g_remote[i].shots);
        }
        if (buf[0]) strncat(buf, " ", sizeof(buf) - strlen(buf) - 1);
        strncat(buf, one, sizeof(buf) - strlen(buf) - 1);
    }
    if (strcmp(buf, g_remote_key) == 0) return;
    strncpy(g_remote_key, buf, sizeof(g_remote_key) - 1);
    g_remote_key[sizeof(g_remote_key) - 1] = '\0';
    M5.Lcd.fillRect(0, REMOTE_Y, 135, 14, TFT_BLACK);
    M5.Lcd.setFont(&fonts::DejaVu9);
    M5.Lcd.setCursor(2, REMOTE_Y);
    M5.Lcd.setTextColor(TFT_CYAN);
    M5.Lcd.print(buf);
#endif
}

static void draw_main_ui() {
    M5.Lcd.fillScreen(TFT_BLACK);
    M5.Lcd.drawFastHLine(0, 34, 135, TFT_DARKGREY);
    M5.Lcd.drawFastHLine(0, 174, 135, TFT_DARKGREY);
    M5.Lcd.setFont(&fonts::DejaVu12);
    M5.Lcd.setCursor(2, FOOTER_Y);
    M5.Lcd.setTextColor(TFT_DARKGREY);
    M5.Lcd.print("A=photo  B=video");
    g_grid_key = 0xFFFFFFFF;
    g_ready_key = -1;
    g_shots_key = 0xFFFFFFFF;
    g_remote_key[0] = '\0';
    g_batt_key = -2;
    paint_battery();
    paint_ready();
    paint_grid();
    paint_shots();
    paint_remote();
}

// ---- diagnostics pages ----
static bool g_diag = false;
static int g_diag_page = 1;
static bool g_mgmt_edit = false;
static int g_mgmt_cursor = 0;
#define MGMT_VIS 9
static int g_mgmt_scroll = 0;
static int g_mgmt_confirm = 0;
static uint32_t g_confirm_deadline = 0;
static uint32_t g_confirm_shown = 0;
static uint32_t g_click_block_until = 0;
static uint32_t g_pa = 0, g_pb = 0;
static uint32_t g_clr_count = 0;
static uint32_t g_del_count = 0;
static bool g_b_long_done = false;

static void draw_diag() {
    M5.Lcd.fillScreen(TFT_BLACK);
    M5.Lcd.setFont(&fonts::DejaVu18);
    M5.Lcd.setCursor(2, 0);
    M5.Lcd.setTextColor(TFT_CYAN);
    M5.Lcd.printf("DIAG %d/3", g_diag_page);

    if (g_diag_page == 1) {
        M5.Lcd.setFont(&fonts::DejaVu12);
        M5.Lcd.setTextColor(TFT_WHITE);
        M5.Lcd.setCursor(2, 34);
        M5.Lcd.printf("%s", g_addr_str);
        M5.Lcd.setCursor(2, 56);
        M5.Lcd.printf("bonds %d  adv %s", g_slot_count,
                      NimBLEDevice::getAdvertising()->isAdvertising() ? "Y" : "N");
        M5.Lcd.setCursor(2, 78);
        int conns = NimBLEDevice::getServer()
                        ? NimBLEDevice::getServer()->getConnectedCount() : 0;
        M5.Lcd.printf("conns %d  fail %u", conns, (unsigned)g_adv_fail);
#if ENABLE_ESPNOW
        M5.Lcd.setCursor(2, 100);
        M5.Lcd.printf("espnow %s id %02X", g_espnow_ok ? "ok" : "--", g_board_id);
#endif
        M5.Lcd.setFont(&fonts::DejaVu9);
        M5.Lcd.setTextColor(TFT_DARKGREY);
        M5.Lcd.setCursor(2, 116);
        M5.Lcd.printf("heap %dK  psram %dK", (int)(ESP.getFreeHeap() / 1024),
                      (int)(ESP.getFreePsram() / 1024));
        M5.Lcd.setCursor(2, 130);
        M5.Lcd.printf("cfg mc%d mb%d", CONFIG_BT_NIMBLE_MAX_CONNECTIONS,
                      CONFIG_BT_NIMBLE_MAX_BONDS);
    } else if (g_diag_page == 2) {
        M5.Lcd.setFont(&fonts::DejaVu9);
        if (g_mgmt_cursor < g_mgmt_scroll) g_mgmt_scroll = g_mgmt_cursor;
        if (g_mgmt_cursor >= g_mgmt_scroll + MGMT_VIS) {
            g_mgmt_scroll = g_mgmt_cursor - MGMT_VIS + 1;
        }
        int maxscroll = g_slot_count - MGMT_VIS;
        if (maxscroll < 0) maxscroll = 0;
        if (g_mgmt_scroll > maxscroll) g_mgmt_scroll = maxscroll;
        if (g_mgmt_scroll < 0) g_mgmt_scroll = 0;

        for (int r = 0; r < MGMT_VIS; r++) {
            int i = g_mgmt_scroll + r;
            int y = 28 + r * 13;
            M5.Lcd.fillRect(0, y - 1, 135, 12, TFT_BLACK);
            if (i >= g_slot_count) continue;
            bool sel = (g_mgmt_edit && i == g_mgmt_cursor);
            if (sel) M5.Lcd.fillRect(0, y - 1, 135, 12, TFT_NAVY);
            M5.Lcd.setTextColor(g_slots[i].conn ? TFT_GREEN : TFT_DARKGREY);
            M5.Lcd.setCursor(2, y);
            M5.Lcd.printf("%s%02d %02X%02X c%d s%d", sel ? ">" : " ",
                          g_slots[i].num, g_slots[i].addr[1], g_slots[i].addr[0],
                          g_slots[i].conn, g_slots[i].sub);
        }
        {
            M5.Lcd.setFont(&fonts::DejaVu9);
            M5.Lcd.setTextColor(TFT_NAVY);
            M5.Lcd.fillRect(0, 146, 135, 12, TFT_BLACK);
            M5.Lcd.setCursor(2, 146);
            M5.Lcd.printf("e%dc%dL%d%dx%uy%upA%upB%u", g_mgmt_edit,
                          g_mgmt_confirm, g_a_long_done, g_b_long_done,
                          (unsigned)g_clr_count, (unsigned)g_del_count,
                          (unsigned)g_pa, (unsigned)g_pb);
        }
        if (g_slot_count > MGMT_VIS) {
            int last = g_mgmt_scroll + MGMT_VIS;
            if (last > g_slot_count) last = g_slot_count;
            M5.Lcd.setTextColor(TFT_DARKGREY);
            M5.Lcd.setCursor(90, 8);
            M5.Lcd.printf("%d-%d/%d", g_mgmt_scroll + 1, last, g_slot_count);
        }
    } else {
        int s[5];
        int cv = 0;
        for (int i = 0; i < 5; i++) {
            s[i] = M5.Power.getBatteryLevel();
            if (M5.Power.isCharging()) cv++;
            delay(30);
        }
        int vbus = M5.Power.getVBUSVoltage();
        M5.Lcd.setFont(&fonts::DejaVu12);
        M5.Lcd.setTextColor(TFT_WHITE);
        M5.Lcd.setCursor(2, 34);
        M5.Lcd.printf("batt %d%%", s[4]);
        M5.Lcd.setCursor(2, 56);
        M5.Lcd.printf("vbus %d mV", vbus);
        M5.Lcd.setCursor(2, 78);
        M5.Lcd.printf("plug %s  chg %d/5", g_plugged ? "YES" : "no", cv);
        M5.Lcd.setFont(&fonts::DejaVu9);
        M5.Lcd.setCursor(2, 104);
        M5.Lcd.setTextColor(TFT_DARKGREY);
        M5.Lcd.printf("raw %d %d %d %d %d", s[0], s[1], s[2], s[3], s[4]);
    }

    M5.Lcd.fillRect(0, 158, 135, 82, TFT_BLACK);
    M5.Lcd.drawFastHLine(0, 158, 135, TFT_DARKGREY);
    M5.Lcd.setFont(&fonts::DejaVu12);
    const char *hint[4];
    int hn = 0;
    uint16_t hcol = TFT_DARKGREY;
    char delbuf[16];
    if (g_mgmt_confirm == 1) {
        snprintf(delbuf, sizeof(delbuf), "DEL %02d?",
                 (g_mgmt_cursor < g_slot_count) ? g_slots[g_mgmt_cursor].num : 0);
        hint[hn++] = delbuf;
        hint[hn++] = "A = yes";
        hint[hn++] = "B = no";
        hcol = TFT_RED;
    } else if (g_mgmt_confirm == 2) {
        hint[hn++] = "CLEAR ALL?";
        hint[hn++] = "A = yes";
        hint[hn++] = "B = no";
        hcol = TFT_RED;
    } else if (g_diag_page == 2 && g_mgmt_edit) {
        hint[hn++] = "A = cursor";
        hint[hn++] = "B = delete";
        hint[hn++] = "hold B = clear";
        hint[hn++] = "hold A = exit";
    } else if (g_diag_page == 2) {
        hint[hn++] = "A = next page";
        hint[hn++] = "B = back";
        hint[hn++] = "hold B = manage";
    } else {
        hint[hn++] = "A = next page";
        hint[hn++] = "B = back";
        hint[hn++] = "hold A = exit";
    }
    int hy = 160 + (78 - hn * 17) / 2;
    M5.Lcd.setTextColor(hcol);
    for (int i = 0; i < hn; i++) {
        M5.Lcd.setCursor(2, hy);
        M5.Lcd.print(hint[i]);
        hy += 17;
    }
}

static void enter_diag() {
    g_diag = true;
    g_diag_page = 1;
    draw_diag();
}

static void exit_diag() {
    g_diag = false;
    g_mgmt_edit = false;
    g_mgmt_confirm = 0;
    draw_main_ui();
}

// ---- slot management ----
// Do not rebuild NimBLEAddress from raw bytes: that constructor reverses them,
// so deleteBond fails silently. Pass the address object from the bond table.
static bool delete_bond_by_addr(const uint8_t *addr) {
    int n = NimBLEDevice::getNumBonds();
    if (n > MAX_SLOTS) n = MAX_SLOTS;
    for (int i = 0; i < n; i++) {
        NimBLEAddress b = NimBLEDevice::getBondedAddress(i);
        if (memcmp(b.getVal(), addr, 6) == 0) {
            bool ok = NimBLEDevice::deleteBond(b);
            LOGF("[mgmt] deleteBond -> %d\n", ok);
            return ok;
        }
    }
    LOGLN("[mgmt] bond not found");
    return false;
}

static void mgmt_delete_selected() {
    g_del_count++;
    if (g_mgmt_cursor < 0 || g_mgmt_cursor >= g_slot_count) return;
    uint8_t a[6];
    memcpy(a, g_slots[g_mgmt_cursor].addr, 6);
    // Stop advertising first: ble_gap_unpair returns EBUSY while advertising.
    NimBLEDevice::getAdvertising()->stop();
    delay(120);
    delete_bond_by_addr(a);
    int ni = nums_find_addr(a);
    if (ni >= 0) nums_remove_index(ni);
    slots_sync();
    g_adv_quiet_until = millis() + 300;
    if (g_slot_count == 0) g_mgmt_cursor = 0;
    else if (g_mgmt_cursor >= g_slot_count) g_mgmt_cursor = g_slot_count - 1;
    LOGLN("[mgmt] deleted one");
}

static void mgmt_clear_all() {
    g_clr_count++;
    NimBLEDevice::getAdvertising()->stop();
    delay(120);
    NimBLEDevice::deleteAllBonds();
    nums_clear();
    slots_sync();
    g_mgmt_cursor = 0;
    g_mgmt_scroll = 0;
    g_adv_quiet_until = millis() + 300;
    LOGF("[mgmt] cleared all, bonds now %d\n", NimBLEDevice::getNumBonds());
}

static void diag_mgmt_buttons(uint32_t now) {
    // Reset long-press flags before any early return, or they latch true.
    if (M5.BtnA.wasReleased()) g_a_long_done = false;
    if (M5.BtnB.wasReleased()) g_b_long_done = false;

    if (M5.BtnA.wasPressed()) g_pa++;
    if (M5.BtnB.wasPressed()) g_pb++;

    // Use the press edge; click is decided on release and is swallowed here.
    if (g_mgmt_confirm) {
        if (now - g_confirm_shown < 250) {
    // Block the release click so it does not reopen the confirmation.
            if (M5.BtnA.wasPressed() || M5.BtnB.wasPressed())
                g_click_block_until = now + 600;
            return;
        }
        if (M5.BtnA.wasPressed()) {
            g_click_block_until = now + 600;
            if (g_mgmt_confirm == 1) mgmt_delete_selected();
            else mgmt_clear_all();
            g_mgmt_confirm = 0;
            draw_diag();
        } else if (M5.BtnB.wasPressed()) {
            g_click_block_until = now + 600;
            g_mgmt_confirm = 0;
            draw_diag();
        } else if ((int32_t)(now - g_confirm_deadline) >= 0) {
            g_mgmt_confirm = 0;
            draw_diag();
        }
        return;
    }
    if (M5.BtnA.pressedFor(1200) && !g_a_long_done) {
        g_a_long_done = true;
        if (g_mgmt_edit) {
            g_mgmt_edit = false;
            draw_diag();
        } else {
            exit_diag();
        }
    }
    if (M5.BtnB.pressedFor(1200) && !g_b_long_done) {
        g_b_long_done = true;
        if (g_mgmt_edit) {
            g_mgmt_confirm = 2;
            g_confirm_deadline = now + 5000;
            g_confirm_shown = now;
            draw_diag();
        } else {
            g_mgmt_edit = true;
            g_mgmt_cursor = 0;
            g_mgmt_scroll = 0;
            draw_diag();
        }
    }
    if (M5.BtnA.wasClicked() && !g_a_long_done &&
        (int32_t)(now - g_click_block_until) >= 0 && now - g_last_a > 300) {
        g_last_a = now;
        if (g_mgmt_edit) {
            if (g_slot_count > 0) g_mgmt_cursor = (g_mgmt_cursor + 1) % g_slot_count;
            draw_diag();
        } else {
            g_diag_page = 3;
            g_mgmt_edit = false;
            draw_diag();
        }
    }
    if (M5.BtnB.wasClicked() && !g_b_long_done &&
        (int32_t)(now - g_click_block_until) >= 0 && now - g_last_b > 300) {
        g_last_b = now;
        if (g_mgmt_edit) {
            if (g_slot_count > 0) {
                g_mgmt_confirm = 1;
                g_confirm_deadline = now + 5000;
                g_confirm_shown = now;
                draw_diag();
            }
        } else {
            exit_diag();
        }
    }
}

// ---- BLE callbacks ----
class ConnCallbacks : public NimBLEServerCallbacks {
    void onConnect(NimBLEServer *server, NimBLEConnInfo &connInfo) override {
        LOGF("[BLE] connected %d from %s (total %d) bonded=%d enc=%d\n",
                      connInfo.getConnHandle(),
                      connInfo.getAddress().toString().c_str(),
                      server->getConnectedCount(),
                      connInfo.isBonded(), connInfo.isEncrypted());
        // Send a Security Request for every unencrypted connection: Android does
        // not re-encrypt on reconnect, and a stale bond still thinks it is paired.
        if (!connInfo.isEncrypted()) {
            NimBLEDevice::startSecurity(connInfo.getConnHandle());
            LOGLN("[BLE] security initiated");
        }
        active_add(connInfo.getConnHandle());
        slots_sync();
        g_adv_quiet_until = millis() + 500;
    }
    void onAuthenticationComplete(NimBLEConnInfo &connInfo) override {
        bool ok = connInfo.isEncrypted();
        LOGF("[BLE] auth complete from %s bonded=%d enc=%d%s\n",
                      connInfo.getAddress().toString().c_str(),
                      connInfo.isBonded(), ok, ok ? "" : " FAILED");
        // Drop auth failures so they do not occupy a connection slot.
        if (!ok) {
            NimBLEServer *srv = NimBLEDevice::getServer();
            if (srv) {
                srv->disconnect(connInfo.getConnHandle());
                LOGLN("[BLE] auth failed -> disconnected");
            }
        }
    }
    void onDisconnect(NimBLEServer *server, NimBLEConnInfo &connInfo, int reason) override {
        LOGF("[BLE] disconnected %d from %s reason %d (left %d)\n",
                      connInfo.getConnHandle(),
                      connInfo.getAddress().toString().c_str(),
                      reason, server->getConnectedCount());
        g_vol_held = false;
        // Remove the handle only; conn/sub are handled by rematch and grace.
        active_remove(connInfo.getConnHandle());
        g_adv_quiet_until = millis() + 300;
    }
};

class InputCallbacks : public NimBLECharacteristicCallbacks {
    void onSubscribe(NimBLECharacteristic *chr, NimBLEConnInfo &connInfo,
                     uint16_t subValue) override {
        // Resolve through the active handle table; getPeerInfo(index) is buggy.
        int idx = -1;
        NimBLEServer *srv = NimBLEDevice::getServer();
        if (srv) {
            for (int i = 0; i < MAX_ACTIVE; i++) {
                if (g_active_handles[i] == connInfo.getConnHandle()) {
                    NimBLEConnInfo ci = srv->getPeerInfoByHandle(g_active_handles[i]);
                    idx = slot_find_addr(ci.getIdAddress().getVal());
                    break;
                }
            }
        }
        if (idx >= 0) {
            g_slots[idx].sub = (subValue != 0);
            g_slots[idx].offline_since = 0;
        } else {
            g_pending_sub_handle = connInfo.getConnHandle();
            g_pending_sub_value = (subValue != 0);
        }
        LOGF("[sub] v=%d slot=%d (pending=%d)\n", subValue, idx,
                      idx < 0);
    }
    void onRead(NimBLECharacteristic *chr, NimBLEConnInfo &connInfo) override {
        LOGLN("[read]");
    }
    void onWrite(NimBLECharacteristic *chr, NimBLEConnInfo &connInfo) override {
        LOGLN("[write]");
    }
};

// ---- triggering ----
static void send_vol(uint16_t usage) {
    uint8_t report[2] = {(uint8_t)(usage & 0xFF), (uint8_t)(usage >> 8)};
    g_input->setValue(report, 2);
    g_input->notify();
}

// Local buttons and remote ESP-NOW triggers share this path.
static void fire_local(uint8_t kind) {
    if (kind == 1) {
        send_vol(KEY_VOL_UP);
        delay(40);
        send_vol(0x0000);
        g_fires++;
    } else if (kind == 2) {
        if (!g_vol_held) { send_vol(KEY_VOL_UP); g_vol_held = true; }
    } else if (kind == 3) {
        send_vol(0x0000);
        g_vol_held = false;
        g_fires++;
    }
}

// Three sends tolerate packet loss; receivers deduplicate by seq.
static void fire_broadcast(uint8_t kind) {
#if ENABLE_ESPNOW
    if (!g_espnow_ok) return;
    FireMsg m;
    m.magic = 0x5EE8;
    m.board = g_board_id;
    m.seq = ++g_fire_seq;
    m.kind = kind;
    m.t_ms = (uint16_t)millis();
    uint8_t bcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    for (int i = 0; i < 3; i++) {
        esp_now_send(bcast, (uint8_t *)&m, sizeof(m));
        delayMicroseconds(1500);
    }
#else
    (void)kind;
#endif
}

static void photo() {
    fire_local(1);
    fire_broadcast(1);
    LOGF("[photo #%u]\n", g_fires);
}

static void video_toggle() {
    if (!g_vol_held) {
        fire_local(2);
        fire_broadcast(2);
        LOGLN("[video] held");
    } else {
        fire_local(3);
        fire_broadcast(3);
        LOGLN("[video] released");
    }
}

// ---- ESP-NOW ----
#if ENABLE_ESPNOW
static void espnow_recv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
    if (len < 2) return;
    uint16_t magic;
    memcpy(&magic, data, 2);

    // Defer the BLE send to the top of loop: never drive NimBLE from the
    // Wi-Fi callback.
    if (magic == 0x5EE8) {
        if (len < (int)sizeof(FireMsg)) return;
        FireMsg f;
        memcpy(&f, data, sizeof(f));
        if (f.board == g_board_id) return;
        uint32_t now = millis();
        if (g_fire_last_seq[f.board] == f.seq &&
            now - g_fire_last_ms[f.board] < 2000) return;
        g_fire_last_seq[f.board] = f.seq;
        g_fire_last_ms[f.board] = now;
        g_rx_fire = f.kind;
        return;
    }

    if (len < (int)sizeof(BoardMsg)) return;
    BoardMsg m;
    memcpy(&m, data, sizeof(m));
    if (m.magic != 0x5EE5 || m.board == g_board_id) return;
    int slot = -1;
    for (int i = 0; i < MAX_REMOTE; i++) {
        if (g_remote[i].used && g_remote[i].id == m.board) { slot = i; break; }
    }
    if (slot < 0) {
        for (int i = 0; i < MAX_REMOTE; i++) {
            if (!g_remote[i].used) { slot = i; break; }
        }
    }
    if (slot < 0) return;
    g_remote[slot].used = true;
    g_remote[slot].id = m.board;
    g_remote[slot].role = m.role;
    g_remote[slot].ready = m.ready;
    g_remote[slot].total = m.total;
    g_remote[slot].shots = m.shots;
    g_remote[slot].last_ms = millis();
}

static void espnow_init() {
    WiFi.mode(WIFI_STA);
    WiFi.setChannel(1);          // fixed channel 1: all boards must use the same channel
    delay(100);
    if (esp_now_init() != ESP_OK) {
        LOGLN("[espnow] init failed");
        return;
    }
    esp_now_register_recv_cb(espnow_recv);
    esp_now_peer_info_t peer = {};
    memset(peer.peer_addr, 0xFF, 6);
    peer.channel = 0;
    peer.encrypt = false;
    esp_now_add_peer(&peer);
    g_espnow_ok = true;
    LOGF("[espnow] ready id=%02X\n", g_board_id);
}
#endif

// ---- BLE initialization ----
// Rebuild advertising data before every restart: a connection stops it and the
// controller can drop the data, leaving a nameless advertisement.
static void adv_build_data() {
    NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
    adv->clearData();                 // must clear first: addServiceUUID appends and overflows on repeat
    adv->setName(g_dev_name);
    adv->setAppearance(0x03C0);
    adv->addServiceUUID(g_hid->getHidService()->getUUID());
}

static void advertise_now() {
    NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
    if (adv->isAdvertising()) return;
    adv_build_data();
    bool ok = adv->start();
    if (!ok) {
        adv->stop();
        delay(10);
        ok = adv->start();
    }
    if (!ok) g_adv_fail++;
    LOGF("[adv] restart %d (fail %u)\n", ok, (unsigned)g_adv_fail);
}

static void ble_init() {
    boot_sub("a: NimBLE init");
    NimBLEDevice::init(g_dev_name);

    {
        uint8_t mac[6];
        esp_read_mac(mac, ESP_MAC_BT);
        uint8_t rnd[6];
        memcpy(rnd, mac, 6);
        rnd[5] |= 0xC0;
        NimBLEDevice::setOwnAddr(rnd);
        boot_sub("b: addr");
        NimBLEDevice::setOwnAddrType(BLE_OWN_ADDR_RANDOM);
        snprintf(g_addr_str, sizeof(g_addr_str),
                 "%02X:%02X:%02X:%02X:%02X:%02X",
                 rnd[5], rnd[4], rnd[3], rnd[2], rnd[1], rnd[0]);
        snprintf(g_addr_nc, sizeof(g_addr_nc), "%02X%02X%02X%02X%02X%02X",
                 rnd[5], rnd[4], rnd[3], rnd[2], rnd[1], rnd[0]);
#if ENABLE_ESPNOW
        // Use the last factory BT address byte: the first byte is the OUI, shared per batch.
        g_board_id = mac[5];
#endif
        LOGF("[BLE] addr %02X:%02X:%02X:%02X:%02X:%02X\n",
                      rnd[5], rnd[4], rnd[3], rnd[2], rnd[1], rnd[0]);
    }

    NimBLEDevice::setPower(ESP_PWR_LVL_P9);

    boot_sub("c: security");
    NimBLEDevice::setSecurityAuth(true, false, true);

    boot_sub("d: server/HID");
    NimBLEServer *server = NimBLEDevice::createServer();
    server->setCallbacks(new ConnCallbacks());

    g_hid = new NimBLEHIDDevice(server);
    g_hid->setManufacturer("KB");
    g_hid->setHidInfo(0x00, 0x01);
    // Empty PnP values crash the iPadOS Bluetooth stack.
    g_hid->setPnp(0x02, 0x1915, 0xEEEE, 0x0001);
    g_hid->setReportMap((uint8_t *)REPORT_MAP, sizeof(REPORT_MAP));
    g_input = g_hid->getInputReport(1);
    g_input->setCallbacks(new InputCallbacks());

    NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
    adv->setName(g_dev_name);
    adv->setAppearance(0x03C0);
    adv->addServiceUUID(g_hid->getHidService()->getUUID());
    boot_sub("e: advertise");
    adv->start();
    LOGLN("[BLE] advertising");
}

// ---- main program ----
static void boot_stage(int n) {
    M5.Lcd.fillRect(0, 148, 135, 22, TFT_BLACK);
    M5.Lcd.setFont(&fonts::DejaVu12);
    M5.Lcd.setTextColor(TFT_DARKGREY);
    char buf[20];
    snprintf(buf, sizeof(buf), "booting %d/5", n);
    int w = M5.Lcd.textWidth(buf);
    M5.Lcd.setCursor((135 - w) / 2, 148);
    M5.Lcd.print(buf);
}

static void boot_sub(const char *what) {
    LOGF("[boot] %s\n", what);
}

void setup() {
    for (int i = 0; i < MAX_ACTIVE; i++) g_active_handles[i] = 0xFFFF;
    nums_load();
    M5.begin();
    M5.Lcd.setRotation(0);
    M5.Lcd.fillScreen(TFT_BLACK);
    M5.Lcd.setFont(&fonts::DejaVu18);
    int tx = (135 - M5.Lcd.textWidth("MULTI")) / 2;
    M5.Lcd.setCursor(tx, 78);
    M5.Lcd.setTextColor(TFT_CYAN);
    M5.Lcd.print("MULTI");
    tx = (135 - M5.Lcd.textWidth("SHUTTER")) / 2;
    M5.Lcd.setCursor(tx, 106);
    M5.Lcd.setTextColor(TFT_WHITE);
    M5.Lcd.print("SHUTTER");
    M5.Lcd.setFont(&fonts::DejaVu12);
    tx = (135 - M5.Lcd.textWidth("booting")) / 2;
    M5.Lcd.setCursor(tx, 148);
    M5.Lcd.setTextColor(TFT_DARKGREY);
    M5.Lcd.print("booting 1/5");

    Serial.begin(115200);
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT && \
    defined(ARDUINO_USB_MODE) && ARDUINO_USB_MODE
    // With USB attached and no reader, a full CDC buffer blocks the main loop;
    // a timeout of 0 drops log output instead.
    Serial.setTxTimeoutMs(0);
#endif
    delay(100);
    LOGLN("\n=== capture v3 ===");
    LOGF("[boot] reset_reason=%d heap=%d\n", (int)esp_reset_reason(), (int)ESP.getFreeHeap());

    snprintf(g_dev_name, sizeof(g_dev_name), "KB-%s", BOARD_ROLE);
    boot_stage(2);
    boot_sub("a: NimBLE init");
    ble_init();
    boot_stage(3);
    slots_sync();

#if ENABLE_ESPNOW
    boot_stage(4);
    espnow_init();
#endif

    boot_stage(5);
    read_battery();
    g_batt_at = millis();
    delay(3000);

    draw_main_ui();
}

void loop() {
    M5.update();
    uint32_t now = millis();

#if ENABLE_ESPNOW
    if (g_rx_fire) {
        uint8_t k = g_rx_fire;
        g_rx_fire = 0;
        fire_local(k);
    }
#endif

    // Restart advertising if it stopped, but skip while all connection slots
    // are used: it cannot start, and it recovers after one device disconnects.
    if (!NimBLEDevice::getAdvertising()->isAdvertising() && now >= g_adv_quiet_until) {
        NimBLEServer *srv = NimBLEDevice::getServer();
        int conns = srv ? srv->getConnectedCount() : 0;
        if (conns < CONFIG_BT_NIMBLE_MAX_CONNECTIONS && now - g_last_adv_try > 500) {
            g_last_adv_try = now;
            advertise_now();
        }
    }

    if (g_diag && g_diag_page == 2) {
        diag_mgmt_buttons(now);
    } else {
        if (M5.BtnA.pressedFor(1500) && !g_a_long_done) {
            g_a_long_done = true;
            if (g_diag) exit_diag(); else enter_diag();
        } else if (M5.BtnA.wasClicked() && !g_a_long_done && now - g_last_a > 300) {
            g_last_a = now;
            if (g_diag) {
                g_diag_page = g_diag_page % 3 + 1;
                g_mgmt_edit = false;
                draw_diag();
            } else {
                photo();
            }
        }
        if (M5.BtnA.wasReleased()) g_a_long_done = false;

        if (M5.BtnB.wasClicked() && now - g_last_b > 300) {
            g_last_b = now;
            if (g_diag) exit_diag(); else video_toggle();
        }
    }

    static uint32_t last_slot_refresh = 0;
    if (now - last_slot_refresh > 2000) {
        last_slot_refresh = now;
        slots_sync();
        slots_rematch();
    }

    if (now - g_batt_at > 20000) {
        g_batt_at = now;
        read_battery();
    }

#if ENABLE_ESPNOW
    if (g_espnow_ok && now - g_last_bcast > 2000) {
        g_last_bcast = now;
        BoardMsg m;
        m.magic = 0x5EE5;
        m.board = g_board_id;
        m.role = g_role_num;
        m.ready = (uint8_t)ready_count();
        m.total = (uint8_t)g_slot_count;
        m.shots = (uint16_t)g_fires;
        uint8_t bcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
        esp_now_send(bcast, (uint8_t *)&m, sizeof(m));
    }
#endif

    if (!g_diag) {
        paint_battery();
        paint_ready();
        paint_grid();
        paint_shots();
        paint_remote();
    }

    static uint32_t last_diag_refresh = 0;
    if (g_diag && g_diag_page == 3 && now - last_diag_refresh > 2000) {
        last_diag_refresh = now;
        draw_diag();
    }

    delay(20);
}
