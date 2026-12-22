#include "devices.h"

#include <string.h>
#include <math.h>
#include <stdio.h>
#include <algorithm>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_timer.h"

namespace {

constexpr size_t kMaxDevices = 256;
constexpr size_t kMaxSamples = 2048;
constexpr size_t kMaxProtected = 32;
constexpr uint32_t kStreakResetMs = 120000;   // absence > 2 min starts a fresh follow window
constexpr uint32_t kStreakPingMs  = 15000;    // count distinct 15 s sighting intervals

struct Device {
    bool     used;
    uint8_t  addr[6];
    uint8_t  addr_type;
    char     name[32];
    bool     name_complete; // true if `name` came from a Complete Local Name (0x09)
    Kind     kind;
    uint32_t sig;
    uint16_t company;
    uint8_t  apple_type;
    uint16_t model;
    uint8_t  findmy_len;
    uint8_t  channel;      // Wi-Fi
    uint8_t  auth;         // Wi-Fi, wifi_auth_mode_t
    float    ema;
    float    rank;         // strength used for list order; 0 = not set yet
    int8_t   peak;
    uint32_t first_ms;
    uint32_t last_ms;
    uint32_t last_ping_ms;
    uint32_t streak_pings;
    uint32_t count;
    uint32_t motion0;      // s_motion_s when first heard in the current streak
    uint32_t env_seen0;    // s_distinct_seen when current streak started (for env turnover)
    float    rssi_var_ema; // smoothed (rssi - ema)^2
    float    adv_int_ema;  // smoothed inter-advertisement interval (ms)
    float    entropy_ema;  // smoothed advertisement payload entropy
    uint8_t  ad_type_mask; // bitmask of BLE AD types seen
    uint8_t  ad_len;       // latest raw AD length
    uint8_t  mfg_len;      // latest manufacturer data length
    int8_t   tx_power;     // advertised TX power, 127 = absent
    bool     le_only;      // BLE Flags bit 0x04
    uint32_t behav_sig;    // passive behavioral signature
};

constexpr float   kRankStep = 6.0f;   // dB a signal must change before its row moves

Device            s_dev[kMaxDevices];
Sample            s_samples[kMaxSamples];
size_t            s_sample_head = 0;   // next write index
size_t            s_sample_n = 0;
Target            s_target;
ProtectedDevice   s_prot[kMaxProtected];
size_t            s_prot_n = 0;
uint32_t          s_heard = 0;
uint32_t          s_motion_s = 0;
uint32_t          s_distinct_seen = 0;
SemaphoreHandle_t s_lock;

struct Lock {
    Lock() { xSemaphoreTake(s_lock, portMAX_DELAY); }
    ~Lock() { xSemaphoreGive(s_lock); }
};

inline uint32_t elapsed_ms(uint32_t now, uint32_t then) {
    int32_t diff = (int32_t)(now - then);
    return diff > 0 ? (uint32_t)diff : 0u;
}

// Apple proximity-pairing model ids (bytes 2-3 of the 0x07 message).
// Best-effort: unknown ids fall back to "AirPods / Beats".
struct Model { uint16_t id; const char *name; };
const Model kAppleModels[] = {
    {0x0220, "AirPods (1st gen)"},   {0x0F20, "AirPods (2nd gen)"},
    {0x1320, "AirPods (3rd gen)"},   {0x1920, "AirPods 4"},
    {0x1B20, "AirPods 4 (ANC)"},     {0x0E20, "AirPods Pro"},
    {0x1420, "AirPods Pro 2"},       {0x2420, "AirPods Pro 2 (USB-C)"},
    {0x0A20, "AirPods Max"},         {0x1F20, "AirPods Max (USB-C)"},
    {0x0320, "Powerbeats3"},         {0x0520, "BeatsX"},
    {0x0620, "Beats Solo3"},         {0x0920, "Beats Studio3"},
    {0x0B20, "Powerbeats Pro"},      {0x0C20, "Beats Solo Pro"},
    {0x1020, "Beats Flex"},          {0x1120, "Beats Studio Buds"},
    {0x1220, "Beats Fit Pro"},       {0x1620, "Beats Studio Buds+"},
    {0x1720, "Beats Studio Pro"},    {0x1D20, "Powerbeats Pro 2"},
};

const char *apple_model_name(uint16_t id) {
    for (const auto &m : kAppleModels) if (m.id == id) return m.name;
    return nullptr;
}

bool same_addr(const uint8_t a[6], const uint8_t b[6]) { return memcmp(a, b, 6) == 0; }

// Rank how specific a classification is, so a later, vaguer packet
// from the same address doesn't overwrite a better one.
int rank(Kind k) {
    switch (k) {
    case Kind::AirPods:  return 9;
    case Kind::FindMy:   return 8;
    case Kind::SmartTag: return 8;
    case Kind::Tile:     return 8;
    case Kind::FastPair: return 6;
    case Kind::Apple:    return 4;
    case Kind::Samsung:  return 4;
    case Kind::Microsoft:return 3;
    case Kind::Named:    return 2;
    default:             return 0;
    }
}

struct Parsed {
    char     name[32] = {0};
    bool     name_complete = false;
    Kind     kind = Kind::Unknown;
    uint32_t sig = 0;
    uint16_t company = 0xFFFF;
    uint8_t  apple_type = 0;
    uint16_t model = 0;
    uint8_t  findmy_len = 0;
    uint8_t  ad_type_mask = 0;
    uint8_t  ad_len = 0;
    uint8_t  mfg_len = 0;
    int8_t   tx_power = 127;
    bool     le_only = false;
    float    entropy = 0.0f;
};

void parse_apple(const uint8_t *p, size_t n, Parsed &r) {
    // Apple manufacturer data is a list of [type, length, payload...].
    size_t i = 0;
    while (i + 2 <= n) {
        uint8_t type = p[i], len = p[i + 1];
        const uint8_t *pl = p + i + 2;
        size_t avail = n - (i + 2);
        if (len > avail) len = (uint8_t)avail;
        if (type == 0x07 && len >= 3) {                 // proximity pairing
            r.kind = Kind::AirPods;
            r.apple_type = 0x07;
            r.model = (uint16_t)((pl[1] << 8) | pl[2]);
            r.sig = 0x07000000u | r.model;
        } else if (type == 0x12 && rank(r.kind) < rank(Kind::FindMy)) { // Find My
            r.kind = Kind::FindMy;
            r.apple_type = 0x12;
            r.findmy_len = len;
            // Near-owner Find My beacons have no device-specific payload, so do
            // not assign a shared signature that would merge unrelated devices.
        } else if (rank(r.kind) < rank(Kind::Apple)) {
            r.kind = Kind::Apple;
            r.apple_type = type;
        }
        i += 2 + len;
    }
    if (r.kind == Kind::Unknown) r.kind = Kind::Apple;
}

void bump(Parsed &r, Kind k, uint32_t sig = 0) {
    if (rank(k) > rank(r.kind)) { r.kind = k; if (sig) r.sig = sig; }
}

Parsed parse(const uint8_t *d, size_t n) {
    Parsed r;
    r.ad_len = (uint8_t)std::min<size_t>(n, 255);
    r.entropy = signal_ai::payload_entropy(d, n);
    size_t i = 0;
    while (i < n) {
        uint8_t l = d[i];
        if (l == 0 || i + 1 + l > n) break;
        uint8_t t = d[i + 1];
        const uint8_t *p = d + i + 2;
        size_t pl = l - 1;
        switch (t) {
        case 0x01:                                      // Flags
            r.ad_type_mask |= 0x01;
            if (pl >= 1 && (p[0] & 0x04)) r.le_only = true;
            break;
        case 0x06: case 0x07:                           // 128-bit service UUIDs
            r.ad_type_mask |= 0x04;
            break;
        case 0x0A:                                      // TX Power Level
            r.ad_type_mask |= 0x10;
            if (pl >= 1) r.tx_power = (int8_t)p[0];
            break;
        case 0x19:                                      // Appearance
            r.ad_type_mask |= 0x40;
            break;
        case 0x08: case 0x09: {                         // short / complete name
            r.ad_type_mask |= 0x08;
            size_t c = std::min(pl, sizeof(r.name) - 1);
            if (t == 0x09 || r.name[0] == 0) {
                memcpy(r.name, p, c);
                r.name[c] = 0;
                r.name_complete = (t == 0x09);
                for (size_t k = 0; k < c; ++k)
                    if ((uint8_t)r.name[k] < 0x20 || (uint8_t)r.name[k] > 0x7E) r.name[k] = '?';
            }
            break;
        }
        case 0xFF:                                      // manufacturer data
            r.ad_type_mask |= 0x80;
            if (pl > r.mfg_len) r.mfg_len = (uint8_t)std::min<size_t>(pl, 255);
            if (pl >= 2) {
                uint16_t co = (uint16_t)(p[0] | (p[1] << 8));
                r.company = co;
                if (co == 0x004C) parse_apple(p + 2, pl - 2, r);
                else if (co == 0x0075) bump(r, Kind::Samsung);
                else if (co == 0x0006) bump(r, Kind::Microsoft);
            }
            break;
        case 0x02: case 0x03:                           // 16-bit service UUIDs
        case 0x16:                                      // 16-bit service data
            r.ad_type_mask |= (t == 0x16) ? 0x20 : 0x02;
            for (size_t k = 0; k + 1 < pl; k += 2) {
                uint16_t u = (uint16_t)(p[k] | (p[k + 1] << 8));
                if (u == 0xFEED || u == 0xFEEC || u == 0xFD84) bump(r, Kind::Tile);
                else if (u == 0xFD5A || u == 0xFD69) bump(r, Kind::SmartTag);
                else if (u == 0xFE2C) bump(r, Kind::FastPair);
                if (t == 0x16) break;                   // service data: only first UUID
            }
            break;
        default:
            break;
        }
        i += 1 + l;
    }
    if (r.kind == Kind::Unknown && r.name[0]) r.kind = Kind::Named;
    return r;
}

void describe(const Device &d, DeviceView &v) {
    char addr[18];
    snprintf(addr, sizeof addr, "%02X:%02X:%02X:%02X:%02X:%02X",
             d.addr[5], d.addr[4], d.addr[3], d.addr[2], d.addr[1], d.addr[0]);
    const char *model = d.kind == Kind::AirPods ? apple_model_name(d.model) : nullptr;

    switch (d.kind) {
    case Kind::AirPods:
        snprintf(v.label, sizeof v.label, "%s", model ? model : "AirPods / Beats");
        snprintf(v.detail, sizeof v.detail, "Case open or in use  |  id %04X", d.model);
        break;
    case Kind::FindMy:
        snprintf(v.label, sizeof v.label, "Find My item");
        snprintf(v.detail, sizeof v.detail, "%s",
                 d.findmy_len > 2 ? "Away from its owner (AirTag, AirPods...)"
                                  : "Near its owner (AirTag, AirPods...)");
        break;
    case Kind::Apple:
        snprintf(v.label, sizeof v.label, "%s", d.name[0] ? d.name : "Apple device");
        snprintf(v.detail, sizeof v.detail, "iPhone / iPad / Mac / Watch  |  %s", addr);
        break;
    case Kind::Tile:
        snprintf(v.label, sizeof v.label, "Tile tracker");
        snprintf(v.detail, sizeof v.detail, "%s", addr);
        break;
    case Kind::SmartTag:
        snprintf(v.label, sizeof v.label, "Galaxy SmartTag");
        snprintf(v.detail, sizeof v.detail, "%s", addr);
        break;
    case Kind::Samsung:
        snprintf(v.label, sizeof v.label, "%s", d.name[0] ? d.name : "Samsung device");
        snprintf(v.detail, sizeof v.detail, "Samsung  |  %s", addr);
        break;
    case Kind::FastPair:
        snprintf(v.label, sizeof v.label, "%s", d.name[0] ? d.name : "Fast Pair device");
        snprintf(v.detail, sizeof v.detail, "Google Fast Pair (earbuds etc.)  |  %s", addr);
        break;
    case Kind::Microsoft:
        snprintf(v.label, sizeof v.label, "%s", d.name[0] ? d.name : "Windows device");
        snprintf(v.detail, sizeof v.detail, "Microsoft  |  %s", addr);
        break;
    case Kind::Named:
        snprintf(v.label, sizeof v.label, "%s", d.name);
        snprintf(v.detail, sizeof v.detail, "%s", addr);
        break;
    case Kind::WifiAP: {
        static const char *kAuth[] = {"Open", "WEP", "WPA", "WPA2", "WPA/WPA2", "WPA2 Enterprise",
                                      "WPA3", "WPA2/WPA3", "WAPI", "Open (encrypted)"};
        const char *auth = d.auth < sizeof kAuth / sizeof kAuth[0] ? kAuth[d.auth] : "Secured";
        snprintf(v.label, sizeof v.label, "%s", d.name[0] ? d.name : "Hidden network");
        snprintf(v.detail, sizeof v.detail, "Channel %u  |  %s  |  %s", (unsigned)d.channel, auth, addr);
        break;
    }
    default:
        if (v.ai_guess != signal_ai::BleGuess::None && v.ai_guess_conf >= 60) {
            snprintf(v.label, sizeof v.label, "Likely %s", signal_ai::ble_guess_name(v.ai_guess));
            if (d.company != 0xFFFF)
                snprintf(v.detail, sizeof v.detail, "AI %u%%  |  maker 0x%04X  |  %s",
                         (unsigned)v.ai_guess_conf, d.company, addr);
            else
                snprintf(v.detail, sizeof v.detail, "AI %u%%  |  %s", (unsigned)v.ai_guess_conf, addr);
        } else {
            snprintf(v.label, sizeof v.label, "Unnamed device");
            if (d.company != 0xFFFF)
                snprintf(v.detail, sizeof v.detail, "maker 0x%04X  |  %s", d.company, addr);
            else
                snprintf(v.detail, sizeof v.detail, "%s", addr);
        }
        break;
    }
}

bool matches_target(const Device &d) {
    if (!s_target.active) return false;
    if (s_target.by_sig) return d.sig != 0 && d.sig == s_target.sig;
    return d.addr_type == s_target.addr_type && same_addr(d.addr, s_target.addr);
}

bool is_protected(const Device &d) {
    if (matches_target(d)) return true;
    for (size_t i = 0; i < s_prot_n; ++i) {
        const auto &p = s_prot[i];
        if (p.by_sig ? (p.sig != 0 && d.sig == p.sig)
                     : (d.addr_type == p.addr_type && same_addr(d.addr, p.addr)))
            return true;
    }
    return false;
}

void fill_view(const Device &d, uint32_t t, DeviceView &v) {
    v = DeviceView{};
    v.rank = d.rank;
    memcpy(v.addr, d.addr, 6);
    v.addr_type = d.addr_type;
    v.kind = d.kind;
    v.sig = d.sig;
    v.rssi = d.ema;
    v.peak = d.peak;
    v.age_ms = elapsed_ms(t, d.last_ms);
    v.count = d.count;
    v.channel = d.channel;
    memcpy(v.name, d.name, sizeof v.name);
    v.seen_ms = elapsed_ms(t, d.first_ms);
    v.moved_s = s_motion_s >= d.motion0 ? (s_motion_s - d.motion0) : 0u;
    v.streak_pings = d.streak_pings;
    v.away = d.kind == Kind::FindMy && d.findmy_len > 2;
    // Public addresses, Wi-Fi, and "static random" ones (top bits 11) stay put.
    v.stable_addr = d.addr_type != 1 || (d.addr[5] & 0xC0) == 0xC0;
    v.behav_sig = d.behav_sig;

    // Model 4: passive unknown BLE device fingerprinter
    if (d.kind == Kind::Unknown && d.addr_type != kAddrTypeWifi && d.ad_len > 0) {
        signal_ai::BleAdFeatures f{};
        f.ad_type_mask = d.ad_type_mask;
        f.addr_type = d.addr_type;
        f.addr_msb = d.addr[5];
        f.ad_len = d.ad_len;
        f.mfg_len = d.mfg_len;
        f.tx_power = d.tx_power;
        f.adv_interval_ms = d.adv_int_ema;
        f.entropy = d.entropy_ema;
        f.le_only_flag = d.le_only;
        auto g = signal_ai::ble_classify_unknown(f);
        v.ai_guess = g.guess;
        v.ai_guess_conf = g.conf;
    }

    // Model 2: behavioral tracker / "following you" scorer (BLE only, >= 60 s seen)
    if (d.kind != Kind::WifiAP && v.seen_ms >= 60000 && d.count >= 3) {
        uint32_t new_others = s_distinct_seen >= d.env_seen0 ? (s_distinct_seen - d.env_seen0) : 0u;
        bool known_trk = d.kind == Kind::Tile || d.kind == Kind::SmartTag || v.away;
        bool beacon_like = v.away || (v.ai_guess == signal_ai::BleGuess::BeaconTracker && v.ai_guess_conf >= 60) ||
                           (d.le_only && d.name[0] == 0 && d.mfg_len >= 12);
        signal_ai::TrackerInput tin{};
        tin.seen_min = v.seen_ms / 60000.0f;
        tin.moved_min = v.moved_s / 60.0f;
        tin.streak_pings = (float)v.streak_pings;
        tin.rssi_dbm = v.rssi;
        tin.rssi_std = sqrtf(std::max(0.0f, d.rssi_var_ema));
        tin.adv_interval_ms = d.adv_int_ema > 5.0f ? d.adv_int_ema : 500.0f;
        tin.known_tracker_type = known_trk;
        tin.away_or_beacon = beacon_like;
        tin.env_turnover = std::min(3.0f, new_others / 20.0f);
        v.follow_score = signal_ai::tracker_follow_score(tin);
    }

    describe(d, v);
}

} // namespace

uint32_t now_ms() { return (uint32_t)(esp_timer_get_time() / 1000); }

void devices_init() {
    s_lock = xSemaphoreCreateMutex();
    memset(s_dev, 0, sizeof s_dev);
}

void devices_feed(const uint8_t addr[6], uint8_t addr_type, int8_t rssi,
                  const uint8_t *data, size_t len) {
    if (rssi == 127 || rssi < -110) return;            // 127 = not available
    Parsed p = parse(data, len);

    Lock lock;
    uint32_t t = now_ms();
    ++s_heard;

    Device *d = nullptr, *free_slot = nullptr, *oldest = nullptr, *oldest_any = nullptr;
    uint32_t oldest_age = 0, oldest_any_age = 0;
    for (auto &e : s_dev) {
        if (!e.used) { if (!free_slot) free_slot = &e; continue; }
        if (e.addr_type == addr_type && same_addr(e.addr, addr)) { d = &e; break; }
        uint32_t age = elapsed_ms(t, e.last_ms);
        if (!oldest_any || age > oldest_any_age) { oldest_any = &e; oldest_any_age = age; }
        if (!is_protected(e) && (!oldest || age > oldest_age)) { oldest = &e; oldest_age = age; }
    }
    if (!d) {
        d = free_slot ? free_slot : (oldest ? oldest : oldest_any);
        memset(d, 0, sizeof *d);
        d->used = true;
        memcpy(d->addr, addr, 6);
        d->addr_type = addr_type;
        d->company = 0xFFFF;
        d->tx_power = 127;
        d->ema = rssi;
        d->peak = rssi;
        d->first_ms = t;
        d->last_ping_ms = t;
        d->streak_pings = 1;
        d->motion0 = s_motion_s;
        d->env_seen0 = ++s_distinct_seen;
        d->adv_int_ema = 500.0f;
        d->entropy_ema = p.entropy;
    } else if (d->count > 0) {
        uint32_t dt_ms = elapsed_ms(t, d->last_ms);
        if (dt_ms > kStreakResetMs) {
            d->first_ms = t;
            d->motion0 = s_motion_s;
            d->env_seen0 = s_distinct_seen;
            d->last_ping_ms = t;
            d->streak_pings = 1;
        } else {
            if (dt_ms >= 20 && dt_ms <= 10000)
                d->adv_int_ema += 0.2f * ((float)dt_ms - d->adv_int_ema);
            if (elapsed_ms(t, d->last_ping_ms) >= kStreakPingMs) {
                ++d->streak_pings;
                d->last_ping_ms = t;
            }
        }
    }

    // Update passive BLE behavioral & advertisement fingerprint fields
    d->ad_type_mask |= p.ad_type_mask;
    if (p.ad_len > d->ad_len) d->ad_len = p.ad_len;
    if (p.mfg_len > d->mfg_len) d->mfg_len = p.mfg_len;
    if (p.tx_power != 127) d->tx_power = p.tx_power;
    if (p.le_only) d->le_only = true;
    if (p.ad_len > 0) d->entropy_ema += 0.25f * (p.entropy - d->entropy_ema);

    if (p.name[0] && (p.name_complete || !d->name_complete || d->name[0] == 0)) {
        memcpy(d->name, p.name, sizeof d->name);
        if (p.name_complete) d->name_complete = true;
    }
    if (p.company != 0xFFFF) d->company = p.company;
    if (rank(p.kind) >= rank(d->kind) && p.kind != Kind::Unknown) {
        d->kind = p.kind;
        if (p.sig) d->sig = p.sig;
        if (p.apple_type) d->apple_type = p.apple_type;
        if (p.model) d->model = p.model;
        if (p.findmy_len) d->findmy_len = p.findmy_len;
    }
    if (d->kind == Kind::Unknown && d->name[0]) d->kind = Kind::Named;

    {
        signal_ai::BleAdFeatures f{};
        f.ad_type_mask = d->ad_type_mask;
        f.addr_type = d->addr_type;
        f.addr_msb = d->addr[5];
        f.ad_len = d->ad_len;
        f.mfg_len = d->mfg_len;
        f.tx_power = d->tx_power;
        f.adv_interval_ms = d->adv_int_ema;
        f.entropy = d->entropy_ema;
        f.le_only_flag = d->le_only;
        d->behav_sig = signal_ai::ble_behavioral_sig(f, d->company);
    }

    // Smooth more when packets arrive in bursts.
    float a = (elapsed_ms(t, d->last_ms) > 1500) ? 0.6f : 0.25f;
    float diff = (float)rssi - d->ema;
    if (d->count > 0) d->rssi_var_ema += 0.15f * (diff * diff - d->rssi_var_ema);
    d->ema = d->count ? d->ema + a * diff : rssi;
    if (rssi > d->peak) d->peak = rssi;
    d->last_ms = t;
    ++d->count;

    if (matches_target(*d)) {
        s_samples[s_sample_head] = {t, rssi};
        s_sample_head = (s_sample_head + 1) % kMaxSamples;
        if (s_sample_n < kMaxSamples) ++s_sample_n;
    }
}

void devices_feed_wifi(const uint8_t bssid[6], const char *ssid, int8_t rssi,
                       uint8_t channel, uint8_t authmode) {
    // Show BSSIDs in the same byte order as Bluetooth addresses (reversed in storage).
    uint8_t addr[6];
    for (int i = 0; i < 6; ++i) addr[i] = bssid[5 - i];

    Lock lock;
    uint32_t t = now_ms();
    Device *d = nullptr, *free_slot = nullptr, *oldest = nullptr, *oldest_any = nullptr;
    uint32_t oldest_age = 0, oldest_any_age = 0;
    for (auto &e : s_dev) {
        if (!e.used) { if (!free_slot) free_slot = &e; continue; }
        if (e.addr_type == kAddrTypeWifi && same_addr(e.addr, addr)) { d = &e; break; }
        uint32_t age = elapsed_ms(t, e.last_ms);
        if (!oldest_any || age > oldest_any_age) { oldest_any = &e; oldest_any_age = age; }
        if (!is_protected(e) && (!oldest || age > oldest_age)) { oldest = &e; oldest_age = age; }
    }
    if (!d) {
        d = free_slot ? free_slot : (oldest ? oldest : oldest_any);
        memset(d, 0, sizeof *d);
        d->used = true;
        memcpy(d->addr, addr, 6);
        d->addr_type = kAddrTypeWifi;
        d->kind = Kind::WifiAP;
        d->company = 0xFFFF;
        d->ema = rssi;
        d->peak = rssi;
        d->first_ms = t;
        d->last_ping_ms = t;
        d->streak_pings = 1;
        d->motion0 = s_motion_s;
    }
    size_t n = strnlen(ssid, 32);
    if (n) {
        size_t c = std::min(n, sizeof d->name - 1);
        memcpy(d->name, ssid, c);
        d->name[c] = 0;
        for (size_t k = 0; k < c; ++k)
            if ((uint8_t)d->name[k] < 0x20 || (uint8_t)d->name[k] > 0x7E) d->name[k] = '?';
    }
    d->channel = channel;
    d->auth = authmode;
    // One reading per scan, so follow changes faster than for Bluetooth.
    d->ema = d->count ? d->ema + 0.5f * (rssi - d->ema) : rssi;
    if (rssi > d->peak) d->peak = rssi;
    d->last_ms = t;
    ++d->count;

    if (matches_target(*d)) {
        s_samples[s_sample_head] = {t, rssi};
        s_sample_head = (s_sample_head + 1) % kMaxSamples;
        if (s_sample_n < kMaxSamples) ++s_sample_n;
    }
}

static bool passes(const Device &d, Filter f) {
    if (f == Filter::Any) return true;
    if ((f == Filter::Wifi) != (d.kind == Kind::WifiAP)) return false;
    switch (f) {
    case Filter::Findable:
        return d.kind == Kind::AirPods || d.kind == Kind::FindMy || d.kind == Kind::Tile ||
               d.kind == Kind::SmartTag || d.kind == Kind::FastPair;
    case Filter::Named:
        return d.kind != Kind::Unknown;
    default:
        return true;
    }
}

void devices_snapshot(std::vector<DeviceView> &out, Filter filter, uint32_t max_age_ms) {
    out.clear();
    {
        Lock lock;
        uint32_t t = now_ms();
        for (auto &d : s_dev) {
            if (!d.used || elapsed_ms(t, d.last_ms) > max_age_ms || !passes(d, filter)) continue;
            // The list is ordered by a strength that only follows the real one
            // once it has moved by more than kRankStep, so rows don't keep
            // swapping places over normal signal flutter.
            if (d.rank == 0 || fabsf(d.ema - d.rank) > kRankStep) d.rank = d.ema;
            DeviceView v;
            fill_view(d, t, v);
            out.push_back(v);
        }
    }
    std::sort(out.begin(), out.end(),
              [](const DeviceView &a, const DeviceView &b) {
                  if (a.rank != b.rank) return a.rank > b.rank;
                  return memcmp(a.addr, b.addr, 6) < 0;
              });
}

uint32_t devices_age_of(const uint8_t addr[6], uint8_t addr_type, uint32_t sig, bool by_sig) {
    Lock lock;
    uint32_t t = now_ms(), best = UINT32_MAX;
    for (const auto &d : s_dev) {
        if (!d.used) continue;
        bool hit = by_sig ? (sig != 0 && d.sig == sig)
                          : (d.addr_type == addr_type && same_addr(d.addr, addr));
        if (hit) best = std::min(best, elapsed_ms(t, d.last_ms));
    }
    return best;
}

bool devices_find(const uint8_t addr[6], uint8_t addr_type, uint32_t sig, bool by_sig, DeviceView &out) {
    Lock lock;
    uint32_t t = now_ms(), best_age = UINT32_MAX;
    const Device *best = nullptr;
    for (const auto &d : s_dev) {
        if (!d.used) continue;
        bool hit = by_sig ? (sig != 0 && d.sig == sig)
                          : (d.addr_type == addr_type && same_addr(d.addr, addr));
        if (!hit) continue;
        uint32_t age = elapsed_ms(t, d.last_ms);
        if (!best || age < best_age) { best = &d; best_age = age; }
    }
    if (!best) return false;
    fill_view(*best, t, out);
    return true;
}

void devices_set_protected(const ProtectedDevice *list, size_t n) {
    if (!s_lock) return;
    Lock lock;
    s_prot_n = std::min(n, kMaxProtected);
    if (s_prot_n && list) memcpy(s_prot, list, s_prot_n * sizeof(ProtectedDevice));
}

void devices_set_motion_s(uint32_t seconds) { Lock lock; s_motion_s = seconds; }

uint32_t devices_heard_total() { Lock lock; return s_heard; }

size_t devices_count(uint32_t max_age_ms) {
    Lock lock;
    uint32_t t = now_ms();
    size_t n = 0;
    for (const auto &d : s_dev) if (d.used && elapsed_ms(t, d.last_ms) <= max_age_ms) ++n;
    return n;
}

void target_set(const DeviceView &dev, bool follow_type) {
    Lock lock;
    s_target.active = true;
    s_target.by_sig = follow_type && dev.sig != 0;
    s_target.sig = dev.sig;
    memcpy(s_target.addr, dev.addr, 6);
    s_target.addr_type = dev.addr_type;
    s_target.wifi_channel = dev.kind == Kind::WifiAP ? dev.channel : 0;
    snprintf(s_target.label, sizeof s_target.label, "%s", dev.label);
    s_sample_head = 0;
    s_sample_n = 0;
}

void target_clear() {
    Lock lock;
    s_target.active = false;
    s_sample_n = 0;
}

void target_rename(const char *label) {
    Lock lock;
    snprintf(s_target.label, sizeof s_target.label, "%s", label);
}

Target target_get() { Lock lock; return s_target; }

void target_samples(std::vector<Sample> &out, uint32_t since_ms) {
    out.clear();
    Lock lock;
    size_t start = (s_sample_head + kMaxSamples - s_sample_n) % kMaxSamples;
    for (size_t k = 0; k < s_sample_n; ++k) {
        const Sample &s = s_samples[(start + k) % kMaxSamples];
        if ((int32_t)(s.t_ms - since_ms) >= 0) out.push_back(s);
    }
}
