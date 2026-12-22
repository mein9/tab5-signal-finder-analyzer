// On-device SVD-compressed pure-integer tiny AI suite for Signal Finder & Analyzer.
// Four lightweight int8/int16 models (~2 KB total weights, <1 ms on ESP32-P4):
//   1. RTL-SDR RF burst & modulation classifier (LTE/5G phone vs FM vs ISM vs CW/spur)
//   2. Behavioral tracker / "following you" risk scorer + rotating-MAC fingerprint
//   3. Sweep radar IRLS-Huber cardioid denoiser + bearing confidence cone estimator
//   4. Passive unknown BLE device fingerprinter
#pragma once

#include <stdint.h>
#include <stddef.h>

namespace signal_ai {

// ---------------- 1. RTL-SDR RF Burst Classifier ----------------
enum class RfClass : uint8_t {
    Quiet = 0,
    Cellular,     // LTE / 5G phone uplink burst
    NarrowFM,     // Narrowband FM / P25 / DMR voice
    IsmBurst,     // ISM / FSK / LoRa / OOK telemetry
    CwSpur,       // CW tone / birdie / LO spur
};

struct RfResult {
    RfClass cls = RfClass::Quiet;
    uint8_t conf = 0;   // 0..100%
};

RfResult    rf_classify_iq(const uint8_t *iq, size_t nbytes);
const char *rf_class_name(RfClass c);
const char *rf_class_short(RfClass c);

// ---------------- 2. Behavioral Tracker Scorer ----------------
struct TrackerInput {
    float seen_min;
    float moved_min;
    float streak_pings;
    float rssi_dbm;
    float rssi_std;
    float adv_interval_ms;
    bool  known_tracker_type;
    bool  away_or_beacon;
    float env_turnover;   // distinct other devices heard / active devices
};

// Returns 0..100 (% likelihood this device is travelling with you).
uint8_t tracker_follow_score(const TrackerInput &in);

// ---------------- 3. Sweep Radar Denoiser & Confidence ----------------
struct SweepResult {
    bool    valid = false;
    float   bearing_deg = 0.0f;    // stabilized 0..360 deg (same frame as s_heading)
    uint8_t conf = 0;              // 0..100%
    float   cone_half_deg = 45.0f; // +/- angular uncertainty cone
    bool    multipath = false;     // true when strong reflection / poor cardioid fit
    float   r2 = 0.0f;
};

SweepResult sweep_analyze(const float bins[36], const bool set[36]);
const char *distance_band(float rssi_dbm);

// ---------------- 4. Unknown BLE Device Fingerprinter ----------------
enum class BleGuess : uint8_t {
    None = 0,
    PhoneLaptop,
    AudioEarbuds,
    Wearable,
    SmartHomeIoT,
    BeaconTracker,
    VehicleOBD,
};

struct BleAdFeatures {
    uint8_t  ad_type_mask;   // bit0=Flags,1=UUID16,2=UUID128,3=Name,4=TxPow,5=SvcData,6=Appear,7=Mfg
    uint8_t  addr_type;      // 0=public, 1=random
    uint8_t  addr_msb;       // addr[5] (top 2 bits: 11=static, 01=RPA, 00=NRPA)
    uint8_t  ad_len;
    uint8_t  mfg_len;
    int8_t   tx_power;       // 127 if absent
    float    adv_interval_ms;
    float    entropy;        // 0..5 bits/byte
    bool     le_only_flag;   // BLE Flags bit 0x04 (BR/EDR Not Supported)
};

struct BleGuessResult {
    BleGuess guess = BleGuess::None;
    uint8_t  conf = 0;       // 0..100%
};

BleGuessResult ble_classify_unknown(const BleAdFeatures &f);
const char    *ble_guess_name(BleGuess g);

// Compact 32-bit behavioral fingerprint for rotating-MAC continuity hints.
uint32_t ble_behavioral_sig(const BleAdFeatures &f, uint16_t company);

// Byte-level Shannon entropy (bits/byte, 0..5+) for raw BLE advertisement payload.
float payload_entropy(const uint8_t *data, size_t len);

} // namespace signal_ai
