#include "signal_ai.h"
#include "signal_ai_weights.h"

#include <algorithm>
#include <math.h>
#include <string.h>

namespace signal_ai {
namespace {

using namespace signal_ai_weights;

// Generic pure-integer SVD-factorized MLP forward pass:
//   x_q[d] = clamp(round((x[d] - mean[d]) * inv_std[d] * 64), -512, 512)
//   z1[r]  = (sum_d x_q[d] * U1[d][r]) >> 7
//   h[j]   = max(0, (sum_r z1[r] * V1[r][j]) + B1[j]) >> SH1
//   out[c] = ((sum_j h[j] * W2[j][c]) + B2[c]) * INV_OUT_SCALE
template <int D, int R, int H, int O, int SH1>
void run_svd_mlp(const float x[D],
                 const float mean[D], const float inv_std[D],
                 const int8_t U1[D][R], const int8_t V1[R][H], const int16_t B1[H],
                 const int8_t W2[H][O], const int16_t B2[O],
                 float inv_out_scale, float out[O]) {
    int32_t xq[D];
    for (int d = 0; d < D; ++d) {
        float v = (x[d] - mean[d]) * inv_std[d] * 64.0f;
        if (v > 512.0f) v = 512.0f;
        else if (v < -512.0f) v = -512.0f;
        xq[d] = (int32_t)lrintf(v);
    }

    int32_t z1[R];
    for (int r = 0; r < R; ++r) {
        int32_t acc = 0;
        for (int d = 0; d < D; ++d) acc += xq[d] * (int32_t)U1[d][r];
        z1[r] = acc >> 7;
    }

    int32_t h[H];
    for (int j = 0; j < H; ++j) {
        int32_t acc = (int32_t)B1[j];
        for (int r = 0; r < R; ++r) acc += z1[r] * (int32_t)V1[r][j];
        h[j] = acc > 0 ? (acc >> SH1) : 0;
    }

    for (int c = 0; c < O; ++c) {
        int32_t acc = (int32_t)B2[c];
        for (int j = 0; j < H; ++j) acc += h[j] * (int32_t)W2[j][c];
        out[c] = (float)acc * inv_out_scale;
    }
}

void softmax_arg(const float *logits, int n, int &best_idx, uint8_t &conf_pct) {
    float mx = logits[0];
    best_idx = 0;
    for (int i = 1; i < n; ++i) {
        if (logits[i] > mx) { mx = logits[i]; best_idx = i; }
    }
    float sum = 0.0f;
    for (int i = 0; i < n; ++i) sum += expf(std::max(-20.0f, logits[i] - mx));
    float p = 1.0f / std::max(sum, 1e-6f);
    conf_pct = (uint8_t)std::clamp((int)lrintf(p * 100.0f), 0, 100);
}

// Fast 64-point in-place radix-2 Cooley-Tukey FFT (no heap allocation).
void fft64(float re[64], float im[64]) {
    for (int i = 1, j = 0; i < 64; ++i) {
        int bit = 32;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) {
            std::swap(re[i], re[j]);
            std::swap(im[i], im[j]);
        }
    }
    for (int len = 2; len <= 64; len <<= 1) {
        float ang = -2.0f * (float)M_PI / (float)len;
        float wlen_r = cosf(ang), wlen_i = sinf(ang);
        int half = len >> 1;
        for (int i = 0; i < 64; i += len) {
            float wr = 1.0f, wi = 0.0f;
            for (int j = 0; j < half; ++j) {
                int u = i + j, v = u + half;
                float vr = re[v] * wr - im[v] * wi;
                float vi = re[v] * wi + im[v] * wr;
                re[v] = re[u] - vr;
                im[v] = im[u] - vi;
                re[u] += vr;
                im[u] += vi;
                float nwr = wr * wlen_r - wi * wlen_i;
                wi = wr * wlen_i + wi * wlen_r;
                wr = nwr;
            }
        }
    }
}

// Solve small 5x5 symmetric positive-definite linear system via Gaussian elimination with pivoting.
bool solve5x5(float A[5][5], float b[5], float x[5]) {
    float M[5][6];
    for (int i = 0; i < 5; ++i) {
        for (int j = 0; j < 5; ++j) M[i][j] = A[i][j];
        M[i][5] = b[i];
    }
    for (int col = 0; col < 5; ++col) {
        int piv = col;
        float best = fabsf(M[col][col]);
        for (int r = col + 1; r < 5; ++r) {
            float v = fabsf(M[r][col]);
            if (v > best) { best = v; piv = r; }
        }
        if (best < 1e-8f) return false;
        if (piv != col) {
            for (int j = col; j < 6; ++j) std::swap(M[col][j], M[piv][j]);
        }
        float inv = 1.0f / M[col][col];
        for (int j = col; j < 6; ++j) M[col][j] *= inv;
        for (int r = 0; r < 5; ++r) {
            if (r == col) continue;
            float f = M[r][col];
            for (int j = col; j < 6; ++j) M[r][j] -= f * M[col][j];
        }
    }
    for (int i = 0; i < 5; ++i) x[i] = M[i][5];
    return true;
}

} // namespace

// ---------------- 1. RTL-SDR RF Burst Classifier ----------------
RfResult rf_classify_iq(const uint8_t *iq, size_t nbytes) {
    RfResult res{};
    constexpr size_t kBlkPairs = 256;
    constexpr size_t kBlkBytes = kBlkPairs * 2;
    if (!iq || nbytes < kBlkBytes) return res;

    // Sample up to 32 blocks evenly across the buffer (covers full 16 ms window cleanly)
    size_t total_blks = nbytes / kBlkBytes;
    size_t nblk = std::min<size_t>(total_blks, 32);
    size_t stride = total_blks / nblk;
    float blk_pw[32];
    size_t best_b = 0;
    float p_max = 0.0f;

    for (size_t b = 0; b < nblk; ++b) {
        const uint8_t *p = iq + (b * stride) * kBlkBytes;
        int32_t si = 0, sq = 0;
        uint32_t ss = 0;
        for (size_t k = 0; k < kBlkBytes; k += 2) {
            int iv = p[k], qv = p[k + 1];
            si += iv; sq += qv;
            ss += (uint32_t)(iv * iv + qv * qv);
        }
        float mi = si / (float)kBlkPairs, mq = sq / (float)kBlkPairs;
        float pw = ss / (float)kBlkPairs - mi * mi - mq * mq;
        if (pw < 1e-6f) pw = 1e-6f;
        blk_pw[b] = pw;
        if (pw > p_max) { p_max = pw; best_b = b; }
    }

    float sorted_pw[32];
    memcpy(sorted_pw, blk_pw, nblk * sizeof(float));
    std::sort(sorted_pw, sorted_pw + nblk);
    float p_min = sorted_pw[std::min(nblk - 1, (nblk * 15) / 100)] + 1e-6f;
    float snr_db = 10.0f * log10f((p_max + 1e-6f) / p_min);
    int hot_cnt = 0;
    for (size_t b = 0; b < nblk; ++b) if (blk_pw[b] > p_min * 4.0f) ++hot_cnt;
    float duty = (float)hot_cnt / (float)nblk;

    // Center the loudest 256-sample block
    const uint8_t *bp = iq + (best_b * stride) * kBlkBytes;
    float xr[kBlkPairs], xi[kBlkPairs];
    float si = 0.0f, sq = 0.0f;
    for (size_t k = 0; k < kBlkPairs; ++k) { si += bp[2 * k]; sq += bp[2 * k + 1]; }
    float mi = si / (float)kBlkPairs, mq = sq / (float)kBlkPairs;

    float p_inst[kBlkPairs], env_sum = 0.0f, env_sq_sum = 0.0f, p_mean = 0.0f;
    for (size_t k = 0; k < kBlkPairs; ++k) {
        xr[k] = bp[2 * k] - mi;
        xi[k] = bp[2 * k + 1] - mq;
        float p2 = xr[k] * xr[k] + xi[k] * xi[k] + 1e-6f;
        float e = sqrtf(p2);
        p_inst[k] = p2;
        p_mean += p2;
        env_sum += e;
        env_sq_sum += p2;
    }
    p_mean = p_mean / (float)kBlkPairs + 1e-6f;
    float env_mean = env_sum / (float)kBlkPairs + 1e-6f;
    float env_var = std::max(0.0f, env_sq_sum / (float)kBlkPairs - env_mean * env_mean);
    float env_mod = sqrtf(env_var) / env_mean;

    float kurt = 0.0f;
    for (size_t k = 0; k < kBlkPairs; ++k) {
        float r = p_inst[k] / p_mean;
        kurt += r * r;
    }
    kurt /= (float)kBlkPairs;

    std::sort(p_inst, p_inst + kBlkPairs);
    float p98 = p_inst[(kBlkPairs * 98) / 100];
    float papr_db = 10.0f * log10f(p98 / p_mean + 1e-6f);

    // Instantaneous phase derivative stats
    float dphi[kBlkPairs - 1];
    float dmean = 0.0f;
    for (size_t k = 0; k + 1 < kBlkPairs; ++k) {
        float cr = xr[k + 1] * xr[k] + xi[k + 1] * xi[k];
        float ci = xi[k + 1] * xr[k] - xr[k + 1] * xi[k];
        dphi[k] = atan2f(ci, cr);
        dmean += dphi[k];
    }
    dmean /= (float)(kBlkPairs - 1);
    float dvar = 0.0f, d4 = 0.0f;
    for (size_t k = 0; k + 1 < kBlkPairs; ++k) {
        float d = dphi[k] - dmean;
        float d2 = d * d;
        dvar += d2;
        d4 += d2 * d2;
    }
    dvar /= (float)(kBlkPairs - 1);
    d4 /= (float)(kBlkPairs - 1);
    float if_std = sqrtf(std::max(0.0f, dvar));
    float if_kurt = d4 / ((dvar + 1e-6f) * (dvar + 1e-6f));

    // 4 x 64-pt Hann-windowed FFT power spectrum
    static float win64[64];
    static bool win_init = false;
    if (!win_init) {
        for (int i = 0; i < 64; ++i)
            win64[i] = 0.5f * (1.0f - cosf(2.0f * (float)M_PI * i / 63.0f));
        win_init = true;
    }
    float spec[64] = {0};
    for (int f = 0; f < 4; ++f) {
        float fr[64], fi[64];
        for (int i = 0; i < 64; ++i) {
            fr[i] = xr[f * 64 + i] * win64[i];
            fi[i] = xi[f * 64 + i] * win64[i];
        }
        fft64(fr, fi);
        for (int i = 0; i < 64; ++i) spec[i] += fr[i] * fr[i] + fi[i] * fi[i];
    }
    float s_mean = 0.0f, s_max = 0.0f, log_sum = 0.0f;
    for (int i = 0; i < 64; ++i) {
        spec[i] = spec[i] * 0.25f + 1e-6f;
        s_mean += spec[i];
        if (spec[i] > s_max) s_max = spec[i];
        log_sum += logf(spec[i]);
    }
    s_mean /= 64.0f;
    float spec_flat = expf(log_sum / 64.0f) / s_mean;
    int occ_cnt = 0;
    for (int i = 0; i < 64; ++i) if (spec[i] > s_max * 0.063f) ++occ_cnt;
    float occ_bw = (float)occ_cnt / 64.0f;

    float s_sorted[64];
    memcpy(s_sorted, spec, sizeof spec);
    std::sort(s_sorted, s_sorted + 64);
    float s_med = 0.5f * (s_sorted[31] + s_sorted[32]);
    float p2med_db = 10.0f * log10f(s_max / s_med + 1e-6f);
    float crest = log1pf(s_max / s_mean);
    float q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;
    for (int i = 16; i < 32; ++i) q1 += s_sorted[i];
    for (int i = 32; i < 48; ++i) q2 += s_sorted[i];
    for (int i = 48; i < 64; ++i) q3 += s_sorted[i];
    q1 = q1 / 16.0f + 1e-6f;
    q2 = q2 / 16.0f + 1e-6f;
    q3 = q3 / 16.0f + 1e-6f;
    float shoulder_diff = 10.0f * log10f(q3 / q1) - 10.0f * log10f(q2 / q1);

    float feat[RF_D] = {
        snr_db, duty, papr_db, kurt, env_mod,
        if_std, if_kurt, spec_flat, occ_bw, p2med_db, crest, shoulder_diff
    };
    float logits[RF_O];
    run_svd_mlp<RF_D, RF_R, RF_H, RF_O, RF_SH1>(
        feat, RF_MEAN, RF_INV_STD, RF_U1, RF_V1, RF_B1, RF_W2, RF_B2, RF_INV_OUT_SCALE, logits);
    int best = 0;
    softmax_arg(logits, RF_O, best, res.conf);
    res.cls = (RfClass)best;
    return res;
}

const char *rf_class_name(RfClass c) {
    switch (c) {
    case RfClass::Cellular: return "LTE/5G phone burst";
    case RfClass::NarrowFM: return "Narrowband FM / voice";
    case RfClass::IsmBurst: return "ISM / FSK / LoRa burst";
    case RfClass::CwSpur:   return "CW tone / spur";
    default:                return "Background noise";
    }
}

const char *rf_class_short(RfClass c) {
    switch (c) {
    case RfClass::Cellular: return "LTE/5G";
    case RfClass::NarrowFM: return "FM/voice";
    case RfClass::IsmBurst: return "ISM/FSK";
    case RfClass::CwSpur:   return "CW/spur";
    default:                return "quiet";
    }
}

// ---------------- 2. Behavioral Tracker Scorer ----------------
uint8_t tracker_follow_score(const TrackerInput &in) {
    float feat[TRK_D] = {
        log1pf(std::max(0.0f, in.seen_min)),
        log1pf(std::max(0.0f, in.moved_min)),
        in.moved_min / (in.seen_min + 0.1f),
        log1pf(std::max(0.0f, in.streak_pings)),
        std::clamp((in.rssi_dbm + 100.0f) / 70.0f, 0.0f, 1.0f),
        std::clamp(in.rssi_std / 20.0f, 0.0f, 1.5f),
        log1pf(std::max(0.0f, in.adv_interval_ms) / 100.0f),
        in.known_tracker_type ? 1.0f : 0.0f,
        in.away_or_beacon ? 1.0f : 0.0f,
        std::clamp(in.env_turnover, 0.0f, 3.0f),
    };
    float out[TRK_O];
    run_svd_mlp<TRK_D, TRK_R, TRK_H, TRK_O, TRK_SH1>(
        feat, TRK_MEAN, TRK_INV_STD, TRK_U1, TRK_V1, TRK_B1, TRK_W2, TRK_B2, TRK_INV_OUT_SCALE, out);
    float z = std::clamp(out[0], -20.0f, 20.0f);
    float p = 1.0f / (1.0f + expf(-z));
    return (uint8_t)std::clamp((int)lrintf(p * 100.0f), 0, 100);
}

// ---------------- 3. Sweep Radar Denoiser & Confidence ----------------
SweepResult sweep_analyze(const float bins[36], const bool set[36]) {
    SweepResult res{};
    int n = 0;
    float y[36], c1[36], s1[36], c2[36], s2[36];
    float lo = 1e9f, hi = -1e9f;
    int raw_best = 0;

    for (int i = 0; i < 36; ++i) {
        if (!set[i]) continue;
        float th = (i * 10.0f + 5.0f) * (float)M_PI / 180.0f;
        y[n] = bins[i];
        c1[n] = cosf(th); s1[n] = sinf(th);
        c2[n] = cosf(2.0f * th); s2[n] = sinf(2.0f * th);
        if (bins[i] > hi) { hi = bins[i]; raw_best = i; }
        if (bins[i] < lo) lo = bins[i];
        ++n;
    }
    if (n < 6) return res;

    // 4-iteration IRLS Huber 2-harmonic fit: r(th) = b0 + b1*cos + b2*sin + b3*cos2 + b4*sin2
    float w[36];
    for (int i = 0; i < n; ++i) w[i] = 1.0f;
    float beta[5] = {0};
    const float reg[5] = {1e-4f, 1e-3f, 1e-3f, 0.15f, 0.15f};

    for (int it = 0; it < 4; ++it) {
        float A[5][5] = {{0}};
        float rhs[5] = {0};
        for (int i = 0; i < n; ++i) {
            float row[5] = {1.0f, c1[i], s1[i], c2[i], s2[i]};
            float wi = w[i];
            for (int r = 0; r < 5; ++r) {
                rhs[r] += wi * row[r] * y[i];
                for (int c = r; c < 5; ++c) A[r][c] += wi * row[r] * row[c];
            }
        }
        for (int r = 0; r < 5; ++r) {
            A[r][r] += reg[r];
            for (int c = 0; c < r; ++c) A[r][c] = A[c][r];
        }
        if (!solve5x5(A, rhs, beta)) return res;
        for (int i = 0; i < n; ++i) {
            float pred = beta[0] + beta[1] * c1[i] + beta[2] * s1[i] + beta[3] * c2[i] + beta[4] * s2[i];
            float ad = fabsf(y[i] - pred);
            w[i] = ad <= 3.0f ? 1.0f : (3.0f / (ad + 1e-6f));
        }
    }

    float a1 = hypotf(beta[1], beta[2]);
    float a2 = hypotf(beta[3], beta[4]);
    float bearing = fmodf(atan2f(beta[2], beta[1]) * (180.0f / (float)M_PI) + 360.0f, 360.0f);

    float wsum = 0.0f, ysum = 0.0f;
    for (int i = 0; i < n; ++i) { wsum += w[i]; ysum += w[i] * y[i]; }
    float ym = ysum / std::max(wsum, 1e-6f);

    float ss_res = 0.0f, ss_tot = 1e-6f, abs_res[36];
    int out_cnt = 0;
    for (int i = 0; i < n; ++i) {
        float pred = beta[0] + beta[1] * c1[i] + beta[2] * s1[i] + beta[3] * c2[i] + beta[4] * s2[i];
        float r = y[i] - pred;
        ss_res += w[i] * r * r;
        ss_tot += w[i] * (y[i] - ym) * (y[i] - ym);
        abs_res[i] = fabsf(r);
        if (abs_res[i] > 4.5f) ++out_cnt;
    }
    float r2 = std::clamp(1.0f - ss_res / ss_tot, 0.0f, 1.0f);
    std::sort(abs_res, abs_res + n);
    float mad = abs_res[n / 2];
    float out_frac = (float)out_cnt / (float)n;
    float raw_ang = raw_best * 10.0f + 5.0f;
    float sep = fabsf(fmodf(bearing - raw_ang + 540.0f, 360.0f) - 180.0f);

    float feat[SWP_D] = {
        (float)n / 36.0f,
        std::clamp(a1 / 15.0f, 0.0f, 2.0f),
        std::clamp(a2 / (a1 + 1.0f), 0.0f, 2.0f),
        r2,
        std::clamp(mad / 10.0f, 0.0f, 2.0f),
        out_frac,
        std::clamp((hi - lo) / 25.0f, 0.0f, 2.0f),
        sep / 180.0f,
    };
    float out[SWP_O];
    run_svd_mlp<SWP_D, SWP_R, SWP_H, SWP_O, SWP_SH1>(
        feat, SWP_MEAN, SWP_INV_STD, SWP_U1, SWP_V1, SWP_B1, SWP_W2, SWP_B2, SWP_INV_OUT_SCALE, out);

    res.valid = true;
    res.bearing_deg = bearing;
    res.conf = (uint8_t)std::clamp((int)lrintf(out[0] * 100.0f), 0, 100);
    res.cone_half_deg = std::clamp(out[1] * 75.0f, 12.0f, 75.0f);
    res.r2 = r2;
    res.multipath = (res.conf < 45 || out_frac > 0.20f || (a2 > a1 * 0.85f && n >= 12));
    return res;
}

const char *distance_band(float rssi_dbm) {
    if (rssi_dbm >= -48.0f) return "< 1 m";
    if (rssi_dbm >= -62.0f) return "1 - 3 m";
    if (rssi_dbm >= -76.0f) return "3 - 10 m";
    return "> 10 m";
}

// ---------------- 4. Unknown BLE Device Fingerprinter ----------------
float payload_entropy(const uint8_t *data, size_t len) {
    if (!data || len == 0) return 0.0f;
    uint8_t cnt[256] = {0};
    for (size_t i = 0; i < len; ++i) ++cnt[data[i]];
    float inv = 1.0f / (float)len;
    float ent = 0.0f;
    for (int i = 0; i < 256; ++i) {
        if (!cnt[i]) continue;
        float p = cnt[i] * inv;
        ent -= p * log2f(p);
    }
    return ent;
}

BleGuessResult ble_classify_unknown(const BleAdFeatures &f) {
    BleGuessResult res{};
    bool is_rpa = (f.addr_type == 1 && (f.addr_msb & 0xC0) == 0x40);
    bool is_stable = (f.addr_type != 1 || (f.addr_msb & 0xC0) == 0xC0);
    float tx_norm = (f.tx_power == 127) ? 0.5f : std::clamp(((float)f.tx_power + 20.0f) / 30.0f, 0.0f, 1.2f);
    float adv_ms = f.adv_interval_ms > 5.0f ? f.adv_interval_ms : 500.0f;

    float feat[BLE_D] = {
        (f.ad_type_mask & 0x01) ? 1.0f : 0.0f,
        (f.ad_type_mask & 0x02) ? 1.0f : 0.0f,
        (f.ad_type_mask & 0x04) ? 1.0f : 0.0f,
        (f.ad_type_mask & 0x08) ? 1.0f : 0.0f,
        (f.ad_type_mask & 0x10) ? 1.0f : 0.0f,
        (f.ad_type_mask & 0x20) ? 1.0f : 0.0f,
        (f.ad_type_mask & 0x40) ? 1.0f : 0.0f,
        (f.ad_type_mask & 0x80) ? 1.0f : 0.0f,
        is_rpa ? 1.0f : 0.0f,
        is_stable ? 1.0f : 0.0f,
        std::clamp((float)f.ad_len / 31.0f, 0.0f, 1.0f),
        std::clamp((float)f.mfg_len / 27.0f, 0.0f, 1.0f),
        tx_norm,
        log1pf(adv_ms / 100.0f),
        std::clamp(f.entropy / 5.0f, 0.0f, 1.0f),
        f.le_only_flag ? 1.0f : 0.0f,
    };
    float logits[BLE_O];
    run_svd_mlp<BLE_D, BLE_R, BLE_H, BLE_O, BLE_SH1>(
        feat, BLE_MEAN, BLE_INV_STD, BLE_U1, BLE_V1, BLE_B1, BLE_W2, BLE_B2, BLE_INV_OUT_SCALE, logits);
    int best = 0;
    softmax_arg(logits, BLE_O, best, res.conf);
    res.guess = (BleGuess)(best + 1);
    return res;
}

const char *ble_guess_name(BleGuess g) {
    switch (g) {
    case BleGuess::PhoneLaptop:   return "Phone / laptop";
    case BleGuess::AudioEarbuds:  return "Audio / earbuds";
    case BleGuess::Wearable:      return "Wearable / watch";
    case BleGuess::SmartHomeIoT:  return "Smart home / IoT";
    case BleGuess::BeaconTracker: return "Beacon / tracker";
    case BleGuess::VehicleOBD:    return "Vehicle / OBD";
    default:                      return "Unnamed device";
    }
}

uint32_t ble_behavioral_sig(const BleAdFeatures &f, uint16_t company) {
    // Stable passive advertisement fingerprint (ignores rotating MAC address).
    // Only non-zero when there is enough distinct structure (company or specific AD mix).
    if (company == 0xFFFF && f.ad_len < 10) return 0;
    uint32_t h = 2166136261u;
    auto mix = [&](uint32_t v) { h ^= v; h *= 16777619u; };
    mix(company);
    mix(f.ad_type_mask);
    mix(f.ad_len / 3);
    mix(f.mfg_len / 3);
    mix((uint32_t)(f.tx_power == 127 ? 99 : f.tx_power));
    mix(f.le_only_flag ? 1u : 0u);
    return h ? h : 1u;
}

} // namespace signal_ai
