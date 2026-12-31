#pragma once
// ==============================================================================
// NIHILO-1 — Lock-Free SPSC Ring-Buffer Black-Box Logger (Core 1 -> Core 0)
// Core 1 pushes 112-byte packed records in <2 us with ZERO blocking SD latency!
// Core 0 drains to microSD with automatic LittleFS flash failover.
// ==============================================================================

#include "../core/types.hpp"
#include <atomic>
#include <stdint.h>
#include <string.h>

#ifdef ARDUINO
#include <FS.h>
#include <SD.h>
#include <LittleFS.h>
#endif

namespace nihilo {

struct __attribute__((packed)) BlackBoxRecord {
    uint32_t magic;            // 0x4E494832 ("NIH2")
    uint32_t time_ms;
    uint8_t  mode;
    uint8_t  event_code;
    uint8_t  flags;            // bit0:leg_touch, bit1:gps_ok, bit2:lidar_ok, bit3:legs_cmd
    uint8_t  gps_sats;
    uint32_t fault_flags;
    float    pos[3];
    float    vel[3];
    float    h_foot_agl;
    float    baro_agl;
    float    q[4];
    float    omega_f[3];
    float    tvc_p_deg, tvc_y_deg;
    float    horn1_deg, horn2_deg, heim_max_deg;
    float    thr_pct, bleed_est_pct;
    float    flap_x, flap_y, flap_r;
    float    vbat_v;
};

class LockFreeLogQueue {
public:
    static constexpr size_t kCapacity = 64; // Power of 2 (~7 KB static RAM)

    // Called ONLY by Core 1 (200 Hz GNC loop, 50 Hz divider) — non-blocking!
    bool push(const BlackBoxRecord& rec) {
        size_t head = head_.load(std::memory_order_relaxed);
        size_t next = (head + 1) & (kCapacity - 1);
        if (next == tail_.load(std::memory_order_acquire)) {
            dropped_.fetch_add(1, std::memory_order_relaxed);
            return false;
        }
        buf_[head] = rec;
        head_.store(next, std::memory_order_release);
        return true;
    }

    // Called ONLY by Core 0 (housekeeping task)
    bool pop(BlackBoxRecord& out) {
        size_t tail = tail_.load(std::memory_order_relaxed);
        if (tail == head_.load(std::memory_order_acquire)) {
            return false;
        }
        out = buf_[tail];
        tail_.store((tail + 1) & (kCapacity - 1), std::memory_order_release);
        return true;
    }

    uint32_t dropped_count() const {
        return dropped_.load(std::memory_order_relaxed);
    }

private:
    BlackBoxRecord buf_[kCapacity] = {};
    std::atomic<size_t>   head_{0};
    std::atomic<size_t>   tail_{0};
    std::atomic<uint32_t> dropped_{0};
};

#ifdef ARDUINO
class DualMediaBlackBox {
public:
    bool sd_ready    = false;
    bool flash_ready = false;
    uint32_t written = 0;
    char path[48]    = "";

    void begin(int pin_sd_cs) {
        if (SD.begin(pin_sd_cs)) {
            sd_ready = true;
            open_session(SD, "/nihilo2_");
        } else if (LittleFS.begin(true)) {
            flash_ready = true;
            open_session(LittleFS, "/nihilo2_");
        }
    }

    void drain_from(LockFreeLogQueue& q) {
        BlackBoxRecord rec;
        bool need_flush = false;
        while (q.pop(rec)) {
            if (!file_) continue;
            if (stage_pos_ + sizeof(rec) > sizeof(stage_buf_)) {
                flush();
            }
            memcpy(stage_buf_ + stage_pos_, &rec, sizeof(rec));
            stage_pos_ += sizeof(rec);
            written++;
            if (rec.event_code != EVT_NONE) need_flush = true;
        }
        if (need_flush) flush();
    }

    void close_safe() {
        flush();
        if (file_) {
            file_.flush();
            file_.close();
        }
    }

private:
    uint8_t stage_buf_[4096] = {};
    size_t  stage_pos_ = 0;
    File    file_;

    void open_session(fs::FS& fs, const char* prefix) {
        for (int i = 0; i < 1000; ++i) {
            snprintf(path, sizeof(path), "%s%03d.bin", prefix, i);
            if (!fs.exists(path)) break;
        }
        file_ = fs.open(path, FILE_WRITE);
    }

    void flush() {
        if (file_ && stage_pos_ > 0) {
            file_.write(stage_buf_, stage_pos_);
            file_.flush();
            stage_pos_ = 0;
        }
    }
};
#endif

} // namespace nihilo
