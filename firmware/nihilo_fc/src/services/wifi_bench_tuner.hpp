#pragma once
// ==============================================================================
// NIHILO-1 — Bench-Only ESP32-S3 Soft-AP Wi-Fi PID & Servo-Trim Tuner (Core 0)
// SAFETY INTERLOCK: Automatically shuts down Wi-Fi radio the instant the rocket
// leaves PAD_CAL / BENCH_TEST or the physical ARM switch is engaged!
// ==============================================================================

#ifdef ARDUINO
#include <WiFi.h>
#include <WebServer.h>
#include "../core/params.hpp"
#include "../core/types.hpp"

namespace nihilo {

class WifiBenchTuner {
public:
    bool active = false;

    void begin(FlightParams* params_ptr, const char* ssid = "NIHILO1_BENCH_TUNER", const char* pass = "vesperv62") {
        params_ = params_ptr;
        WiFi.mode(WIFI_AP);
        WiFi.softAP(ssid, pass);

        server_.on("/", HTTP_GET, [this]() { handle_root(); });
        server_.on("/set", HTTP_POST, [this]() { handle_set(); });
        server_.begin();
        active = true;
    }

    void shutdown_for_flight() {
        if (!active) return;
        server_.stop();
        WiFi.softAPdisconnect(true);
        WiFi.mode(WIFI_OFF);
        active = false;
    }

    void poll(uint8_t mode, bool arm_switch) {
        // Hard safety interlock: kill Wi-Fi immediately if armed or airborne!
        if (arm_switch || (mode != MODE_PAD_CALIBRATION && mode != MODE_BENCH_TEST)) {
            shutdown_for_flight();
            return;
        }
        if (active) {
            server_.handleClient();
        }
    }

private:
    WebServer server_{80};
    FlightParams* params_ = nullptr;

    void handle_root() {
        if (!params_) { server_.send(500, "text/plain", "No params"); return; }
        char html[1536];
        snprintf(html, sizeof(html),
            "<!DOCTYPE html><html><head><title>NIHILO-1 Bench Tuner</title>"
            "<meta name='viewport' content='width=device-width,initial-scale=1'>"
            "<style>body{font-family:sans-serif;background:#111;color:#eee;padding:16px}"
            "input{width:90px;margin:4px}button{padding:8px 16px;margin-top:8px}</style></head><body>"
            "<h2>NIHILO-1 / VESPER v6.2 Bench Tuner (Pyros Locked)</h2>"
            "<form action='/set' method='POST'>"
            "TVC Att Kp: <input name='kp' value='%.2f'><br>"
            "TVC Att Kd: <input name='kd' value='%.2f'><br>"
            "Gyro LPF Hz: <input name='lpf' value='%.1f'><br>"
            "Pitch Trim (us): <input name='tp' value='%.1f'><br>"
            "Yaw Trim (us): <input name='ty' value='%.1f'><br>"
            "<button type='submit'>Apply Live</button></form></body></html>",
            params_->tvc_kp_att, params_->tvc_kd_att, params_->gyro_lpf_hz,
            params_->v62_trim_p_us, params_->v62_trim_y_us);
        server_.send(200, "text/html", html);
    }

    void handle_set() {
        if (params_) {
            if (server_.hasArg("kp"))  params_->tvc_kp_att    = clampf(server_.arg("kp").toFloat(), 20.0f, 500.0f);
            if (server_.hasArg("kd"))  params_->tvc_kd_att    = clampf(server_.arg("kd").toFloat(), 5.0f, 200.0f);
            if (server_.hasArg("lpf")) params_->gyro_lpf_hz   = clampf(server_.arg("lpf").toFloat(), 15.0f, 85.0f);
            if (server_.hasArg("tp"))  params_->v62_trim_p_us = clampf(server_.arg("tp").toFloat(), -150.0f, 150.0f);
            if (server_.hasArg("ty"))  params_->v62_trim_y_us = clampf(server_.arg("ty").toFloat(), -150.0f, 150.0f);
        }
        server_.sendHeader("Location", "/");
        server_.send(303);
    }
};

} // namespace nihilo
#endif
