/*
 * ==============================================================================
 * NIHILO-1 / VESPER TVC v6.2 — One-Stop Dual-Core ESP32-S3 Flight Computer
 * ==============================================================================
 * Architecture:
 *   - Shared C++17 GNC Core (src/core/): IDENTICAL code runs on ESP32-S3 Core 1
 *     AND inside the Python 6-DOF SIL simulator (zero sim-to-firmware drift!).
 *   - Core 1 (Priority 5, 200 Hz deterministic): Sensor poll / Serial HIL ->
 *     3-state Z KF + 2D XY KF -> Torque-Normalized PID/LQR -> VESPER v6.2 IK ->
 *     333 Hz HV Servos & Pyro MOSFETs -> Lock-Free SPSC Ring Buffer.
 *   - Core 0 (Priority 1, non-blocking): SD/LittleFS black-box drain, 10 Hz
 *     ground telemetry, and bench-only Wi-Fi Soft-AP PID tuner (auto-killed
 *     the instant ARM switch is flipped or vehicle leaves ground!).
 *
 * MODES:
 *   Set NIHILO_ENABLE_HIL_SERIAL to 1 to fly this ESP32-S3 live against
 *   `py sim/flight_sim/run_sim.py --hil COMx` over USB-CDC (921600 baud).
 *   Set NIHILO_ENABLE_HIL_SERIAL to 0 for physical bench/flight hardware.
 * ==============================================================================
 */

#include <Arduino.h>
#include <ESP32Servo.h>
#include <esp_task_wdt.h>

#include "src/core/flight_computer.hpp"
#include "src/hal/sitl_protocol.hpp"
#include "src/services/blackbox_logger.hpp"
#include "src/services/wifi_bench_tuner.hpp"

// Set to 1 for live USB-Serial Hardware-in-the-Loop (HIL) with Python 6-DOF sim!
#define NIHILO_ENABLE_HIL_SERIAL   0
// Set to 1 to enable bench-only Soft-AP Wi-Fi PID tuner (auto-disabled when ARMED!)
#define NIHILO_ENABLE_WIFI_BENCH   1

// ==============================================================================
// 1. ESP32-S3 HARDWARE PIN MAP
// ==============================================================================
constexpr int PIN_TVC_PITCH_FIXED = 4;
constexpr int PIN_TVC_YAW_FIXED   = 5;
constexpr int PIN_THROTTLE_JAW1   = 6;
constexpr int PIN_THROTTLE_JAW2   = 7;
constexpr int PIN_FLAP_PX         = 15;
constexpr int PIN_FLAP_PY         = 16;
constexpr int PIN_FLAP_NX         = 17;
constexpr int PIN_FLAP_NY         = 18;
constexpr int PIN_PYRO_STAGE      = 21;
constexpr int PIN_PYRO_M2_IGN     = 38;
constexpr int PIN_LEG_DEPLOY      = 39;
constexpr int PIN_LEG_SWITCH      = 40;
constexpr int PIN_ARM_SWITCH      = 41;
constexpr int PIN_BUZZER_BEACON   = 42;
constexpr int PIN_SD_CS           = 10;
constexpr int PIN_VBAT_ADC        = 1;

// ==============================================================================
// 2. GLOBALS & INTER-CORE SHARED STATE
// ==============================================================================
static nihilo::FlightComputer    g_fc;
static nihilo::LockFreeLogQueue  g_log_q;
static nihilo::DualMediaBlackBox g_blackbox;
static nihilo::WifiBenchTuner    g_wifi_tuner;
static nihilo::HilSerialCodec    g_hil_codec;

static Servo srvTvcPitch, srvTvcYaw, srvJaw1, srvJaw2;
static Servo srvFlapPX, srvFlapPY, srvFlapNX, srvFlapNY;

static volatile uint8_t g_shared_mode = nihilo::MODE_PAD_CALIBRATION;
static volatile uint8_t g_shared_arm  = 0;
static volatile bool    g_log_closed  = false;

// ==============================================================================
// 3. HARDWARE DRIVER HOOKS (BIND SPI/I2C/UART SENSORS HERE FOR FLIGHT BUILD)
// ==============================================================================
static nihilo::RawSensorFrame read_hardware_sensors(float t_s, uint32_t tick) {
    nihilo::RawSensorFrame r{};
    r.t_s = t_s;
    // TODO(hardware bring-up): Bind ICM-42688-P (SPI DMA 200 Hz), BMP390 (50 Hz),
    // u-blox ZED-F9P (UART 10 Hz), and TFmini-Plus (UART 100 Hz) here.
    r.accel_b[2]    = nihilo::kG0;
    r.baro_pa       = 101325.0f;
    r.baro_new      = (tick % 4 == 0) ? 1 : 0;   // 50 Hz
    r.gps_new       = (tick % 20 == 0) ? 1 : 0;  // 10 Hz
    r.lidar_slant_m = -1.0f;
    r.lidar_new     = (tick % 2 == 0) ? 1 : 0;   // 100 Hz
    r.leg_touch     = (digitalRead(PIN_LEG_SWITCH) == LOW) ? 1 : 0;
    r.arm_switch    = (digitalRead(PIN_ARM_SWITCH) == LOW) ? 1 : 0;
    r.vbat_v        = (analogRead(PIN_VBAT_ADC) / 4095.0f) * 3.3f * 4.0f;
    return r;
}

static void apply_hardware_actuators(const nihilo::ActuatorCmd& cmd) {
    srvTvcPitch.writeMicroseconds(cmd.pwm_tvc_pitch_us);
    srvTvcYaw.writeMicroseconds(cmd.pwm_tvc_yaw_us);
    srvJaw1.writeMicroseconds(cmd.pwm_jaw1_us);
    srvJaw2.writeMicroseconds(cmd.pwm_jaw2_us);
    srvFlapPX.writeMicroseconds(cmd.pwm_flap_px_us);
    srvFlapPY.writeMicroseconds(cmd.pwm_flap_py_us);
    srvFlapNX.writeMicroseconds(cmd.pwm_flap_nx_us);
    srvFlapNY.writeMicroseconds(cmd.pwm_flap_ny_us);

#if !NIHILO_ENABLE_HIL_SERIAL
    // Hardware pyros ONLY driven in real flight mode (hard-locked LOW during HIL!)
    digitalWrite(PIN_PYRO_STAGE,  cmd.fire_stage_pyro ? HIGH : LOW);
    digitalWrite(PIN_PYRO_M2_IGN, cmd.fire_m2_igniter ? HIGH : LOW);
    digitalWrite(PIN_LEG_DEPLOY,  cmd.deploy_legs     ? HIGH : LOW);
    digitalWrite(PIN_BUZZER_BEACON, cmd.recovery_beacon ? HIGH : LOW);
#endif
}

// ==============================================================================
// 4. CORE 1 TASK — HARD REAL-TIME 200 Hz GNC LOOP (ZERO BLOCKING CALLS!)
// ==============================================================================
static void task_gnc_core1(void* /*arg*/) {
    esp_task_wdt_add(nullptr);
    uint32_t tick = 0;
    uint32_t last_us = micros();
    constexpr uint32_t kPeriodUs = 5000UL; // 200 Hz deterministic

#if NIHILO_ENABLE_HIL_SERIAL
    uint8_t tx_buf[nihilo::HilSerialCodec::kMaxFrame];
    while (true) {
        esp_task_wdt_reset();
        while (Serial.available() > 0) {
            nihilo::RawSensorFrame raw{};
            float dt = 0.005f;
            if (g_hil_codec.feed_byte(static_cast<uint8_t>(Serial.read()), raw, dt)) {
                nihilo::ActuatorCmd cmd = g_fc.step(raw, dt);
                apply_hardware_actuators(cmd);
                size_t n = g_hil_codec.encode_reply(cmd, g_fc.nav_state(), tx_buf);
                Serial.write(tx_buf, n);
                g_shared_mode = cmd.mode;
                g_shared_arm  = raw.arm_switch;
            }
        }
        vTaskDelay(1);
    }
#else
    while (true) {
        esp_task_wdt_reset();
        uint32_t now_us = micros();
        if (static_cast<uint32_t>(now_us - last_us) >= kPeriodUs) {
            last_us += kPeriodUs;
            nihilo::RawSensorFrame raw = read_hardware_sensors(now_us * 1e-6f, tick);
            nihilo::ActuatorCmd cmd = g_fc.step(raw, 0.005f);
            apply_hardware_actuators(cmd);

            g_shared_mode = cmd.mode;
            g_shared_arm  = raw.arm_switch;

            // Push to lock-free Core 0 logger @ 50 Hz (every 4th tick) or on any event
            if ((tick % 4u == 0u) || (cmd.event_code != nihilo::EVT_NONE)) {
                const nihilo::NavState& ns = g_fc.nav_state();
                nihilo::BlackBoxRecord rec{};
                rec.magic         = 0x4E494832UL;
                rec.time_ms       = static_cast<uint32_t>(raw.t_s * 1000.0f);
                rec.mode          = cmd.mode;
                rec.event_code    = cmd.event_code;
                rec.flags         = (raw.leg_touch ? 1 : 0) | (ns.gps_healthy ? 2 : 0) |
                                    (ns.lidar_healthy ? 4 : 0) | (cmd.deploy_legs ? 8 : 0);
                rec.gps_sats      = raw.gps_sats;
                rec.fault_flags   = ns.fault_flags;
                memcpy(rec.pos, ns.pos_enu, sizeof(rec.pos));
                memcpy(rec.vel, ns.vel_enu, sizeof(rec.vel));
                rec.h_foot_agl    = ns.h_foot_agl_m;
                rec.baro_agl      = ns.baro_agl_m;
                memcpy(rec.q, ns.q_b2w, sizeof(rec.q));
                memcpy(rec.omega_f, ns.omega_f, sizeof(rec.omega_f));
                rec.tvc_p_deg     = cmd.tvc_pitch_deg;
                rec.tvc_y_deg     = cmd.tvc_yaw_deg;
                rec.horn1_deg     = cmd.horn1_delta_deg;
                rec.horn2_deg     = cmd.horn2_delta_deg;
                rec.heim_max_deg  = cmd.heim_max_deg;
                rec.thr_pct       = cmd.throttle_cmd * 100.0f;
                rec.bleed_est_pct = ns.bleed_est_pct;
                rec.flap_x        = cmd.flap_x_deg;
                rec.flap_y        = cmd.flap_y_deg;
                rec.flap_r        = cmd.flap_roll_deg;
                rec.vbat_v        = raw.vbat_v;
                g_log_q.push(rec);
            }
            tick++;
        } else {
            taskYIELD();
        }
    }
#endif
}

// ==============================================================================
// 5. CORE 0 TASK — BLACK-BOX LOGGER, TELEMETRY & BENCH-ONLY WI-FI TUNER
// ==============================================================================
static void task_services_core0(void* /*arg*/) {
    uint32_t last_telem_ms = millis();
    while (true) {
        g_blackbox.drain_from(g_log_q);

        uint8_t mode = g_shared_mode;
        bool armed   = (g_shared_arm != 0);

        if (mode == nihilo::MODE_LANDED_SAFE && !g_log_closed) {
            g_blackbox.close_safe();
            g_log_closed = true;
        }

#if NIHILO_ENABLE_WIFI_BENCH && !NIHILO_ENABLE_HIL_SERIAL
        g_wifi_tuner.poll(mode, armed);
#endif

#if !NIHILO_ENABLE_HIL_SERIAL
        uint32_t now_ms = millis();
        if (now_ms - last_telem_ms >= 100UL) {
            last_telem_ms = now_ms;
            const nihilo::NavState& ns = g_fc.nav_state();
            Serial.printf("[%s] E=%.1f N=%.1f AGL=%.2f Vz=%.2f Tilt=%.1f Pad=%.1fm Bld=%.1f%% Flt=0x%lX\n",
                          nihilo::mode_name(mode), ns.pos_enu[0], ns.pos_enu[1],
                          ns.h_foot_agl_m, ns.vz_landing_ms, ns.tilt_upright_deg,
                          ns.dist_to_pad_m, ns.bleed_est_pct, (unsigned long)ns.fault_flags);
        }
#endif
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void setup() {
    Serial.begin(NIHILO_ENABLE_HIL_SERIAL ? 921600 : 115200);

    pinMode(PIN_PYRO_STAGE, OUTPUT);    digitalWrite(PIN_PYRO_STAGE, LOW);
    pinMode(PIN_PYRO_M2_IGN, OUTPUT);   digitalWrite(PIN_PYRO_M2_IGN, LOW);
    pinMode(PIN_LEG_DEPLOY, OUTPUT);    digitalWrite(PIN_LEG_DEPLOY, LOW);
    pinMode(PIN_BUZZER_BEACON, OUTPUT); digitalWrite(PIN_BUZZER_BEACON, LOW);
    pinMode(PIN_LEG_SWITCH, INPUT_PULLUP);
    pinMode(PIN_ARM_SWITCH, INPUT_PULLUP);

    srvTvcPitch.setPeriodHertz(333); srvTvcPitch.attach(PIN_TVC_PITCH_FIXED, 950, 2050);
    srvTvcYaw.setPeriodHertz(333);   srvTvcYaw.attach(PIN_TVC_YAW_FIXED,     950, 2050);
    srvJaw1.setPeriodHertz(333);     srvJaw1.attach(PIN_THROTTLE_JAW1,       950, 2050);
    srvJaw2.setPeriodHertz(333);     srvJaw2.attach(PIN_THROTTLE_JAW2,       950, 2050);

    srvFlapPX.setPeriodHertz(200);   srvFlapPX.attach(PIN_FLAP_PX, 1000, 2000);
    srvFlapPY.setPeriodHertz(200);   srvFlapPY.attach(PIN_FLAP_PY, 1000, 2000);
    srvFlapNX.setPeriodHertz(200);   srvFlapNX.attach(PIN_FLAP_NX, 1000, 2000);
    srvFlapNY.setPeriodHertz(200);   srvFlapNY.attach(PIN_FLAP_NY, 1000, 2000);

    g_fc.init(nihilo::default_flight_params());
    g_blackbox.begin(PIN_SD_CS);

#if NIHILO_ENABLE_WIFI_BENCH && !NIHILO_ENABLE_HIL_SERIAL
    g_wifi_tuner.begin(&g_fc.params);
#endif

    // Pin hard real-time 200 Hz GNC to Core 1, non-blocking services to Core 0!
    xTaskCreatePinnedToCore(task_gnc_core1,      "GNC_200Hz", 8192, nullptr, 5, nullptr, 1);
    xTaskCreatePinnedToCore(task_services_core0, "Services",  6144, nullptr, 1, nullptr, 0);
}

void loop() {
    vTaskDelay(pdMS_TO_TICKS(1000)); // All work handled by pinned dual-core FreeRTOS tasks
}
