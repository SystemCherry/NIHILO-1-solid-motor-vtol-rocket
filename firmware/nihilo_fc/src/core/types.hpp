#pragma once
// ==============================================================================
// NIHILO-1 / VESPER TVC v6.2 — Core POD Types & Interfaces (Pure C++17)
// Shared identically between ESP32-S3 firmware, PC Native SIL DLL, and HIL!
// ==============================================================================

#include <stdint.h>
#include <stddef.h>

namespace nihilo {

struct Vec3 {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
};

struct Quat {
    float w = 1.0f;
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
};

// Complete Flight Mode FSM (10 flight modes + ABORT_SAFE + BENCH modes)
enum FlightMode : uint8_t {
    MODE_PAD_CALIBRATION      = 0,  // Zero gyro bias, lock pad origin & gravity tilt, BIT checks
    MODE_PAD_ARMED            = 1,  // Armed on launch rail; awaiting multi-sensor liftoff
    MODE_ASCENT_POWERED       = 2,  // N2000W burn: gentle roll damp only, TVC/pyros locked
    MODE_ASCENT_COAST         = 3,  // Coast to apogee; roll damp only
    MODE_APOGEE_STAGE_FLIP    = 4,  // Jettison fairing + spent N2000W; passive weathervane flip
    MODE_AERO_GLIDE_RETURN    = 5,  // Active 4-flap aero glide to home pad; TVC parked neutral
    MODE_HOVERSLAM_PID        = 6,  // K185W burn: VESPER v6.2 Heim TVC + coop flaps + throttle
    MODE_TERMINAL_HOVER_LQR   = 7,  // Pure VESPER v6.2 TVC + throttle LQR; flaps locked 0 deg
    MODE_BLEED_SHUTOFF_SETTLE = 8,  // Jaws 100% shut; bleed-vector upright, zero gimbal on touch
    MODE_LANDED_SAFE          = 9,  // Pyros hard-safed, neutral park, log flushed, recovery beacon
    MODE_ABORT_SAFE           = 10, // Fault/abort safe state: pyros inhibited, safe attitude/shutoff
    MODE_BENCH_TEST           = 11  // Bench servo sweep / Wi-Fi PID tune / static test (pyros LOCKED)
};

enum FlightEvent : uint8_t {
    EVT_NONE            = 0,
    EVT_PAD_LOCK        = 1,
    EVT_ARMED           = 2,
    EVT_LIFTOFF         = 3,
    EVT_M1_BURNOUT      = 4,
    EVT_APOGEE_STAGE    = 5,
    EVT_FLIP_COMPLETE   = 6,
    EVT_LEG_DEPLOY      = 7,
    EVT_M2_IGNITE       = 8,
    EVT_TERMINAL_HOVER  = 9,
    EVT_BLEED_SHUTOFF   = 10,
    EVT_TOUCHDOWN       = 11,
    EVT_LANDED_SAFE     = 12,
    EVT_GPS_DEGRADED    = 13,
    EVT_LIDAR_REJECTED  = 14,
    EVT_ABORT_TRIGGERED = 15
};

enum FaultBits : uint32_t {
    FAULT_NONE            = 0u,
    FAULT_IMU_NAN         = (1u << 0),
    FAULT_IMU_SATURATED   = (1u << 1),
    FAULT_BARO_INVALID    = (1u << 2),
    FAULT_GPS_TIMEOUT     = (1u << 3),
    FAULT_LIDAR_OUTLIER   = (1u << 4),
    FAULT_VBAT_LOW        = (1u << 5),
    FAULT_HEIM_LIMIT      = (1u << 6),
    FAULT_EST_DIVERGED    = (1u << 7)
};

inline const char* mode_name(uint8_t m) {
    static const char* const NAMES[] = {
        "PAD_CAL", "PAD_ARMED", "ASCENT_PWR", "ASCENT_COAST", "APOGEE_FLIP",
        "AERO_GLIDE", "HOVERSLAM", "TERM_HOVER", "BLEED_SHUTOFF", "LANDED_SAFE",
        "ABORT_SAFE", "BENCH_TEST"
    };
    return (m <= MODE_BENCH_TEST) ? NAMES[m] : "UNKNOWN";
}

// ==============================================================================
// C-ABI SAFE SENSOR INPUT PACKET (STRICT ISOLATION: NO WIND / NO TRUE BLEED!)
// ==============================================================================
struct RawSensorFrame {
    float    t_s;               // Monotonic mission/boot timestamp (s)
    float    accel_b[3];        // Body-frame IMU specific force (m/s^2)
    float    gyro_b[3];         // Body-frame IMU angular rate (rad/s)
    float    mag_b[3];          // Body-frame 3-axis magnetometer (normalized Earth field, BNO085/MMC5983)
    float    baro_pa;           // BMP390 static pressure (Pa)
    uint8_t  baro_new;          // 1 if fresh barometer sample this tick (50 Hz)
    uint8_t  gps_new;           // 1 if fresh RTK-GPS sample this tick (10-20 Hz)
    uint8_t  gps_valid;         // 1 if valid 3D/RTK fix
    uint8_t  gps_sats;          // Number of tracked satellites
    double   gps_lat_deg;       // WGS84 latitude (deg)
    double   gps_lon_deg;       // WGS84 longitude (deg)
    float    gps_alt_msl_m;     // WGS84 altitude MSL (m)
    float    gps_vel_enu[3];    // GPS ENU velocity (m/s)
    float    lidar_slant_m;     // Downward LiDAR slant range (<0 if out of range / invalid)
    uint8_t  lidar_new;         // 1 if fresh LiDAR sample this tick (100 Hz)
    uint8_t  leg_touch;         // 1 if touchdown switch OR-bus active
    uint8_t  arm_switch;        // 1 if physical arm interlock is ARMED
    uint8_t  bench_mode_req;    // 1 if bench test mode requested (ground only)
    float    vbat_v;            // HV servo battery bus voltage (V)
};

// ==============================================================================
// C-ABI SAFE ACTUATOR OUTPUT PACKET
// ==============================================================================
struct ActuatorCmd {
    uint8_t  mode;              // Active FlightMode
    uint8_t  event_code;        // FlightEvent fired on this tick (0 = none)
    uint8_t  fire_stage_pyro;   // 1 = drive apogee separation pyro MOSFET HIGH
    uint8_t  fire_m2_igniter;   // 1 = drive K185W igniter MOSFET HIGH
    uint8_t  deploy_legs;       // 1 = release 4x carbon landing legs (58 deg)
    uint8_t  recovery_beacon;   // 1 = pulse audio/RF recovery beacon
    uint8_t  reserved[2];

    // High-level physical surface commands
    float    tvc_pitch_deg;     // VESPER v6.2 Cardan gimbal pitch command (±8.0 deg)
    float    tvc_yaw_deg;       // VESPER v6.2 Cardan gimbal yaw command (±8.0 deg)
    float    throttle_cmd;      // Blunt 2-jaw throttle (0.0 = shut +58 deg, 1.0 = open -20 deg)
    float    flap_x_deg;        // Aero glide flap X-axis deflection (±35 deg)
    float    flap_y_deg;        // Aero glide flap Y-axis deflection (±35 deg)
    float    flap_roll_deg;     // Differential roll flap deflection (±15 deg)

    // Exact VESPER TVC v6.2 closed-form IK outputs (ready for 333 Hz PWM)
    float    horn1_delta_deg;   // Fixed Servo 1 (0° +X) horn delta from neutral (deg)
    float    horn2_delta_deg;   // Fixed Servo 2 (90° +Y) horn delta from neutral (deg)
    float    heim_max_deg;      // Worst-case M5 Heim rod-end misalignment (deg)
    float    jaw_horn_deg;      // Blunt throttle jaw servo horn angle (deg)
    int16_t  pwm_tvc_pitch_us;  // Calibrated PWM pulse width (µs)
    int16_t  pwm_tvc_yaw_us;
    int16_t  pwm_jaw1_us;
    int16_t  pwm_jaw2_us;
    int16_t  pwm_flap_px_us;
    int16_t  pwm_flap_py_us;
    int16_t  pwm_flap_nx_us;
    int16_t  pwm_flap_ny_us;
};

// ==============================================================================
// ESTIMATED NAVIGATION STATE (FOR LOGGING, SIL DIAGNOSTICS & TELEMETRY)
// ==============================================================================
struct NavState {
    float    pos_enu[3];        // Estimated ENU position relative to pad (m)
    float    vel_enu[3];        // Estimated ENU velocity (m/s)
    float    q_b2w[4];          // Estimated attitude quaternion [w,x,y,z] (body -> ENU)
    float    omega_f[3];        // Biquad-filtered body angular rate (rad/s)
    float    baro_agl_m;        // ISA barometric AGL (m)
    float    h_foot_agl_m;      // Fused foot-referenced AGL (m)
    float    vz_landing_ms;     // Fused vertical velocity (m/s)
    float    accel_z_bias_ms2;  // Estimated vertical accel bias from 3-state Z KF (m/s^2)
    float    dist_to_pad_m;     // Horizontal range to pad (m)
    float    bearing_pad_deg;   // Compass bearing to pad (deg)
    float    tilt_upright_deg;  // Tilt from vertical landing attitude (deg)
    float    mass_est_kg;       // Open-loop + burn-accounted mass estimate (kg)
    float    bleed_est_pct;     // Online estimated closed-paddle bleed thrust (%)
    uint32_t fault_flags;       // Active FaultBits bitmask
    uint8_t  pad_origin_locked;
    uint8_t  gps_healthy;
    uint8_t  lidar_healthy;
    uint8_t  reserved;
};

} // namespace nihilo
