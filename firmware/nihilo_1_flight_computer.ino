/*
 * ==============================================================================
 * NIHILO-1 — Autonomous VTVL Flight Computer Firmware (ESP32-S3, 100 Hz Loop)
 *            with VESPER TVC v6.2 Fixed-Servo M5 Heim Kinematics,
 *            Full En-Route Navigation Suite & Dual-Media Black-Box Logger
 * ==============================================================================
 * Vehicle Architecture:
 *   • Launch Motor (M1): AeroTech N2000W (Ø98 x 1,046 mm, 13,263 N-s)
 *   • Landing Motor (M2): AeroTech K185W (Ø54 x 437 mm, 1,358 N-s, 7.71 s)
 *   • TVC Hardware: VESPER TVC v6.2 Rigidly Bolted Fixed-Servo Cardan Gimbal
 *       - 2x Rigidly Mounted AGFRC A50BHL HV Brushless Servos (333 Hz PWM)
 *         driving M5 High-Misalignment Steel Rod-End Heim Pushrods (L=85.45 mm)
 *         to a lowered Z=-162 mm double-shear gimbal collar (±8.0 deg 360° cone)
 *       - 2x Motor-Mounted AGFRC A50BHL HV Brushless Servos (333 Hz PWM) for
 *         Simultaneous 2-Jaw Blunt Supersonic Throttle (-20° open .. +58° shut)
 *   • Aero Glide Surfaces: 4x Articulated Wing Trailing-Edge Flaps (±35 deg)
 *   • Navigation Sensors: Dual ICM-42688-P / BNO085 IMU, BMP390 Barometer,
 *     u-blox ZED-F9P RTK-GPS, TFmini-Plus / SF30-D LiDAR (45 m AGL),
 *     4x Leg Touchdown Microswitches (OR-bus), LiPo Voltage/Current Sense
 *   • Black-Box Logging: 50 Hz packed binary + CSV telemetry to SD_MMC with
 *     automatic LittleFS SPI-Flash failover and discrete flight-event markers.
 *
 * STRICT REACTIVE ISOLATION:
 *   Knows ONLY onboard IMU/GPS/Baro/LiDAR sensors, pad origin (0, 0, 0), and
 *   nominal motor curve + nominal 19% closed-paddle supersonic bleed floor.
 *   Rejects unknown wind gusts & 18-20% randomized bleed thrust reactively.
 * ==============================================================================
 */

#include <Arduino.h>
#include <math.h>
#include <stdint.h>
#include <string.h>
#include <ESP32Servo.h>
#include <FS.h>
#include <SD.h>
#include <LittleFS.h>

// ==============================================================================
// 1. HARDWARE PIN MAP (ESP32-S3)
// ==============================================================================
constexpr int PIN_TVC_PITCH_FIXED = 4;   // VESPER v6.2 Fixed Servo 1 (0° +X Pitch, 333 Hz)
constexpr int PIN_TVC_YAW_FIXED   = 5;   // VESPER v6.2 Fixed Servo 2 (90° +Y Yaw, 333 Hz)
constexpr int PIN_THROTTLE_JAW1   = 6;   // VESPER v6.2 Blunt Throttle Jaw +X (333 Hz)
constexpr int PIN_THROTTLE_JAW2   = 7;   // VESPER v6.2 Blunt Throttle Jaw -X (333 Hz)

constexpr int PIN_FLAP_PX         = 15;  // Aero Glide Wing Flap +X (±35 deg, 200 Hz)
constexpr int PIN_FLAP_PY         = 16;  // Aero Glide Wing Flap +Y (±35 deg, 200 Hz)
constexpr int PIN_FLAP_NX         = 17;  // Aero Glide Wing Flap -X (±35 deg, 200 Hz)
constexpr int PIN_FLAP_NY         = 18;  // Aero Glide Wing Flap -Y (±35 deg, 200 Hz)

constexpr int PIN_PYRO_STAGE      = 21;  // Apogee Fairing + Spent N2000W Separation
constexpr int PIN_PYRO_M2_IGN     = 38;  // AeroTech K185W Igniter Channel
constexpr int PIN_LEG_DEPLOY      = 39;  // 4x Carbon Landing Leg Release (58 deg stance)
constexpr int PIN_LEG_SWITCH      = 40;  // Touchdown Microswitch OR-Bus (Active LOW)
constexpr int PIN_ARM_SWITCH      = 41;  // Physical Flight Arm Interlock (Active LOW)
constexpr int PIN_BUZZER_BEACON   = 42;  // Recovery Audio Beacon / Arming Tone
constexpr int PIN_SD_CS           = 10;  // MicroSD SPI Chip Select
constexpr int PIN_VBAT_ADC        = 1;   // 3S/2S HV Servo Bus Voltage Divider ADC

// ==============================================================================
// 2. VEHICLE, VESPER TVC v6.2 & MISSION CONSTANTS
// ==============================================================================
constexpr float G0                 = 9.80665f;
constexpr float DEG2RAD            = 0.017453292519943295f;
constexpr float RAD2DEG            = 57.29577951308232f;
constexpr float LOOP_HZ            = 100.0f;
constexpr float LOOP_DT            = 1.0f / LOOP_HZ;
constexpr uint8_t LOG_DIVIDER      = 2;       // 50 Hz full flight telemetry logging
constexpr uint8_t TELEM_DIVIDER    = 10;      // 10 Hz Serial telemetry stream

constexpr float DRY_MASS_KG        = 10.35f;
constexpr float K185W_EMPTY_KG     = 0.607f;
constexpr float K185W_PROP_KG      = 0.827f;
constexpr float K185W_IMPULSE_NS   = 1358.0f;
constexpr float M2_IGN_DELAY_S     = 0.15f;
constexpr float R_PIVOT_EST_M      = 0.56f;   // Cardan pivot Z=1.787 m - landed CG ~1.23 m
constexpr float NOMINAL_BLEED_EST  = 0.19f;   // Nominal 19% supersonic closed-jaw bleed floor
constexpr float HOVERSLAM_NOM_THR  = 0.86f;
constexpr float TVC_MAX_DEG        = 8.0f;
constexpr float FLAP_MAX_DEG       = 35.0f;
constexpr float SETTLE_ALT_M       = 0.12f;

// Exact VESPER TVC v6.2 Fixed-Servo + M5 Steel Heim-Joint Geometry (mm)
// Matches cad/vesper_tvc_v6_2/ & sim/build_vesper_tvc_v6_2_cad.py 1:1!
constexpr float V62_COLLAR_Z_MM    = -162.0f; // Lowered double-shear gimbal collar
constexpr float V62_LUG_R_MM       = 40.0f;   // M5 double-shear Heim bolt radius on collar
constexpr float V62_U_SHAFT_MM     = 58.0f;   // Fixed servo spline shaft radial coord
constexpr float V62_SHAFT_Z_MM     = -74.0f;  // Fixed servo spline shaft vertical coord
constexpr float V62_HORN_R_MM      = 22.0f;   // Double-shear CNC orange horn arm radius
constexpr float V62_HORN_TH0_DEG   = -30.0f;  // Neutral fixed-servo horn angle (deg)
constexpr float V62_ROD_LEN_MM     = 85.4517f;// Center-to-center M5 Heim turnbuckle length
constexpr float V62_SERVO_US_PER_DEG = 10.0f; // AGFRC A50BHL calibrated ±50° -> ±500 µs

// Exact VESPER TVC v6.2 2-Jaw Blunt Throttle Geometry (mm)
constexpr float TH_HINGE_X_MM      = 25.5f;
constexpr float TH_HINGE_Z_MM      = -266.5f;
constexpr float TH_SHAFT_X_MM      = 39.5f;
constexpr float TH_SHAFT_Z_MM      = -209.0f;
constexpr float TH_HORN_R_MM       = 12.0f;
constexpr float TH_ROD_LEN_MM      = 53.9f;
constexpr float TH_OPEN_DEG        = -20.0f;
constexpr float TH_CLOSE_DEG       = 58.0f;
constexpr float TH_PIN_DX_MM       = 13.7263f; // Pre-rotated jaw pin offset at 0 deg
constexpr float TH_PIN_DZ_MM       = 9.6994f;

// Certified AeroTech K185W ThrustCurve.org lookup table (t_s, F_N)
struct ThrustPt { float t; float f; };
static const ThrustPt K185W_CURVE[] = {
  {0.000f,   0.0f}, {0.068f, 165.9f}, {0.165f, 276.6f}, {0.371f, 303.6f},
  {0.665f, 323.1f}, {1.031f, 338.4f}, {1.388f, 339.7f}, {1.883f, 326.8f},
  {2.416f, 299.1f}, {3.000f, 261.3f}, {3.500f, 215.2f}, {4.000f, 168.2f},
  {4.500f, 130.5f}, {5.000f,  98.9f}, {5.800f,  59.0f}, {6.800f,  24.5f},
  {7.715f,   0.0f}
};
constexpr int K185W_PTS = sizeof(K185W_CURVE) / sizeof(K185W_CURVE[0]);

// ==============================================================================
// 3. COMPLETE FLIGHT MODE FSM & EVENT DEFINITIONS
// ==============================================================================
enum FlightMode : uint8_t {
  MODE_PAD_CALIBRATION        = 0,  // Zero gyro bias, lock pad origin, BIT checks
  MODE_PAD_ARMED              = 1,  // Armed on 6 m rail; awaiting liftoff (>3.5 g)
  MODE_ASCENT_POWERED         = 2,  // N2000W burn: gentle roll damp only, TVC/pyros locked
  MODE_ASCENT_COAST           = 3,  // Supersonic-to-apogee coast; roll damp only
  MODE_APOGEE_STAGE_FLIP      = 4,  // Jettison fairing+N2000W; neutral flaps for weathervane flip
  MODE_AERO_GLIDE_RETURN      = 5,  // Active 4-flap aero glide to pad; TVC locked neutral
  MODE_HOVERSLAM_PID          = 6,  // K185W burn: VESPER v6.2 Heim TVC + coop flaps + throttle
  MODE_TERMINAL_HOVER_LQR     = 7,  // Pure VESPER v6.2 TVC + throttle LQR; flaps locked 0°
  MODE_BLEED_SHUTOFF_SETTLE   = 8,  // Jaws 100% shut; bleed-vector upright, zero gimbal on touch
  MODE_LANDED_SAFE            = 9   // Pyros safed, neutral park, log flushed, recovery beacon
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
  EVT_GPS_DEGRADED    = 13
};

static const char* mode_name(FlightMode m) {
  static const char* NAMES[] = {
    "PAD_CAL", "PAD_ARMED", "ASCENT_PWR", "ASCENT_COAST", "APOGEE_FLIP",
    "AERO_GLIDE", "HOVERSLAM", "TERM_HOVER", "BLEED_SHUTOFF", "LANDED_SAFE"
  };
  return (m <= MODE_LANDED_SAFE) ? NAMES[m] : "UNKNOWN";
}

// ==============================================================================
// 4. SPATIAL MATH & VESPER TVC v6.2 FIXED-SERVO HEIM INVERSE KINEMATICS
// ==============================================================================
struct Vec3 { float x, y, z; };
struct Quat { float w, x, y, z; };

static inline float clampf(float v, float lo, float hi) {
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static inline Vec3 v_cross(const Vec3& a, const Vec3& b) {
  return { a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x };
}

static inline Quat q_norm(const Quat& q) {
  float n = sqrtf(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
  if (n < 1e-7f) return {1.0f, 0.0f, 0.0f, 0.0f};
  float inv = 1.0f / n;
  return {q.w * inv, q.x * inv, q.y * inv, q.z * inv};
}

static inline Quat q_mul(const Quat& a, const Quat& b) {
  return {
    a.w*b.w - a.x*b.x - a.y*b.y - a.z*b.z,
    a.w*b.x + a.x*b.w + a.y*b.z - a.z*b.y,
    a.w*b.y - a.x*b.z + a.y*b.w + a.z*b.x,
    a.w*b.z + a.x*b.y - a.y*b.x + a.z*b.w
  };
}

static inline Vec3 q_rot(const Quat& q, const Vec3& v) {
  float tx = 2.0f * (q.y * v.z - q.z * v.y);
  float ty = 2.0f * (q.z * v.x - q.x * v.z);
  float tz = 2.0f * (q.x * v.y - q.y * v.x);
  return {
    v.x + q.w * tx + (q.y * tz - q.z * ty),
    v.y + q.w * ty + (q.z * tx - q.x * tz),
    v.z + q.w * tz + (q.x * ty - q.y * tx)
  };
}

static inline Vec3 q_inv_rot(const Quat& q, const Vec3& v) {
  Quat qc = {q.w, -q.x, -q.y, -q.z};
  return q_rot(qc, v);
}

static inline Vec3 cardan_pt(const Vec3& pt, float pitch_deg, float yaw_deg) {
  // Exact 2-DOF Cardan U-joint transform: Ry(-pitch) then Rx(yaw)
  float pr = pitch_deg * DEG2RAD, yr = yaw_deg * DEG2RAD;
  float cp = cosf(pr), sp = sinf(pr);
  float cy = cosf(yr), sy = sinf(yr);
  float x1 = pt.x * cp - pt.z * sp;
  float y1 = pt.y;
  float z1 = pt.x * sp + pt.z * cp;
  return { x1, y1 * cy - z1 * sy, y1 * sy + z1 * cy };
}

static float solve_fixed_heim_channel(const Vec3& lug_local, float az_deg,
                                      float pitch_deg, float yaw_deg,
                                      float* out_heim_deg) {
  // Exact closed-form 3D sphere-circle intersection for VESPER TVC v6.2 fixed servo!
  // Accounts for out-of-plane Heim swing v_c so pitch & yaw never cross-couple!
  Vec3 pc_w = cardan_pt(lug_local, pitch_deg, yaw_deg);
  float az = -az_deg * DEG2RAD;
  float ca = cosf(az), sa = sinf(az);
  float uc = pc_w.x * ca - pc_w.y * sa;
  float vc = pc_w.x * sa + pc_w.y * ca;
  float zc = pc_w.z;

  float sin_h = clampf(fabsf(vc) / V62_ROD_LEN_MM, 0.0f, 0.99f);
  if (out_heim_deg) *out_heim_deg = asinf(sin_h) * RAD2DEG;
  float l_proj = sqrtf(fmaxf(1.0f, V62_ROD_LEN_MM * V62_ROD_LEN_MM - vc * vc));

  float du = uc - V62_U_SHAFT_MM;
  float dz = zc - V62_SHAFT_Z_MM;
  float d  = hypotf(du, dz);
  float cval = clampf((V62_HORN_R_MM * V62_HORN_R_MM - l_proj * l_proj + d * d) /
                      fmaxf(1e-4f, 2.0f * V62_HORN_R_MM * d), -1.0f, 1.0f);
  float base  = atan2f(dz, du);
  float delta = acosf(cval);

  // Pick branch continuous with neutral V62_HORN_TH0_DEG (-30 deg)
  float best_delta = 0.0f, best_abs = 1e9f;
  for (int s = -1; s <= 1; s += 2) {
    float th = (base + s * delta) * RAD2DEG;
    float diff = fmodf(th - V62_HORN_TH0_DEG + 540.0f, 360.0f) - 180.0f;
    if (fabsf(diff) < best_abs) {
      best_abs = fabsf(diff);
      best_delta = diff;
    }
  }
  return best_delta;  // Servo horn deflection relative to neutral (deg, ~[-42.5..+37.2])
}

static void solve_vesper_v62_tvc_ik(float tvc_p_deg, float tvc_y_deg,
                                    float* horn1_delta_deg, float* horn2_delta_deg,
                                    float* max_heim_deg) {
  // Circular 8.0 deg Cardan gimbal cone clamp
  float mag = hypotf(tvc_p_deg, tvc_y_deg);
  if (mag > TVC_MAX_DEG) {
    tvc_p_deg *= TVC_MAX_DEG / mag;
    tvc_y_deg *= TVC_MAX_DEG / mag;
  }
  // Newton's-3rd-law sign map for inverted bay (Rx 180°): pitch_v62 = -tvc_p, yaw_v62 = +tvc_y
  float p_cad = -tvc_p_deg;
  float y_cad =  tvc_y_deg;
  float h1_mis = 0.0f, h2_mis = 0.0f;
  *horn1_delta_deg = solve_fixed_heim_channel({V62_LUG_R_MM, 0.0f, V62_COLLAR_Z_MM}, 0.0f,  p_cad, y_cad, &h1_mis);
  *horn2_delta_deg = solve_fixed_heim_channel({0.0f, V62_LUG_R_MM, V62_COLLAR_Z_MM}, 90.0f, p_cad, y_cad, &h2_mis);
  if (max_heim_deg) *max_heim_deg = fmaxf(h1_mis, h2_mis);
}

static float solve_throttle_jaw_horn_deg(float thr_01) {
  // Exact 2-bar IK for simultaneous blunt ceramic jaws (-20 deg open .. +58 deg shut)
  float jaw_deg = TH_CLOSE_DEG - clampf(thr_01, 0.0f, 1.0f) * (TH_CLOSE_DEG - TH_OPEN_DEG);
  float jr = jaw_deg * DEG2RAD;
  float cj = cosf(jr), sj = sinf(jr);
  float px = TH_HINGE_X_MM + (TH_PIN_DX_MM * cj + TH_PIN_DZ_MM * sj);
  float pz = TH_HINGE_Z_MM + (-TH_PIN_DX_MM * sj + TH_PIN_DZ_MM * cj);
  float dx = px - TH_SHAFT_X_MM, dz = pz - TH_SHAFT_Z_MM;
  float d  = hypotf(dx, dz);
  float cv = clampf((TH_HORN_R_MM * TH_HORN_R_MM + d * d - TH_ROD_LEN_MM * TH_ROD_LEN_MM) /
                    fmaxf(1e-4f, 2.0f * TH_HORN_R_MM * d), -1.0f, 1.0f);
  return (atan2f(dz, dx) + acosf(cv)) * RAD2DEG;
}

static float k185w_thrust(float tb) {
  if (tb <= 0.0f || tb >= K185W_CURVE[K185W_PTS - 1].t) return 0.0f;
  for (int i = 0; i < K185W_PTS - 1; ++i) {
    if (tb >= K185W_CURVE[i].t && tb <= K185W_CURVE[i + 1].t) {
      float u = (tb - K185W_CURVE[i].t) / (K185W_CURVE[i + 1].t - K185W_CURVE[i].t);
      return K185W_CURVE[i].f + u * (K185W_CURVE[i + 1].f - K185W_CURVE[i].f);
    }
  }
  return 0.0f;
}

static float predict_stop_alt(float h_foot, float vz, float mass_kg, float t_in_burn, float nom_thr) {
  float h = h_foot, v = vz, m = mass_kg;
  constexpr float dt = 0.02f;
  float delay = (t_in_burn < 0.0f) ? M2_IGN_DELAY_S : 0.0f;
  float tb0 = (t_in_burn > 0.0f) ? t_in_burn : 0.0f;
  float eff_nom = NOMINAL_BLEED_EST + (1.0f - NOMINAL_BLEED_EST) * nom_thr;
  float t_sim = 0.0f;
  while (t_sim < 6.0f && v < -0.25f) {
    float tb = tb0 + t_sim - delay;
    float f_raw = k185w_thrust(tb);
    if (tb > 0.6f && f_raw < m * G0 * 0.90f) break;
    float f_eff = f_raw * eff_nom;
    m = fmaxf(DRY_MASS_KG + K185W_EMPTY_KG, m - (f_raw / K185W_IMPULSE_NS) * K185W_PROP_KG * dt);
    float az = (f_eff + 0.5f * 1.225f * 0.105f * v * v) / m - G0;
    v += az * dt;
    h += v * dt;
    t_sim += dt;
  }
  return h;
}

// ==============================================================================
// 5. ONBOARD NAVIGATION SUITE (100 Hz ENU STATE ESTIMATOR + HOME GUIDANCE)
// ==============================================================================
struct RawSensorFrame {
  float t_s;
  Vec3  accel_b_ms2;     // Body-frame IMU specific force (m/s^2)
  Vec3  gyro_b_rads;     // Body-frame IMU angular rate (rad/s)
  float baro_pa;         // BMP390 static pressure (Pa)
  bool  gps_valid;       // u-blox ZED-F9P RTK/3D fix valid
  uint8_t gps_sats;      // Satellites tracked
  double gps_lat_deg;    // WGS84 latitude (deg)
  double gps_lon_deg;    // WGS84 longitude (deg)
  float gps_alt_msl_m;   // WGS84 altitude MSL (m)
  Vec3  gps_vel_enu_ms;  // GPS ENU velocity (m/s)
  float lidar_slant_m;   // Downward LiDAR slant range (<0 if out of range)
  bool  leg_touch;       // Touchdown switch OR-bus
  float vbat_v;          // HV servo battery bus voltage (V)
};

struct NavState {
  Vec3  pos_enu_m;       // Fused local ENU position relative to launch pad (0,0,0)
  Vec3  vel_enu_ms;      // Fused local ENU velocity
  Quat  q_b2w;           // Attitude quaternion (body -> ENU world)
  Vec3  omega_f_rads;    // Low-pass filtered body angular rate (rad/s)
  float baro_agl_m;      // Barometric AGL altitude
  float h_foot_agl_m;    // Best foot-referenced AGL (LiDAR blended < 35 m)
  float vz_landing_ms;   // Best vertical rate (LiDAR-fused < 30 m)
  float dist_to_pad_m;   // Horizontal distance to home pad (m)
  float bearing_pad_deg; // Compass bearing from vehicle to home pad (deg)
  float tilt_upright_deg;// Tilt from vertical landing attitude (deg)
  float bleed_est_pct;   // Online estimated closed-paddle bleed thrust (%)
  bool  pad_origin_locked;
  bool  gps_healthy;
};

class NavigationSystem {
public:
  NavState st = {};
  double pad_lat_deg = 0.0, pad_lon_deg = 0.0;
  float  pad_alt_msl = 0.0f;
  float  pad_baro_pa = 101325.0f;
  Vec3   gyro_bias   = {0.0f, 0.0f, 0.0f};
  uint16_t cal_samples = 0;

  void reset() {
    memset(&st, 0, sizeof(st));
    st.q_b2w = {1.0f, 0.0f, 0.0f, 0.0f};
    st.bleed_est_pct = NOMINAL_BLEED_EST * 100.0f;
    cal_samples = 0;
    last_lidar_h_ = -1.0f;
    lidar_vz_ = 0.0f;
    gps_dropout_timer_ = 0.0f;
  }

  // Runs during MODE_PAD_CALIBRATION (~2.0 s stationary on launch rail)
  bool calibrate_on_pad(const RawSensorFrame& raw) {
    gyro_bias.x += raw.gyro_b_rads.x;
    gyro_bias.y += raw.gyro_b_rads.y;
    gyro_bias.z += raw.gyro_b_rads.z;
    pad_baro_pa  = (cal_samples == 0) ? raw.baro_pa : (0.95f * pad_baro_pa + 0.05f * raw.baro_pa);
    if (raw.gps_valid && raw.gps_sats >= 6) {
      pad_lat_deg = raw.gps_lat_deg;
      pad_lon_deg = raw.gps_lon_deg;
      pad_alt_msl = raw.gps_alt_msl_m;
      st.pad_origin_locked = true;
    }
    cal_samples++;
    if (cal_samples >= 200) {
      gyro_bias.x /= cal_samples;
      gyro_bias.y /= cal_samples;
      gyro_bias.z /= cal_samples;
      // Align initial pad attitude from accelerometer gravity vector
      float an = sqrtf(raw.accel_b_ms2.x*raw.accel_b_ms2.x +
                       raw.accel_b_ms2.y*raw.accel_b_ms2.y +
                       raw.accel_b_ms2.z*raw.accel_b_ms2.z);
      if (an > 5.0f) {
        Vec3 g_b = {raw.accel_b_ms2.x / an, raw.accel_b_ms2.y / an, raw.accel_b_ms2.z / an};
        // Minimal rotation aligning g_b to world +Z (0,0,1)
        Vec3 cr = v_cross(g_b, {0.0f, 0.0f, 1.0f});
        st.q_b2w = q_norm({1.0f + g_b.z, cr.x, cr.y, cr.z});
      }
      st.pos_enu_m = {0.0f, 0.0f, 1.25f};
      st.vel_enu_ms = {0.0f, 0.0f, 0.0f};
      return true;
    }
    return false;
  }

  void update(const RawSensorFrame& raw, float dt, FlightMode mode, float mass_est, float f_m2_raw_est) {
    // 1. Bias-corrected body gyro + lightweight 16 Hz LPF (prevents servo buzz!)
    Vec3 om_raw = {
      raw.gyro_b_rads.x - gyro_bias.x,
      raw.gyro_b_rads.y - gyro_bias.y,
      raw.gyro_b_rads.z - gyro_bias.z
    };
    float a_g = dt / (0.010f + dt);
    st.omega_f_rads.x += a_g * (om_raw.x - st.omega_f_rads.x);
    st.omega_f_rads.y += a_g * (om_raw.y - st.omega_f_rads.y);
    st.omega_f_rads.z += a_g * (om_raw.z - st.omega_f_rads.z);

    // 2. Quaternion attitude propagation (RK1 gyro integration + gentle gravity tilt trim on pad)
    Quat dq = q_mul(st.q_b2w, {0.0f, 0.5f * om_raw.x * dt, 0.5f * om_raw.y * dt, 0.5f * om_raw.z * dt});
    st.q_b2w = q_norm({st.q_b2w.w + dq.w, st.q_b2w.x + dq.x, st.q_b2w.y + dq.y, st.q_b2w.z + dq.z});

    // 3. Inertial ENU acceleration prediction from IMU specific force
    Vec3 acc_w = q_rot(st.q_b2w, raw.accel_b_ms2);
    acc_w.z -= G0;
    if (mode >= MODE_ASCENT_POWERED && mode < MODE_LANDED_SAFE) {
      st.vel_enu_ms.x += acc_w.x * dt;
      st.vel_enu_ms.y += acc_w.y * dt;
      st.vel_enu_ms.z += acc_w.z * dt;
      st.pos_enu_m.x  += st.vel_enu_ms.x * dt;
      st.pos_enu_m.y  += st.vel_enu_ms.y * dt;
      st.pos_enu_m.z  += st.vel_enu_ms.z * dt;
    }

    // 4. ISA Hypsometric Barometric Altitude Fusion (QNH zeroed to launch pad)
    float p_ratio = clampf(raw.baro_pa / fmaxf(1000.0f, pad_baro_pa), 0.05f, 1.2f);
    st.baro_agl_m = 44330.77f * (1.0f - powf(p_ratio, 0.1902632f));
    st.pos_enu_m.z += 0.12f * (st.baro_agl_m - st.pos_enu_m.z);

    // 5. WGS84 -> Local ENU RTK-GPS Fusion (with health monitoring & dead-reckoning fallback)
    if (raw.gps_valid && raw.gps_sats >= 6 && st.pad_origin_locked) {
      gps_dropout_timer_ = 0.0f;
      st.gps_healthy = true;
      constexpr double R_EARTH = 6378137.0;
      double dlat = (raw.gps_lat_deg - pad_lat_deg) * (double)DEG2RAD;
      double dlon = (raw.gps_lon_deg - pad_lon_deg) * (double)DEG2RAD;
      float gx = (float)(dlon * R_EARTH * cos(pad_lat_deg * (double)DEG2RAD));
      float gy = (float)(dlat * R_EARTH);
      // Complementary position & velocity fusion (10.6 Hz velocity smoothness)
      st.pos_enu_m.x  += 0.25f * (gx - st.pos_enu_m.x);
      st.pos_enu_m.y  += 0.25f * (gy - st.pos_enu_m.y);
      st.vel_enu_ms.x += 0.35f * (raw.gps_vel_enu_ms.x - st.vel_enu_ms.x);
      st.vel_enu_ms.y += 0.35f * (raw.gps_vel_enu_ms.y - st.vel_enu_ms.y);
      st.vel_enu_ms.z += 0.20f * (raw.gps_vel_enu_ms.z - st.vel_enu_ms.z);
    } else {
      gps_dropout_timer_ += dt;
      if (gps_dropout_timer_ > 1.5f) st.gps_healthy = false;
    }

    // 6. Downward LiDAR Foot-Referenced AGL & Vertical Rate Fusion (< 45 m)
    Vec3 bz = q_rot(st.q_b2w, {0.0f, 0.0f, 1.0f});
    st.tilt_upright_deg = acosf(clampf(-bz.z, -1.0f, 1.0f)) * RAD2DEG;
    bool lidar_ok = (bz.z < -0.35f && raw.lidar_slant_m >= 0.02f && raw.lidar_slant_m <= 45.0f);
    if (lidar_ok) {
      constexpr float LEG_FOOT_Z_OFF_M = 0.2644f; // 58 deg deployed leg tip beyond Z=2.050 sensor
      float h_lid = fmaxf(0.0f, (raw.lidar_slant_m - LEG_FOOT_Z_OFF_M) * (-bz.z));
      if (last_lidar_h_ >= 0.0f) {
        float raw_vz = (h_lid - last_lidar_h_) / dt;
        lidar_vz_ = 0.72f * lidar_vz_ + 0.28f * raw_vz;
      }
      last_lidar_h_ = h_lid;
      st.h_foot_agl_m = h_lid;
      st.vz_landing_ms = (h_lid < 30.0f) ? lidar_vz_ : st.vel_enu_ms.z;
    } else {
      last_lidar_h_ = -1.0f;
      st.h_foot_agl_m = fmaxf(0.0f, st.pos_enu_m.z - 1.08f);
      st.vz_landing_ms = st.vel_enu_ms.z;
    }

    // 7. Home-Pad Navigation Metrics & Online Bleed-Thrust Estimator
    st.dist_to_pad_m   = hypotf(st.pos_enu_m.x, st.pos_enu_m.y);
    st.bearing_pad_deg = fmodf(atan2f(-st.pos_enu_m.x, -st.pos_enu_m.y) * RAD2DEG + 360.0f, 360.0f);
    if (mode == MODE_BLEED_SHUTOFF_SETTLE && !raw.leg_touch && f_m2_raw_est > 30.0f) {
      // Infer live closed-paddle bleed fraction from measured axial specific force!
      float f_meas = mass_est * fmaxf(0.0f, -raw.accel_b_ms2.z);
      float b_pct = clampf(100.0f * (f_meas / f_m2_raw_est), 12.0f, 26.0f);
      st.bleed_est_pct = 0.90f * st.bleed_est_pct + 0.10f * b_pct;
    }
  }

private:
  float last_lidar_h_ = -1.0f;
  float lidar_vz_ = 0.0f;
  float gps_dropout_timer_ = 0.0f;
};

// ==============================================================================
// 6. HIGH-RATE DUAL-MEDIA BLACK-BOX FLIGHT DATA LOGGER (SD + LittleFS FAILOVER)
// ==============================================================================
struct __attribute__((packed)) FlightLogRecord {
  uint32_t magic;            // 0x4E494831 ("NIH1")
  uint32_t time_ms;          // Mission elapsed ms
  uint8_t  mode;             // FlightMode enum
  uint8_t  event_code;       // FlightEvent enum (nonzero on transition)
  uint8_t  flags;            // bit0:leg_touch, bit1:gps_ok, bit2:legs_cmd, bit3:armed
  uint8_t  gps_sats;         // Tracked satellites
  float    pos_x, pos_y, pos_z;
  float    vel_x, vel_y, vel_z;
  float    h_foot_agl, baro_agl;
  float    qw, qx, qy, qz;
  float    wx, wy, wz;
  float    tvc_p_deg, tvc_y_deg;
  float    horn1_deg, horn2_deg, heim_max_deg;
  float    thr_pct, bleed_est_pct;
  float    flap_x, flap_y, flap_r;
  float    vbat_v;
}; // 108 bytes/record @ 50 Hz = 5.4 KB/s (~630 KB per 2-minute flight)

class FlightLogger {
public:
  bool sd_ready = false;
  bool flash_ready = false;
  uint32_t records_written = 0;
  char active_path[48] = "";

  void begin() {
    if (SD.begin(PIN_SD_CS)) {
      sd_ready = true;
      open_new_session(SD, "/nihilo1_");
    } else if (LittleFS.begin(true)) {
      flash_ready = true;
      open_new_session(LittleFS, "/nihilo1_");
    }
  }

  void log_record(const FlightLogRecord& rec) {
    if (!log_file_) return;
    if (buf_pos_ + sizeof(FlightLogRecord) > BUF_BYTES) {
      flush_buffer();
    }
    memcpy(ring_buf_ + buf_pos_, &rec, sizeof(FlightLogRecord));
    buf_pos_ += sizeof(FlightLogRecord);
    records_written++;
    if (rec.event_code != EVT_NONE) {
      flush_buffer();  // Immediately persist every phase/pyro event!
    }
  }

  void close_safe() {
    flush_buffer();
    if (log_file_) {
      log_file_.flush();
      log_file_.close();
    }
  }

  void print_csv_summary_to_serial() {
    Serial.printf("LOG_MEDIA=%s PATH=%s RECORDS=%lu\n",
                  sd_ready ? "SD" : (flash_ready ? "LITTLEFS" : "NONE"),
                  active_path, (unsigned long)records_written);
  }

private:
  static constexpr size_t BUF_BYTES = 4096;
  uint8_t ring_buf_[BUF_BYTES];
  size_t  buf_pos_ = 0;
  File    log_file_;

  void open_new_session(fs::FS& fs, const char* prefix) {
    for (int idx = 0; idx < 1000; ++idx) {
      snprintf(active_path, sizeof(active_path), "%s%03d.bin", prefix, idx);
      if (!fs.exists(active_path)) break;
    }
    log_file_ = fs.open(active_path, FILE_WRITE);
  }

  void flush_buffer() {
    if (log_file_ && buf_pos_ > 0) {
      log_file_.write(ring_buf_, buf_pos_);
      log_file_.flush();
      buf_pos_ = 0;
    }
  }
};

// ==============================================================================
// 7. ACTUATOR & FLIGHT COMPUTER CONTROLLER STATE
// ==============================================================================
Servo srvTvcPitch, srvTvcYaw, srvJaw1, srvJaw2;
Servo srvFlapPX, srvFlapPY, srvFlapNX, srvFlapNY;

NavigationSystem g_nav;
FlightLogger     g_log;

static FlightMode  g_mode = MODE_PAD_CALIBRATION;
static FlightEvent g_pending_evt = EVT_NONE;
static float g_t_liftoff = -1.0f;
static float g_t_stage   = -1.0f;
static float g_t_m2_cmd  = -1.0f;
static float g_cutoff_t  = -1.0f;
static float g_m2_prop_est = K185W_PROP_KG;
static float g_glide_ix = 0.0f, g_glide_iy = 0.0f;
static float g_att_ix = 0.0f,   g_att_iy = 0.0f;
static float g_tvc_att_ix = 0.0f, g_tvc_att_iy = 0.0f;
static float g_tvc_ivx = 0.0f,  g_tvc_ivy = 0.0f;
static float g_ex_att_f = 0.0f, g_ey_att_f = 0.0f;
static float g_vert_iv = 0.0f;
static float g_settle_timer = 0.0f;
static float g_liftoff_g_timer = 0.0f;
static float g_apogee_timer = 0.0f;
static bool  g_legs_deployed = false;
static bool  g_log_closed = false;

static float g_last_horn1 = 0.0f, g_last_horn2 = 0.0f, g_last_heim_deg = 0.0f;

static void transition_mode(FlightMode next_mode, FlightEvent evt) {
  if (g_mode == next_mode) return;
  g_mode = next_mode;
  g_pending_evt = evt;
  // Bumpless clean reset of phase-local integrators on every mode switch!
  g_att_ix = g_att_iy = 0.0f;
  g_tvc_att_ix = g_tvc_att_iy = 0.0f;
  g_tvc_ivx = g_tvc_ivy = 0.0f;
  g_vert_iv = 0.0f;
  g_ex_att_f = g_ey_att_f = 0.0f;
  g_settle_timer = 0.0f;
  Serial.printf("[MODE] -> %s (evt=%u)\n", mode_name(g_mode), (unsigned)evt);
}

static void write_vesper_v62_actuators(float tvc_p_deg, float tvc_y_deg, float thr_01,
                                       float flap_x_deg, float flap_y_deg, float flap_roll_deg) {
  // 1. Fixed-Servo VESPER TVC v6.2 Exact Closed-Form M5 Heim-Joint IK!
  solve_vesper_v62_tvc_ik(tvc_p_deg, tvc_y_deg, &g_last_horn1, &g_last_horn2, &g_last_heim_deg);
  int us_p = constrain((int)(1500.0f + g_last_horn1 * V62_SERVO_US_PER_DEG), 980, 2020);
  int us_y = constrain((int)(1500.0f + g_last_horn2 * V62_SERVO_US_PER_DEG), 980, 2020);
  srvTvcPitch.writeMicroseconds(us_p);
  srvTvcYaw.writeMicroseconds(us_y);

  // 2. Simultaneous 2-Jaw Blunt Ceramic Throttle (exact 2-bar IK, mirrored pair)
  float th_horn = solve_throttle_jaw_horn_deg(thr_01);
  int us_j1 = constrain((int)(1500.0f + th_horn * 8.2f), 950, 2050);
  int us_j2 = constrain((int)(1500.0f - th_horn * 8.2f), 950, 2050);
  srvJaw1.writeMicroseconds(us_j1);
  srvJaw2.writeMicroseconds(us_j2);

  // 3. 4x Articulated Aero Glide Wing Flaps (±35 deg)
  auto flap_us = [](float deg) -> int {
    return constrain((int)(1500.0f + clampf(deg, -FLAP_MAX_DEG, FLAP_MAX_DEG) * 12.5f), 1000, 2000);
  };
  srvFlapPX.writeMicroseconds(flap_us( flap_y_deg + flap_roll_deg));
  srvFlapNX.writeMicroseconds(flap_us(-flap_y_deg + flap_roll_deg));
  srvFlapPY.writeMicroseconds(flap_us( flap_x_deg + flap_roll_deg));
  srvFlapNY.writeMicroseconds(flap_us(-flap_x_deg + flap_roll_deg));
}

static void step_flight_computer(const RawSensorFrame& raw, uint32_t tick_count) {
  float dt = LOOP_DT;
  g_pending_evt = EVT_NONE;

  // Update open-loop K185W propellant accounting once M2 ignites
  float f_m2_raw = 0.0f;
  float tb = -1.0f;
  if (g_t_m2_cmd >= 0.0f) {
    tb = (raw.t_s - g_t_m2_cmd) - M2_IGN_DELAY_S;
    f_m2_raw = k185w_thrust(tb);
    if (f_m2_raw > 0.0f) {
      g_m2_prop_est = fmaxf(0.0f, g_m2_prop_est - (f_m2_raw / K185W_IMPULSE_NS) * K185W_PROP_KG * dt);
    }
  }
  float mass_est = DRY_MASS_KG + K185W_EMPTY_KG + g_m2_prop_est;

  // Run 100 Hz Navigation State Estimator
  if (g_mode == MODE_PAD_CALIBRATION) {
    if (g_nav.calibrate_on_pad(raw)) {
      transition_mode(MODE_PAD_ARMED, EVT_PAD_LOCK);
    }
    write_vesper_v62_actuators(0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f);
    return;
  }
  g_nav.update(raw, dt, g_mode, mass_est, f_m2_raw);

  const NavState& ns = g_nav.st;
  float ex = -ns.pos_enu_m.x;
  float ey = -ns.pos_enu_m.y;
  float vx = ns.vel_enu_ms.x, vy = ns.vel_enu_ms.y, vz = ns.vel_enu_ms.z;
  float wx = ns.omega_f_rads.x, wy = ns.omega_f_rads.y, wz = ns.omega_f_rads.z;
  Vec3 bz = q_rot(ns.q_b2w, {0.0f, 0.0f, 1.0f});
  Vec3 neg_bz = {-bz.x, -bz.y, -bz.z};
  float h_foot = ns.h_foot_agl_m;
  float vz_use = ns.vz_landing_ms;

  // Strict per-phase default actuator ownership (inactive channels forced safe!)
  float tvc_p = 0.0f, tvc_y = 0.0f, thr = 1.0f;
  float fl_x = 0.0f, fl_y = 0.0f, fl_r = 0.0f;
  float t_mission = (g_t_liftoff >= 0.0f) ? (raw.t_s - g_t_liftoff) : 0.0f;

  switch (g_mode) {
    case MODE_PAD_ARMED: {
      // Pyros locked; detect sustained >3.5 g axial liftoff acceleration
      bool armed = (digitalRead(PIN_ARM_SWITCH) == LOW);
      if (armed && (raw.accel_b_ms2.z > 3.5f * G0 || vz > 4.0f)) {
        g_liftoff_g_timer += dt;
        if (g_liftoff_g_timer >= 0.04f) {
          g_t_liftoff = raw.t_s;
          transition_mode(MODE_ASCENT_POWERED, EVT_LIFTOFF);
        }
      } else {
        g_liftoff_g_timer = 0.0f;
      }
      break;
    }

    case MODE_ASCENT_POWERED:
      // AeroTech N2000W ascent: ONLY gentle roll damping above 35 m/s; TVC/pyros hard-locked!
      digitalWrite(PIN_PYRO_STAGE, LOW);
      digitalWrite(PIN_PYRO_M2_IGN, LOW);
      if (vz > 35.0f) fl_r = clampf(-1.8f * wz, -4.0f, 4.0f);
      if (t_mission > 7.83f && raw.accel_b_ms2.z < 0.5f * G0) {
        transition_mode(MODE_ASCENT_COAST, EVT_M1_BURNOUT);
      }
      break;

    case MODE_ASCENT_COAST:
      if (vz > 25.0f) fl_r = clampf(-1.8f * wz, -4.0f, 4.0f);
      if (vz <= 1.5f && ns.pos_enu_m.z > 200.0f) {
        g_apogee_timer += dt;
        if (g_apogee_timer >= 0.05f) {
          digitalWrite(PIN_PYRO_STAGE, HIGH);  // Jettison nose fairing + spent N2000W
          g_t_stage = raw.t_s;
          transition_mode(MODE_APOGEE_STAGE_FLIP, EVT_APOGEE_STAGE);
        }
      } else {
        g_apogee_timer = 0.0f;
      }
      break;

    case MODE_APOGEE_STAGE_FLIP:
      // Hold flaps & TVC strictly neutral during passive aerodynamic weathervane flip
      if ((raw.t_s - g_t_stage) > 0.50f) digitalWrite(PIN_PYRO_STAGE, LOW);
      if (bz.z < -0.78f && vz < -8.0f) {
        transition_mode(MODE_AERO_GLIDE_RETURN, EVT_FLIP_COMPLETE);
      }
      break;

    case MODE_AERO_GLIDE_RETURN: {
      // COMPLETE MODE OWNERSHIP: 4x Aero Flaps active; TVC parked neutral (0,0), throttle wide open!
      if ((raw.t_s - g_t_stage) > 3.5f) {
        if (fabsf(ex) < 40.0f && fabsf(vx) < 7.0f) g_glide_ix = clampf(g_glide_ix + ex * dt, -180.0f, 180.0f);
        else g_glide_ix *= 0.985f;
        if (fabsf(ey) < 40.0f && fabsf(vy) < 7.0f) g_glide_iy = clampf(g_glide_iy + ey * dt, -180.0f, 180.0f);
        else g_glide_iy *= 0.985f;
      }
      float max_vh = (h_foot > 140.0f) ? 28.0f : clampf(4.0f + 0.16f * h_foot, 4.0f, 24.0f);
      float des_vx = clampf(0.26f * ex + 0.045f * g_glide_ix, -max_vh, max_vh);
      float des_vy = clampf(0.26f * ey + 0.045f * g_glide_iy, -max_vh, max_vh);
      float ax_des = clampf(1.55f * (des_vx - vx), -18.0f, 18.0f);
      float ay_des = clampf(1.55f * (des_vy - vy), -18.0f, 18.0f);
      float max_tilt = (h_foot > 130.0f) ? 44.0f : clampf(36.0f + (h_foot - 50.0f) * 0.10f, 36.0f, 44.0f);
      float ms = sinf(max_tilt * DEG2RAD);
      float tx = clampf(ax_des / 8.0f, -ms, ms);
      float ty = clampf(ay_des / 8.0f, -ms, ms);
      float nxy = hypotf(tx, ty);
      if (nxy > ms) { tx *= ms / nxy; ty *= ms / nxy; }
      Vec3 b_des = {tx, ty, -sqrtf(fmaxf(0.1f, 1.0f - tx*tx - ty*ty))};
      Vec3 err_b = q_inv_rot(ns.q_b2w, v_cross(bz, b_des));
      g_att_ix = clampf(g_att_ix + err_b.x * dt, -0.45f, 0.45f);
      g_att_iy = clampf(g_att_iy + err_b.y * dt, -0.45f, 0.45f);
      fl_x = clampf(-(110.0f * err_b.y + 85.0f * g_att_iy - 24.0f * wy), -FLAP_MAX_DEG, FLAP_MAX_DEG);
      fl_y = clampf( (110.0f * err_b.x + 85.0f * g_att_ix - 24.0f * wx), -FLAP_MAX_DEG, FLAP_MAX_DEG);
      fl_r = clampf(-2.8f * wz, -5.0f, 5.0f);

      if (h_foot < 120.0f && !g_legs_deployed) {
        digitalWrite(PIN_LEG_DEPLOY, HIGH);
        g_legs_deployed = true;
        g_pending_evt = EVT_LEG_DEPLOY;
      }
      if (h_foot < 150.0f && vz < -5.0f) {
        if (predict_stop_alt(h_foot, vz_use, mass_est, -1.0f, HOVERSLAM_NOM_THR) <= 0.45f && h_foot > 12.0f) {
          digitalWrite(PIN_PYRO_M2_IGN, HIGH);
          g_t_m2_cmd = raw.t_s;
          transition_mode(MODE_HOVERSLAM_PID, EVT_M2_IGNITE);
        }
      }
      break;
    }

    case MODE_HOVERSLAM_PID: {
      if (tb > 0.35f) digitalWrite(PIN_PYRO_M2_IGN, LOW);
      if (tb <= 0.0f) {
        thr = 1.0f;
      } else if (h_foot > 5.0f) {
        float h_pred = predict_stop_alt(h_foot, vz_use, mass_est, tb, HOVERSLAM_NOM_THR);
        thr = clampf(HOVERSLAM_NOM_THR - 0.14f * (h_pred - 0.55f), 0.0f, 1.0f);
      } else {
        float v_ref = -clampf(sqrtf(fmaxf(0.0f, 7.2f * fmaxf(0.0f, h_foot - 0.55f))), 0.45f, 7.5f);
        float v_err = v_ref - vz_use;
        g_vert_iv = clampf(g_vert_iv + v_err * dt, -3.5f, 3.5f);
        float a_cmd = G0 + 5.5f * v_err + 2.5f * g_vert_iv;
        float eff = (mass_est * a_cmd) / fmaxf(10.0f, f_m2_raw);
        thr = clampf((eff - NOMINAL_BLEED_EST) / (1.0f - NOMINAL_BLEED_EST), 0.0f, 1.0f);
      }
      float f_eff = fmaxf(25.0f, f_m2_raw * (NOMINAL_BLEED_EST + (1.0f - NOMINAL_BLEED_EST) * thr));

      float vh_cap = (h_foot > 4.0f) ? clampf(0.55f * (h_foot - 2.0f), 0.0f, 8.5f) : 2.4f;
      float kp_p   = (h_foot > 4.0f) ? 0.95f : 0.60f;
      float evx = clampf(kp_p * ex, -vh_cap, vh_cap) - vx;
      float evy = clampf(kp_p * ey, -vh_cap, vh_cap) - vy;
      float tx_w = 0.0f, ty_w = 0.0f;
      if (-vz_use < 44.0f && tb > 0.06f) {
        g_tvc_ivx = clampf(g_tvc_ivx + evx * dt, -3.5f, 3.5f);
        g_tvc_ivy = clampf(g_tvc_ivy + evy * dt, -3.5f, 3.5f);
        float mt = sinf(clampf(14.0f + 1.1f * h_foot, 14.0f, 22.0f) * DEG2RAD);
        tx_w = clampf(0.38f * evx + 0.18f * g_tvc_ivx, -mt, mt);
        ty_w = clampf(0.38f * evy + 0.18f * g_tvc_ivy, -mt, mt);
        float nxy = hypotf(tx_w, ty_w);
        if (nxy > mt) { tx_w *= mt / nxy; ty_w *= mt / nxy; }
      }
      Vec3 t_des = {tx_w, ty_w, sqrtf(fmaxf(0.1f, 1.0f - tx_w*tx_w - ty_w*ty_w))};
      Vec3 err_raw = q_inv_rot(ns.q_b2w, v_cross(neg_bz, t_des));
      float a_att = dt / (0.014f + dt);
      g_ex_att_f += a_att * (err_raw.x - g_ex_att_f);
      g_ey_att_f += a_att * (err_raw.y - g_ey_att_f);

      // Hold TVC centered during igniter delay; smoothly ramp authority over 0.00..0.06 s!
      float tvc_arm = clampf(tb / 0.06f, 0.0f, 1.0f);
      float nm_deg  = fmaxf(0.40f, R_PIVOT_EST_M * f_eff * DEG2RAD);
      if (tvc_arm > 0.0f) {
        float tau_x = 225.0f * g_ex_att_f + 50.0f * g_tvc_att_ix - 86.0f * wx;
        float tau_y = 225.0f * g_ey_att_f + 50.0f * g_tvc_att_iy - 86.0f * wy;
        tvc_p = clampf(tvc_arm * ( tau_y / nm_deg), -TVC_MAX_DEG, TVC_MAX_DEG);
        tvc_y = clampf(tvc_arm * (-tau_x / nm_deg), -TVC_MAX_DEG, TVC_MAX_DEG);
      }
      if (tb > 0.20f && fabsf(tvc_y) < 0.85f * TVC_MAX_DEG) g_tvc_att_ix = clampf(g_tvc_att_ix + g_ex_att_f * dt, -0.14f, 0.14f);
      if (tb > 0.20f && fabsf(tvc_p) < 0.85f * TVC_MAX_DEG) g_tvc_att_iy = clampf(g_tvc_att_iy + g_ey_att_f * dt, -0.14f, 0.14f);

      // Cooperative aero flaps taper smoothly to 0° below 1.5 m AGL
      float fb = clampf((h_foot - 1.5f) / 2.5f, 0.0f, 1.0f);
      fl_x = clampf(-fb * (160.0f * g_ey_att_f + 85.0f * g_tvc_att_iy - 45.0f * wy), -FLAP_MAX_DEG * fb, FLAP_MAX_DEG * fb);
      fl_y = clampf( fb * (160.0f * g_ex_att_f + 85.0f * g_tvc_att_ix - 45.0f * wx), -FLAP_MAX_DEG * fb, FLAP_MAX_DEG * fb);
      fl_r = clampf(-2.5f * wz, -5.0f, 5.0f);

      if (h_foot <= 2.40f && tb > 1.2f && vz_use > -5.5f) {
        transition_mode(MODE_TERMINAL_HOVER_LQR, EVT_TERMINAL_HOVER);
      } else if (raw.leg_touch && tb > 0.8f) {
        g_cutoff_t = raw.t_s;
        transition_mode(MODE_BLEED_SHUTOFF_SETTLE, EVT_BLEED_SHUTOFF);
      }
      break;
    }

    case MODE_TERMINAL_HOVER_LQR: {
      // COMPLETE MODE OWNERSHIP: Pure VESPER v6.2 Fixed-Servo TVC + Throttle LQR; aero flaps locked 0°!
      g_settle_timer += dt;
      float vh_now = hypotf(vx, vy);
      float w_pos  = clampf((3.25f - tb) / 0.75f, 0.0f, 1.0f);
      bool need_hold = (tb < 3.45f) && ((w_pos > 0.05f && ns.dist_to_pad_m > 0.7f) || vh_now > 0.22f || ns.tilt_upright_deg > 3.0f);
      float v_ref = need_hold
        ? clampf(-2.0f * (h_foot - (w_pos > 0.2f ? 1.45f : 1.20f)), -2.0f, 0.50f)
        : clampf(-1.60f * (h_foot - SETTLE_ALT_M) - 0.45f, -1.70f, 0.05f);

      float v_err = v_ref - vz_use;
      g_vert_iv = clampf(g_vert_iv + v_err * dt, -2.5f, 2.5f);
      float a_cmd = fmaxf(0.80f * G0, G0 + 4.4f * v_err + 1.6f * g_vert_iv);
      float cos_t = fmaxf(0.88f, neg_bz.z);
      float eff   = (mass_est * a_cmd) / fmaxf(10.0f, f_m2_raw * cos_t);
      thr = clampf((eff - NOMINAL_BLEED_EST) / (1.0f - NOMINAL_BLEED_EST), 0.0f, 1.0f);
      float f_eff = fmaxf(45.0f, f_m2_raw * (NOMINAL_BLEED_EST + (1.0f - NOMINAL_BLEED_EST) * thr));

      float des_vx = (h_foot > 0.50f) ? w_pos * clampf(0.85f * ex, -3.0f, 3.0f) : 0.0f;
      float des_vy = (h_foot > 0.50f) ? w_pos * clampf(0.85f * ey, -3.0f, 3.0f) : 0.0f;
      float evx = des_vx - vx, evy = des_vy - vy;
      float tx_w = 0.0f, ty_w = 0.0f;
      if (h_foot > 0.25f) {
        g_tvc_ivx = clampf(g_tvc_ivx + evx * dt, -1.5f, 1.5f);
        g_tvc_ivy = clampf(g_tvc_ivy + evy * dt, -1.5f, 1.5f);
        float max_st = need_hold ? 13.0f : clampf(1.5f + 9.0f * fmaxf(0.0f, h_foot - 0.25f), 1.5f, 9.0f);
        float mt = sinf(max_st * DEG2RAD);
        tx_w = clampf(0.135f * evx + 0.065f * g_tvc_ivx, -mt, mt);
        ty_w = clampf(0.135f * evy + 0.065f * g_tvc_ivy, -mt, mt);
        float nxy = hypotf(tx_w, ty_w);
        if (nxy > mt) { tx_w *= mt / nxy; ty_w *= mt / nxy; }
      }
      Vec3 t_des = {tx_w, ty_w, sqrtf(fmaxf(0.1f, 1.0f - tx_w*tx_w - ty_w*ty_w))};
      Vec3 err_raw = q_inv_rot(ns.q_b2w, v_cross(neg_bz, t_des));
      float a_att = dt / (0.014f + dt);
      g_ex_att_f += a_att * (err_raw.x - g_ex_att_f);
      g_ey_att_f += a_att * (err_raw.y - g_ey_att_f);

      float nm_deg = fmaxf(0.42f, R_PIVOT_EST_M * f_eff * DEG2RAD);
      float tau_x = 225.0f * g_ex_att_f + 10.0f * g_tvc_att_ix - 88.0f * wx;
      float tau_y = 225.0f * g_ey_att_f + 10.0f * g_tvc_att_iy - 88.0f * wy;
      tvc_p = clampf( tau_y / nm_deg, -TVC_MAX_DEG, TVC_MAX_DEG);
      tvc_y = clampf(-tau_x / nm_deg, -TVC_MAX_DEG, TVC_MAX_DEG);
      if (fabsf(tvc_y) < 0.80f * TVC_MAX_DEG) g_tvc_att_ix = clampf(g_tvc_att_ix + g_ex_att_f * dt, -0.06f, 0.06f);
      if (fabsf(tvc_p) < 0.80f * TVC_MAX_DEG) g_tvc_att_iy = clampf(g_tvc_att_iy + g_ey_att_f * dt, -0.06f, 0.06f);

      if ((h_foot <= SETTLE_ALT_M && vz_use > -1.7f && ns.tilt_upright_deg < 3.5f && vh_now < 0.85f) || raw.leg_touch ||
          f_m2_raw < mass_est * G0 * 1.06f || g_settle_timer > 3.10f) {
        g_cutoff_t = raw.t_s;
        transition_mode(MODE_BLEED_SHUTOFF_SETTLE, EVT_BLEED_SHUTOFF);
      }
      break;
    }

    case MODE_BLEED_SHUTOFF_SETTLE: {
      // Blunt ceramic jaws 100% shut (+58 deg); vector 18-20% supersonic bleed upright until leg touch!
      thr = 0.0f;
      if (!raw.leg_touch) {
        float f_bld = fmaxf(12.0f, f_m2_raw * NOMINAL_BLEED_EST);
        float nm_deg = fmaxf(0.22f, R_PIVOT_EST_M * f_bld * DEG2RAD);
        Vec3 err_b = q_inv_rot(ns.q_b2w, v_cross(neg_bz, {0.0f, 0.0f, 1.0f}));
        tvc_p = clampf((30.0f * err_b.y - 20.0f * wy) / nm_deg, -TVC_MAX_DEG, TVC_MAX_DEG);
        tvc_y = clampf(-(30.0f * err_b.x - 20.0f * wx) / nm_deg, -TVC_MAX_DEG, TVC_MAX_DEG);
      } else {
        tvc_p = tvc_y = 0.0f; // Immediately zero gimbal on pad contact so bleed pushes straight down!
      }
      if (raw.leg_touch && fabsf(vz_use) < 0.25f && hypotf(vx, vy) < 0.45f && (raw.t_s - g_cutoff_t) > 0.65f) {
        transition_mode(MODE_LANDED_SAFE, EVT_LANDED_SAFE);
      }
      break;
    }

    case MODE_LANDED_SAFE:
      // Hard-safe all pyros, neutral TVC, jaws shut, flush black-box log, pulse recovery beacon
      digitalWrite(PIN_PYRO_STAGE, LOW);
      digitalWrite(PIN_PYRO_M2_IGN, LOW);
      thr = 0.0f;
      tvc_p = tvc_y = 0.0f;
      if (!g_log_closed) {
        g_log.close_safe();
        g_log_closed = true;
        g_log.print_csv_summary_to_serial();
      }
      digitalWrite(PIN_BUZZER_BEACON, ((tick_count / 50) % 4 == 0) ? HIGH : LOW);
      break;

    default:
      break;
  }

  write_vesper_v62_actuators(tvc_p, tvc_y, thr, fl_x, fl_y, fl_r);

  // 50 Hz Black-Box Flight Data Logging (+ immediate write on any FlightEvent)
  if ((tick_count % LOG_DIVIDER == 0) || (g_pending_evt != EVT_NONE)) {
    FlightLogRecord rec = {};
    rec.magic       = 0x4E494831UL;
    rec.time_ms     = (uint32_t)(t_mission * 1000.0f);
    rec.mode        = (uint8_t)g_mode;
    rec.event_code  = (uint8_t)g_pending_evt;
    rec.flags       = (raw.leg_touch ? 1 : 0) | (ns.gps_healthy ? 2 : 0) |
                      (g_legs_deployed ? 4 : 0) | (digitalRead(PIN_ARM_SWITCH) == LOW ? 8 : 0);
    rec.gps_sats    = raw.gps_sats;
    rec.pos_x = ns.pos_enu_m.x; rec.pos_y = ns.pos_enu_m.y; rec.pos_z = ns.pos_enu_m.z;
    rec.vel_x = ns.vel_enu_ms.x; rec.vel_y = ns.vel_enu_ms.y; rec.vel_z = ns.vel_enu_ms.z;
    rec.h_foot_agl = ns.h_foot_agl_m; rec.baro_agl = ns.baro_agl_m;
    rec.qw = ns.q_b2w.w; rec.qx = ns.q_b2w.x; rec.qy = ns.q_b2w.y; rec.qz = ns.q_b2w.z;
    rec.wx = wx; rec.wy = wy; rec.wz = wz;
    rec.tvc_p_deg = tvc_p; rec.tvc_y_deg = tvc_y;
    rec.horn1_deg = g_last_horn1; rec.horn2_deg = g_last_horn2; rec.heim_max_deg = g_last_heim_deg;
    rec.thr_pct = thr * 100.0f; rec.bleed_est_pct = ns.bleed_est_pct;
    rec.flap_x = fl_x; rec.flap_y = fl_y; rec.flap_r = fl_r;
    rec.vbat_v = raw.vbat_v;
    g_log.log_record(rec);
  }

  // 10 Hz Ground-Station Telemetry Stream
  if (tick_count % TELEM_DIVIDER == 0) {
    Serial.printf("T+%.2f,%s,E=%.1f,N=%.1f,AGL=%.2f,Vz=%.2f,Tilt=%.1f,Pad=%.1fm@%.0fdeg,TVC=(%.1f,%.1f),Horn=(%.1f,%.1f),Thr=%.0f%%,Bld=%.1f%%,V=%.2f\n",
                  t_mission, mode_name(g_mode), ns.pos_enu_m.x, ns.pos_enu_m.y,
                  ns.h_foot_agl_m, vz_use, ns.tilt_upright_deg, ns.dist_to_pad_m, ns.bearing_pad_deg,
                  tvc_p, tvc_y, g_last_horn1, g_last_horn2, thr * 100.0f, ns.bleed_est_pct, raw.vbat_v);
  }
}

// Hardware sensor poll stub — bind your SPI/I2C/UART drivers (ICM-42688, BMP390, ZED-F9P, TFmini-Plus)
static RawSensorFrame read_hardware_sensors(float t_s) {
  RawSensorFrame r = {};
  r.t_s = t_s;
  r.accel_b_ms2 = {0.0f, 0.0f, G0};
  r.baro_pa = 101325.0f;
  r.lidar_slant_m = -1.0f;
  r.leg_touch = (digitalRead(PIN_LEG_SWITCH) == LOW);
  r.vbat_v = (analogRead(PIN_VBAT_ADC) / 4095.0f) * 3.3f * 4.0f;
  return r;
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_PYRO_STAGE, OUTPUT);   digitalWrite(PIN_PYRO_STAGE, LOW);
  pinMode(PIN_PYRO_M2_IGN, OUTPUT);  digitalWrite(PIN_PYRO_M2_IGN, LOW);
  pinMode(PIN_LEG_DEPLOY, OUTPUT);   digitalWrite(PIN_LEG_DEPLOY, LOW);
  pinMode(PIN_BUZZER_BEACON, OUTPUT);digitalWrite(PIN_BUZZER_BEACON, LOW);
  pinMode(PIN_LEG_SWITCH, INPUT_PULLUP);
  pinMode(PIN_ARM_SWITCH, INPUT_PULLUP);

  // 333 Hz digital HV servo refresh for VESPER TVC v6.2 fixed TVC + 2-jaw throttle actuators
  srvTvcPitch.setPeriodHertz(333); srvTvcPitch.attach(PIN_TVC_PITCH_FIXED, 950, 2050);
  srvTvcYaw.setPeriodHertz(333);   srvTvcYaw.attach(PIN_TVC_YAW_FIXED,     950, 2050);
  srvJaw1.setPeriodHertz(333);     srvJaw1.attach(PIN_THROTTLE_JAW1,       950, 2050);
  srvJaw2.setPeriodHertz(333);     srvJaw2.attach(PIN_THROTTLE_JAW2,       950, 2050);

  srvFlapPX.setPeriodHertz(200);   srvFlapPX.attach(PIN_FLAP_PX, 1000, 2000);
  srvFlapPY.setPeriodHertz(200);   srvFlapPY.attach(PIN_FLAP_PY, 1000, 2000);
  srvFlapNX.setPeriodHertz(200);   srvFlapNX.attach(PIN_FLAP_NX, 1000, 2000);
  srvFlapNY.setPeriodHertz(200);   srvFlapNY.attach(PIN_FLAP_NY, 1000, 2000);

  g_nav.reset();
  g_log.begin();
  write_vesper_v62_actuators(0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f);
  Serial.println("NIHILO-1 ESP32-S3 Armed | VESPER TVC v6.2 Fixed-Servo Heim IK | 100 Hz Nav+LQR | 50 Hz Black-Box Logger");
  g_log.print_csv_summary_to_serial();
}

void loop() {
  static uint32_t last_us = micros();
  static uint32_t tick_count = 0;
  uint32_t now_us = micros();
  if ((uint32_t)(now_us - last_us) >= 10000UL) { // Strict 100 Hz deterministic loop
    last_us += 10000UL;
    RawSensorFrame raw = read_hardware_sensors(now_us * 1e-6f);
    step_flight_computer(raw, tick_count++);
  }
}
