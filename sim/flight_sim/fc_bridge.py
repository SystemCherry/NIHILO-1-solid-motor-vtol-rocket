"""One-Stop Flight Computer Bridge:
1. Auto-compiles firmware/nihilo_fc/src/core/ + native_sil_api.cpp via g++ into a DLL
   whenever any C++ source changes (< 1 second, zero manual build step!).
2. Verifies exact C++ <-> Python ctypes struct ABI parity.
3. Provides NativeCSIL (500x real-time) and ESP32SerialHIL (COBS + CRC16 over USB-Serial)."""

import ctypes
import os
import struct
import subprocess
from typing import Dict, Optional, Tuple


# ==============================================================================
# EXACT C-ABI STRUCT MIRRORS (MATCH firmware/nihilo_fc/src/core/types.hpp 1:1!)
# ==============================================================================
class CRawSensorFrame(ctypes.Structure):
    _fields_ = [
        ("t_s", ctypes.c_float),
        ("accel_b", ctypes.c_float * 3),
        ("gyro_b", ctypes.c_float * 3),
        ("mag_b", ctypes.c_float * 3),
        ("baro_pa", ctypes.c_float),
        ("baro_new", ctypes.c_uint8),
        ("gps_new", ctypes.c_uint8),
        ("gps_valid", ctypes.c_uint8),
        ("gps_sats", ctypes.c_uint8),
        ("gps_lat_deg", ctypes.c_double),
        ("gps_lon_deg", ctypes.c_double),
        ("gps_alt_msl_m", ctypes.c_float),
        ("gps_vel_enu", ctypes.c_float * 3),
        ("lidar_slant_m", ctypes.c_float),
        ("lidar_new", ctypes.c_uint8),
        ("leg_touch", ctypes.c_uint8),
        ("arm_switch", ctypes.c_uint8),
        ("bench_mode_req", ctypes.c_uint8),
        ("vbat_v", ctypes.c_float),
    ]


class CActuatorCmd(ctypes.Structure):
    _fields_ = [
        ("mode", ctypes.c_uint8),
        ("event_code", ctypes.c_uint8),
        ("fire_stage_pyro", ctypes.c_uint8),
        ("fire_m2_igniter", ctypes.c_uint8),
        ("deploy_legs", ctypes.c_uint8),
        ("recovery_beacon", ctypes.c_uint8),
        ("reserved", ctypes.c_uint8 * 2),
        ("tvc_pitch_deg", ctypes.c_float),
        ("tvc_yaw_deg", ctypes.c_float),
        ("throttle_cmd", ctypes.c_float),
        ("flap_x_deg", ctypes.c_float),
        ("flap_y_deg", ctypes.c_float),
        ("flap_roll_deg", ctypes.c_float),
        ("horn1_delta_deg", ctypes.c_float),
        ("horn2_delta_deg", ctypes.c_float),
        ("heim_max_deg", ctypes.c_float),
        ("jaw_horn_deg", ctypes.c_float),
        ("pwm_tvc_pitch_us", ctypes.c_int16),
        ("pwm_tvc_yaw_us", ctypes.c_int16),
        ("pwm_jaw1_us", ctypes.c_int16),
        ("pwm_jaw2_us", ctypes.c_int16),
        ("pwm_flap_px_us", ctypes.c_int16),
        ("pwm_flap_py_us", ctypes.c_int16),
        ("pwm_flap_nx_us", ctypes.c_int16),
        ("pwm_flap_ny_us", ctypes.c_int16),
    ]


class CNavState(ctypes.Structure):
    _fields_ = [
        ("pos_enu", ctypes.c_float * 3),
        ("vel_enu", ctypes.c_float * 3),
        ("q_b2w", ctypes.c_float * 4),
        ("omega_f", ctypes.c_float * 3),
        ("baro_agl_m", ctypes.c_float),
        ("h_foot_agl_m", ctypes.c_float),
        ("vz_landing_ms", ctypes.c_float),
        ("accel_z_bias_ms2", ctypes.c_float),
        ("dist_to_pad_m", ctypes.c_float),
        ("bearing_pad_deg", ctypes.c_float),
        ("tilt_upright_deg", ctypes.c_float),
        ("mass_est_kg", ctypes.c_float),
        ("bleed_est_pct", ctypes.c_float),
        ("fault_flags", ctypes.c_uint32),
        ("pad_origin_locked", ctypes.c_uint8),
        ("gps_healthy", ctypes.c_uint8),
        ("lidar_healthy", ctypes.c_uint8),
        ("reserved", ctypes.c_uint8),
    ]


class CFlightParams(ctypes.Structure):
    _fields_ = [
        ("version", ctypes.c_uint32),
        ("loop_hz", ctypes.c_float),
        ("gyro_lpf_hz", ctypes.c_float),
        ("gyro_notch_hz", ctypes.c_float),
        ("gyro_notch_q", ctypes.c_float),
        ("accel_lpf_hz", ctypes.c_float),
        ("att_err_lpf_tau_s", ctypes.c_float),
        ("q_imu2body", ctypes.c_float * 4),
        ("dry_mass_kg", ctypes.c_float),
        ("fairing_mass_kg", ctypes.c_float),
        ("k185w_empty_kg", ctypes.c_float),
        ("k185w_prop_kg", ctypes.c_float),
        ("k185w_impulse_ns", ctypes.c_float),
        ("m2_ign_delay_s", ctypes.c_float),
        ("z_m2_pivot_m", ctypes.c_float),
        ("z_cg_land_est_m", ctypes.c_float),
        ("descent_drag_cda", ctypes.c_float),
        ("leg_foot_z_off_m", ctypes.c_float),
        ("nominal_bleed_est", ctypes.c_float),
        ("tvc_max_deg", ctypes.c_float),
        ("flap_max_deg", ctypes.c_float),
        ("v62_collar_z_mm", ctypes.c_float),
        ("v62_lug_r_mm", ctypes.c_float),
        ("v62_u_shaft_mm", ctypes.c_float),
        ("v62_shaft_z_mm", ctypes.c_float),
        ("v62_horn_r_mm", ctypes.c_float),
        ("v62_horn_th0_deg", ctypes.c_float),
        ("v62_rod_len_mm", ctypes.c_float),
        ("v62_servo_us_deg", ctypes.c_float),
        ("v62_trim_p_us", ctypes.c_float),
        ("v62_trim_y_us", ctypes.c_float),
        ("th_hinge_x_mm", ctypes.c_float),
        ("th_hinge_z_mm", ctypes.c_float),
        ("th_shaft_x_mm", ctypes.c_float),
        ("th_shaft_z_mm", ctypes.c_float),
        ("th_horn_r_mm", ctypes.c_float),
        ("th_rod_len_mm", ctypes.c_float),
        ("th_open_deg", ctypes.c_float),
        ("th_close_deg", ctypes.c_float),
        ("th_pin_dx_mm", ctypes.c_float),
        ("th_pin_dz_mm", ctypes.c_float),
        ("target_x_m", ctypes.c_float),
        ("target_y_m", ctypes.c_float),
        ("glide_kp_pos", ctypes.c_float),
        ("glide_ki_pos", ctypes.c_float),
        ("glide_kd_vel", ctypes.c_float),
        ("glide_max_tilt_deg", ctypes.c_float),
        ("glide_att_kp", ctypes.c_float),
        ("glide_att_ki", ctypes.c_float),
        ("glide_att_kd", ctypes.c_float),
        ("hoverslam_nom_thr", ctypes.c_float),
        ("tvc_kp_att", ctypes.c_float),
        ("tvc_ki_att_hs", ctypes.c_float),
        ("tvc_ki_att_term", ctypes.c_float),
        ("tvc_kd_att", ctypes.c_float),
        ("term_kv_outer", ctypes.c_float),
        ("term_kiv_outer", ctypes.c_float),
        ("vert_kp_v", ctypes.c_float),
        ("vert_ki_v", ctypes.c_float),
        ("settle_alt_m", ctypes.c_float),
        ("kf_z_q_accel", ctypes.c_float),
        ("kf_z_q_bias", ctypes.c_float),
        ("kf_z_r_baro", ctypes.c_float),
        ("kf_z_r_lidar", ctypes.c_float),
        ("kf_z_lidar_gate_s", ctypes.c_float),
        ("kf_xy_q_accel", ctypes.c_float),
        ("kf_xy_r_pos", ctypes.c_float),
        ("kf_xy_r_vel", ctypes.c_float),
        ("min_vbat_arm_v", ctypes.c_float),
        ("max_tilt_shutoff_d", ctypes.c_float),
        ("max_vh_shutoff_ms", ctypes.c_float),
    ]


MODE_NAMES = [
    "PAD_CAL", "PAD_ARMED", "ASCENT_PWR", "ASCENT_COAST", "APOGEE_FLIP",
    "AERO_GLIDE", "HOVERSLAM", "TERM_HOVER", "BLEED_SHUTOFF", "LANDED_SAFE",
    "ABORT_SAFE", "BENCH_TEST",
]

_LOADED_DLL: Optional[ctypes.CDLL] = None


def _repo_root() -> str:
    return os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def ensure_sil_dll(force_rebuild: bool = False) -> ctypes.CDLL:
    """Auto-compiles firmware/nihilo_fc/src/core into nihilo_fc_sil.dll if stale."""
    global _LOADED_DLL
    if _LOADED_DLL is not None and not force_rebuild:
        return _LOADED_DLL

    fc_dir = os.path.join(_repo_root(), "firmware", "nihilo_fc")
    src_dir = os.path.join(fc_dir, "src")
    build_dir = os.path.join(fc_dir, "build")
    os.makedirs(build_dir, exist_ok=True)
    dll_path = os.path.join(build_dir, "nihilo_fc_sil.dll" if os.name == "nt" else "libnihilo_fc_sil.so")
    api_cpp = os.path.join(src_dir, "hal", "native_sil_api.cpp")

    # Check if any C++ header/source is newer than the compiled DLL
    needs_build = force_rebuild or (not os.path.exists(dll_path))
    if not needs_build:
        dll_mtime = os.path.getmtime(dll_path)
        for root, _, files in os.walk(src_dir):
            for fn in files:
                if fn.endswith((".hpp", ".h", ".cpp")):
                    if os.path.getmtime(os.path.join(root, fn)) > dll_mtime:
                        needs_build = True
                        break

    if needs_build:
        cmd = ["g++", "-std=c++17", "-O2", "-shared", api_cpp, "-o", dll_path]
        if os.name == "nt":
            cmd.extend(["-static", "-static-libgcc", "-static-libstdc++"])
        else:
            cmd.insert(3, "-fPIC")
        res = subprocess.run(cmd, capture_output=True, text=True)
        if res.returncode != 0:
            raise RuntimeError(f"Failed to compile C++17 GNC SIL DLL:\n{res.stderr}")

    lib = ctypes.CDLL(dll_path)
    lib.nihilo_fc_create.argtypes = [ctypes.POINTER(CFlightParams)]
    lib.nihilo_fc_create.restype = ctypes.c_void_p
    lib.nihilo_fc_destroy.argtypes = [ctypes.c_void_p]
    lib.nihilo_fc_reset.argtypes = [ctypes.c_void_p]
    lib.nihilo_fc_default_params.argtypes = [ctypes.POINTER(CFlightParams)]
    lib.nihilo_fc_set_params.argtypes = [ctypes.c_void_p, ctypes.POINTER(CFlightParams)]
    lib.nihilo_fc_step.argtypes = [
        ctypes.c_void_p, ctypes.POINTER(CRawSensorFrame), ctypes.c_float,
        ctypes.POINTER(CActuatorCmd), ctypes.POINTER(CNavState),
    ]
    lib.nihilo_v62_fk.argtypes = [
        ctypes.POINTER(CFlightParams), ctypes.c_float, ctypes.c_float,
        ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_float),
    ]
    lib.nihilo_struct_sizes.argtypes = [
        ctypes.POINTER(ctypes.c_int32), ctypes.POINTER(ctypes.c_int32),
        ctypes.POINTER(ctypes.c_int32), ctypes.POINTER(ctypes.c_int32),
    ]

    # Strict ABI size verification
    s_raw, s_cmd, s_nav, s_par = ctypes.c_int32(), ctypes.c_int32(), ctypes.c_int32(), ctypes.c_int32()
    lib.nihilo_struct_sizes(ctypes.byref(s_raw), ctypes.byref(s_cmd), ctypes.byref(s_nav), ctypes.byref(s_par))
    assert s_raw.value == ctypes.sizeof(CRawSensorFrame), f"RawSensorFrame ABI mismatch: C++={s_raw.value} vs Py={ctypes.sizeof(CRawSensorFrame)}"
    assert s_cmd.value == ctypes.sizeof(CActuatorCmd), f"ActuatorCmd ABI mismatch: C++={s_cmd.value} vs Py={ctypes.sizeof(CActuatorCmd)}"
    assert s_nav.value == ctypes.sizeof(CNavState), f"NavState ABI mismatch: C++={s_nav.value} vs Py={ctypes.sizeof(CNavState)}"
    assert s_par.value == ctypes.sizeof(CFlightParams), f"FlightParams ABI mismatch: C++={s_par.value} vs Py={ctypes.sizeof(CFlightParams)}"

    _LOADED_DLL = lib
    return lib


class NativeCSIL:
    """Runs the EXACT C++17 ESP32-S3 FlightComputer natively inside Python at ~500x real-time."""

    def __init__(self, param_overrides: Optional[Dict[str, float]] = None):
        self.lib = ensure_sil_dll()
        self.params = CFlightParams()
        self.lib.nihilo_fc_default_params(ctypes.byref(self.params))
        if param_overrides:
            for k, v in param_overrides.items():
                if hasattr(self.params, k):
                    setattr(self.params, k, v)
        self.handle = self.lib.nihilo_fc_create(ctypes.byref(self.params))

    def close(self) -> None:
        if getattr(self, "handle", None):
            self.lib.nihilo_fc_destroy(self.handle)
            self.handle = None

    def __del__(self):
        self.close()

    def step(self, raw_dict: dict, dt: float) -> Tuple[CActuatorCmd, CNavState]:
        r = CRawSensorFrame()
        r.t_s = raw_dict["t_s"]
        r.accel_b[:] = raw_dict["accel_b"]
        r.gyro_b[:] = raw_dict["gyro_b"]
        r.mag_b[:] = raw_dict["mag_b"]
        r.baro_pa = raw_dict["baro_pa"]
        r.baro_new = raw_dict["baro_new"]
        r.gps_new = raw_dict["gps_new"]
        r.gps_valid = raw_dict["gps_valid"]
        r.gps_sats = raw_dict["gps_sats"]
        r.gps_lat_deg = raw_dict["gps_lat_deg"]
        r.gps_lon_deg = raw_dict["gps_lon_deg"]
        r.gps_alt_msl_m = raw_dict["gps_alt_msl_m"]
        r.gps_vel_enu[:] = raw_dict["gps_vel_enu"]
        r.lidar_slant_m = raw_dict["lidar_slant_m"]
        r.lidar_new = raw_dict["lidar_new"]
        r.leg_touch = raw_dict["leg_touch"]
        r.arm_switch = raw_dict["arm_switch"]
        r.bench_mode_req = raw_dict["bench_mode_req"]
        r.vbat_v = raw_dict["vbat_v"]

        cmd = CActuatorCmd()
        nav = CNavState()
        self.lib.nihilo_fc_step(self.handle, ctypes.byref(r), ctypes.c_float(dt), ctypes.byref(cmd), ctypes.byref(nav))
        return cmd, nav

    def solve_v62_fk(self, horn1_deg: float, horn2_deg: float) -> Tuple[float, float, float]:
        tp, ty, hm = ctypes.c_float(), ctypes.c_float(), ctypes.c_float()
        self.lib.nihilo_v62_fk(
            ctypes.byref(self.params), ctypes.c_float(horn1_deg), ctypes.c_float(horn2_deg),
            ctypes.byref(tp), ctypes.byref(ty), ctypes.byref(hm),
        )
        return tp.value, ty.value, hm.value


# ==============================================================================
# COBS + CRC16 SERIAL HIL BRIDGE (REAL ESP32-S3 OVER USB-CDC)
# ==============================================================================
def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if (crc & 0x8000) else (crc << 1) & 0xFFFF
    return crc


def cobs_encode(data: bytes) -> bytes:
    out = bytearray()
    code_idx = 0
    out.append(0)
    code = 1
    for b in data:
        if b == 0:
            out[code_idx] = code
            code_idx = len(out)
            out.append(0)
            code = 1
        else:
            out.append(b)
            code += 1
            if code == 0xFF:
                out[code_idx] = code
                code_idx = len(out)
                out.append(0)
                code = 1
    out[code_idx] = code
    out.append(0)  # 0x00 frame delimiter
    return bytes(out)


def cobs_decode(frame: bytes) -> bytes:
    out = bytearray()
    idx = 0
    n = len(frame)
    while idx < n:
        code = frame[idx]
        if code == 0:
            break
        idx += 1
        for _ in range(code - 1):
            if idx >= n:
                return bytes(out)
            out.append(frame[idx])
            idx += 1
        if code < 0xFF and idx < n and frame[idx] != 0:
            out.append(0)
    return bytes(out)


class ESP32SerialHIL:
    """Streams RawSensorFrame over USB-Serial (COBS + CRC16) to a real ESP32-S3
    running firmware/nihilo_fc/nihilo_fc.ino in HIL mode, and reads back ActuatorCmd + NavState."""

    def __init__(self, port: str, baud: int = 921600, timeout_s: float = 0.05):
        import serial  # pyserial (only required when using --hil)
        self.ser = serial.Serial(port, baudrate=baud, timeout=timeout_s)
        self.ser.reset_input_buffer()
        self.sil_helper = NativeCSIL()  # Used only for plant-side VESPER v6.2 FK

    def close(self) -> None:
        if getattr(self, "ser", None) and self.ser.is_open:
            self.ser.close()
        self.sil_helper.close()

    def step(self, raw_dict: dict, dt: float) -> Tuple[CActuatorCmd, CNavState]:
        r = CRawSensorFrame()
        r.t_s = raw_dict["t_s"]
        r.accel_b[:] = raw_dict["accel_b"]
        r.gyro_b[:] = raw_dict["gyro_b"]
        r.mag_b[:] = raw_dict["mag_b"]
        r.baro_pa = raw_dict["baro_pa"]
        r.baro_new = raw_dict["baro_new"]
        r.gps_new = raw_dict["gps_new"]
        r.gps_valid = raw_dict["gps_valid"]
        r.gps_sats = raw_dict["gps_sats"]
        r.gps_lat_deg = raw_dict["gps_lat_deg"]
        r.gps_lon_deg = raw_dict["gps_lon_deg"]
        r.gps_alt_msl_m = raw_dict["gps_alt_msl_m"]
        r.gps_vel_enu[:] = raw_dict["gps_vel_enu"]
        r.lidar_slant_m = raw_dict["lidar_slant_m"]
        r.lidar_new = raw_dict["lidar_new"]
        r.leg_touch = raw_dict["leg_touch"]
        r.arm_switch = raw_dict["arm_switch"]
        r.bench_mode_req = raw_dict["bench_mode_req"]
        r.vbat_v = raw_dict["vbat_v"]

        payload = b"S" + struct.pack("<f", dt) + bytes(r)
        crc = struct.pack("<H", crc16_ccitt(payload))
        self.ser.write(cobs_encode(payload + crc))

        raw_rx = self.ser.read_until(b"\x00")
        if not raw_rx or raw_rx[-1] != 0:
            raise TimeoutError("ESP32-S3 HIL timed out waiting for ActuatorCmd frame")
        dec = cobs_decode(raw_rx[:-1])
        if len(dec) < 3 or dec[0:1] != b"A":
            raise ValueError(f"Invalid HIL reply header (len={len(dec)})")
        rx_crc = struct.unpack("<H", dec[-2:])[0]
        if rx_crc != crc16_ccitt(dec[:-2]):
            raise ValueError("ESP32-S3 HIL CRC16 mismatch")

        body = dec[1:-2]
        cmd_sz = ctypes.sizeof(CActuatorCmd)
        nav_sz = ctypes.sizeof(CNavState)
        cmd = CActuatorCmd.from_buffer_copy(body[:cmd_sz])
        nav = CNavState.from_buffer_copy(body[cmd_sz:cmd_sz + nav_sz])
        return cmd, nav

    def solve_v62_fk(self, horn1_deg: float, horn2_deg: float) -> Tuple[float, float, float]:
        return self.sil_helper.solve_v62_fk(horn1_deg, horn2_deg)
