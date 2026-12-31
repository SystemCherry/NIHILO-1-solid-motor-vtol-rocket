// ==============================================================================
// NIHILO-1 — Native C++17 Unit Tests for GNC Core (IK/FK, KF, Biquad, FSM)
// ==============================================================================

#include "../src/core/flight_computer.hpp"
#include "../src/hal/sitl_protocol.hpp"
#include <assert.h>
#include <math.h>
#include <stdio.h>

using namespace nihilo;

static void test_v62_ik_fk_roundtrip() {
    FlightParams p = default_flight_params();
    float max_err = 0.0f;
    float max_heim = 0.0f;

    for (int ip = -8; ip <= 8; ip += 2) {
        for (int iy = -8; iy <= 8; iy += 2) {
            float tp = static_cast<float>(ip);
            float ty = static_cast<float>(iy);
            if (hypotf(tp, ty) > 8.01f) continue;

            VesperIKResult ik = solve_vesper_v62_all(p, tp, ty, 0.5f, 0.0f, 0.0f, 0.0f);
            float fk_p = 0.0f, fk_y = 0.0f, fk_h = 0.0f;
            solve_vesper_v62_fk(p, ik.horn1_delta_deg, ik.horn2_delta_deg, &fk_p, &fk_y, &fk_h);

            float err = hypotf(fk_p - ik.tvc_p_clamped_deg, fk_y - ik.tvc_y_clamped_deg);
            if (err > max_err) max_err = err;
            if (ik.heim_max_deg > max_heim) max_heim = ik.heim_max_deg;
        }
    }
    printf("[PASS] VESPER v6.2 IK<->FK roundtrip: max_err=%.6f deg, max_heim=%.2f deg (limit 24 deg)\n",
           max_err, max_heim);
    assert(max_err < 0.01f);
    assert(max_heim < 18.0f);
}

static void test_vertical_kf3_outlier_rejection() {
    VerticalKF3 kf;
    kf.reset(10.0f, -2.0f);
    float dt = 0.005f;
    // Run 100 ticks of clean descent at -2 m/s, a_z = 0
    for (int i = 0; i < 100; ++i) {
        kf.predict(0.0f, dt, 1.0f, 0.01f);
        if (i % 2 == 0) {
            float true_z = 10.0f - 2.0f * ((i + 1) * dt);
            bool ok = kf.update_pos(true_z, 0.0025f, 4.5f);
            assert(ok);
        }
    }
    // Inject a massive LiDAR exhaust-wash spike (+15 m error!)
    bool accepted_spike = kf.update_pos(kf.x[0] + 15.0f, 0.0025f, 4.5f);
    assert(!accepted_spike);
    printf("[PASS] VerticalKF3 Mahalanobis gating rejected +15 m LiDAR wash spike (z=%.3f, vz=%.3f)\n",
           kf.x[0], kf.x[1]);
}

static void test_fsm_safety_interlocks() {
    FlightComputer fc;
    FlightParams p = default_flight_params();
    fc.init(p);

    RawSensorFrame raw{};
    raw.accel_b[2] = kG0;
    raw.baro_pa = 101325.0f;
    raw.baro_new = 1;
    raw.gps_valid = 1;
    raw.gps_sats = 12;
    raw.gps_new = 1;
    raw.vbat_v = 8.2f;
    raw.arm_switch = 0; // DISARMED!

    // Calibrate 1.0 s @ 200 Hz
    for (int i = 0; i < 205; ++i) {
        raw.t_s = i * 0.005f;
        ActuatorCmd cmd = fc.step(raw, 0.005f);
        assert(cmd.fire_stage_pyro == 0);
        assert(cmd.fire_m2_igniter == 0);
    }
    assert(fc.mode() == MODE_PAD_ARMED);

    // Even under 5g shock, DISARMED switch must block liftoff!
    raw.accel_b[2] = 5.0f * kG0;
    for (int i = 0; i < 20; ++i) {
        raw.t_s += 0.005f;
        ActuatorCmd cmd = fc.step(raw, 0.005f);
        assert(cmd.mode == MODE_PAD_ARMED);
        assert(cmd.fire_stage_pyro == 0);
    }

    // Now arm switch ON -> should detect liftoff cleanly
    raw.arm_switch = 1;
    for (int i = 0; i < 15; ++i) {
        raw.t_s += 0.005f;
        fc.step(raw, 0.005f);
    }
    assert(fc.mode() == MODE_ASCENT_POWERED);
    printf("[PASS] FSM safety interlocks: pad cal -> disarmed shock block -> armed liftoff\n");
}

static void test_hil_cobs_crc_roundtrip() {
    HilSerialCodec codec;
    RawSensorFrame tx_raw{};
    tx_raw.t_s = 42.125f;
    tx_raw.accel_b[2] = 9.81f;
    tx_raw.baro_pa = 101325.0f;
    tx_raw.gps_lat_deg = 35.347;
    tx_raw.lidar_slant_m = 12.34f;
    float tx_dt = 0.005f;

    uint8_t payload[1 + sizeof(float) + sizeof(RawSensorFrame) + 2];
    payload[0] = 'S';
    memcpy(payload + 1, &tx_dt, sizeof(float));
    memcpy(payload + 1 + sizeof(float), &tx_raw, sizeof(RawSensorFrame));
    size_t plen = 1 + sizeof(float) + sizeof(RawSensorFrame);
    uint16_t crc = crc16_ccitt(payload, plen);
    payload[plen]     = static_cast<uint8_t>(crc & 0xFFu);
    payload[plen + 1] = static_cast<uint8_t>((crc >> 8) & 0xFFu);

    uint8_t enc[HilSerialCodec::kMaxFrame];
    size_t enc_len = cobs_encode(payload, plen + 2, enc);

    RawSensorFrame rx_raw{};
    float rx_dt = 0.0f;
    bool got = false;
    for (size_t i = 0; i < enc_len; ++i) {
        if (codec.feed_byte(enc[i], rx_raw, rx_dt)) {
            got = true;
        }
    }
    assert(got);
    assert(fabsf(rx_dt - tx_dt) < 1e-7f);
    assert(fabsf(rx_raw.t_s - tx_raw.t_s) < 1e-6f);
    assert(fabsf(rx_raw.lidar_slant_m - tx_raw.lidar_slant_m) < 1e-6f);
    printf("[PASS] Serial HIL COBS+CRC16 framing roundtrip (%zu encoded bytes)\n", enc_len);
}

int main() {
    test_v62_ik_fk_roundtrip();
    test_vertical_kf3_outlier_rejection();
    test_fsm_safety_interlocks();
    test_hil_cobs_crc_roundtrip();
    printf("ALL C++17 GNC CORE UNIT TESTS PASSED!\n");
    return 0;
}
