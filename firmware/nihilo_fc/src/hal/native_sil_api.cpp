// ==============================================================================
// NIHILO-1 — Native C ABI Wrapper for Python SIL (ctypes DLL / shared library)
// Compiled automatically by Python sim/flight_sim/fc_bridge.py via g++!
// ==============================================================================

#include "../core/flight_computer.hpp"
#include <stdint.h>

#if defined(_WIN32)
  #define NIHILO_API extern "C" __declspec(dllexport)
#else
  #define NIHILO_API extern "C" __attribute__((visibility("default")))
#endif

using namespace nihilo;

NIHILO_API void* nihilo_fc_create(const FlightParams* params) {
    auto* fc = new FlightComputer();
    fc->init(params ? *params : default_flight_params());
    return static_cast<void*>(fc);
}

NIHILO_API void nihilo_fc_destroy(void* handle) {
    delete static_cast<FlightComputer*>(handle);
}

NIHILO_API void nihilo_fc_reset(void* handle) {
    if (!handle) return;
    static_cast<FlightComputer*>(handle)->reset();
}

NIHILO_API void nihilo_fc_default_params(FlightParams* out_params) {
    if (!out_params) return;
    *out_params = default_flight_params();
}

NIHILO_API void nihilo_fc_set_params(void* handle, const FlightParams* params) {
    if (!handle || !params) return;
    static_cast<FlightComputer*>(handle)->params = *params;
}

NIHILO_API void nihilo_fc_step(void* handle, const RawSensorFrame* raw, float dt,
                               ActuatorCmd* out_cmd, NavState* out_nav) {
    if (!handle || !raw || !out_cmd) return;
    auto* fc = static_cast<FlightComputer*>(handle);
    *out_cmd = fc->step(*raw, dt);
    if (out_nav) {
        *out_nav = fc->nav_state();
    }
}

NIHILO_API void nihilo_fc_set_bench_cmd(void* handle, float tvc_p, float tvc_y,
                                        float thr, float fl_x, float fl_y, float fl_r) {
    if (!handle) return;
    static_cast<FlightComputer*>(handle)->set_bench_command(tvc_p, tvc_y, thr, fl_x, fl_y, fl_r);
}

NIHILO_API void nihilo_v62_fk(const FlightParams* params,
                              float horn1_delta_deg, float horn2_delta_deg,
                              float* out_tvc_p_deg, float* out_tvc_y_deg,
                              float* out_heim_deg) {
    FlightParams p = params ? *params : default_flight_params();
    solve_vesper_v62_fk(p, horn1_delta_deg, horn2_delta_deg, out_tvc_p_deg, out_tvc_y_deg, out_heim_deg);
}

NIHILO_API int32_t nihilo_struct_sizes(int32_t* s_raw, int32_t* s_cmd,
                                       int32_t* s_nav, int32_t* s_params) {
    if (s_raw)    *s_raw    = static_cast<int32_t>(sizeof(RawSensorFrame));
    if (s_cmd)    *s_cmd    = static_cast<int32_t>(sizeof(ActuatorCmd));
    if (s_nav)    *s_nav    = static_cast<int32_t>(sizeof(NavState));
    if (s_params) *s_params = static_cast<int32_t>(sizeof(FlightParams));
    return 1;
}
