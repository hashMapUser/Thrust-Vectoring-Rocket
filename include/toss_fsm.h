#pragma once

// ============================================================
//  toss_fsm.h — the flight state machine, rebuilt for a hand toss
//
//  src/toss_fsm.cpp compiles src/flight_sm.cpp a second time, with its
//  functions renamed toss_fsm_* and only the thresholds scaled down — every
//  line of transition logic is the flight code's own. Bench test T
//  (bench_test.cpp) drives it with the real sensors.
//
//  Bench build only — platformio.ini keeps toss_fsm.cpp out of the
//  flight, flight_sim and finned builds.
// ============================================================

#include "flight_sm.h"

// Same behaviour as the fsm_*() of the same name in flight_sm.h.
void     toss_fsm_init(FlightSM *fsm);
void     toss_fsm_update(FlightSM *fsm, float accel_up_g, float velocity_ms, float accel_mag_g,
                         float gyro_rate_dps, float altitude_m, float baro_alt_m, bool imu_valid);
void     toss_fsm_set_armed(FlightSM *fsm, bool armed);
void     toss_fsm_reset_climb_ref(FlightSM *fsm);
bool     toss_fsm_state_changed(FlightSM *fsm);
uint32_t toss_fsm_time_in_state(const FlightSM *fsm);

namespace toss {

// The toss values of the scaled thresholds, for test T to print beside
// the flight values (bench_test.cpp sees the flight ones via flight_sm.h).
extern const uint32_t LAUNCH_CONFIRM_MS_TOSS;
extern const float    MIN_FLIGHT_VELOCITY_MS_TOSS;
extern const uint32_t COAST_APOGEE_MIN_MS_TOSS;
extern const float    APOGEE_BARO_DROP_M_TOSS;
extern const uint32_t APOGEE_TIMEOUT_FROM_LAUNCH_MS_TOSS;

}  // namespace toss
