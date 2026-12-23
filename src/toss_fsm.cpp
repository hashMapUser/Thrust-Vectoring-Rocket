// ============================================================
//  toss_fsm.cpp — src/flight_sm.cpp, compiled again for bench test T
//
//  A thrown flight computer goes up ~2 m at ~6 m/s and is airborne about
//  1.2 s. The flight gates below can never pass on that (they're sized so
//  that handling on the ground can't pass them either), so only they are
//  scaled. Everything else — pad rest, the launch accel threshold and
//  bump rejection, burnout, velocity/baro/timeout apogee and its order,
//  APOGEE -> MAIN, landing — is the flight code and the flight values.
//
//  Toss timeline these are sized for: throw stroke ~0.2 s at ~3-4 g,
//  release at ~6 m/s, apex ~0.6 s later, ~1.8 m above the release point.
// ============================================================

#define LAUNCH_ACCEL_MS                50     // flight 100  — a quick throw is over 1.8 g for ~100-200 ms
#define LAUNCH_ALT_DELTA_M             0.5f   // flight 2.0  — the whole toss is ~2 m
#define MIN_FLIGHT_VELOCITY_MS         2.0f   // flight 10.0 — release speed ~6 m/s
#define COAST_APOGEE_MIN_MS            100    // flight 500  — coast to apex is only ~0.5 s
#define APOGEE_BARO_DROP_M             0.3f   // flight 3.0  — it only falls ~2 m before the catch
#define APOGEE_TIMEOUT_FROM_LAUNCH_MS  2000   // flight 7000 — it's in your hand again by ~1.5 s

// Every public function is renamed toss_fsm_*, so this copy links next to
// the untouched fsm_*() the rest of the bench build uses. (A namespace
// doesn't work: the types are shared, so argument-dependent lookup finds
// both copies and the calls are ambiguous.) The renames cover the header's
// declarations too, so the whole translation unit agrees.
#define fsm_init                  toss_fsm_init
#define fsm_update                toss_fsm_update
#define fsm_set_armed             toss_fsm_set_armed
#define fsm_set_launch_baseline   toss_fsm_set_launch_baseline
#define fsm_set_pad_rest_baseline toss_fsm_set_pad_rest_baseline
#define fsm_resume                toss_fsm_resume
#define fsm_abort                 toss_fsm_abort
#define fsm_state_changed         toss_fsm_state_changed
#define fsm_time_in_state         toss_fsm_time_in_state

#include "flight_sm.cpp"        // the flight code, verbatim
#include "toss_fsm.h"           // extern declarations, so the constants below link

namespace toss {
const uint32_t LAUNCH_ACCEL_MS_TOSS               = LAUNCH_ACCEL_MS;
const float    LAUNCH_ALT_DELTA_M_TOSS            = LAUNCH_ALT_DELTA_M;
const float    MIN_FLIGHT_VELOCITY_MS_TOSS        = MIN_FLIGHT_VELOCITY_MS;
const uint32_t COAST_APOGEE_MIN_MS_TOSS           = COAST_APOGEE_MIN_MS;
const float    APOGEE_BARO_DROP_M_TOSS            = APOGEE_BARO_DROP_M;
const uint32_t APOGEE_TIMEOUT_FROM_LAUNCH_MS_TOSS = APOGEE_TIMEOUT_FROM_LAUNCH_MS;
}  // namespace toss
