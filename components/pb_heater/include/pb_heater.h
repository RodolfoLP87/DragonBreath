// SPDX-License-Identifier: MIT
// pb_heater — chamber heater control with defense-in-depth over-temp safety.
//
// Hardware backstops that exist REGARDLESS of this firmware (see docs/SAFETY.md):
//   1. Bonded thermal cutoff in the PTC's mains lead (opens on element over-temp,
//      upstream of the SSR — covers a welded-shut SSR).
//   2. PTC ceramic self-limiting (Curie point) — cannot thermally run away.
// This component is the third (soft) layer: correct set-point control + an
// element/chamber over-temp cutoff + a comms-loss watchdog.
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <math.h>
#include "esp_err.h"

// Machine-readable fault cause. Persisted across reboot as a u8 (see
// pb_heater_load_fault); a live free-form reason string (pb_heater_fault_reason)
// carries session detail that is NOT persisted. Append new causes at the END so
// the persisted numeric codes stay stable across firmware versions.
typedef enum {
    PB_FAULT_NONE = 0,
    PB_FAULT_PTC_OVERTEMP,        // element over-temp cutoff
    PB_FAULT_CHAMBER_OVERTEMP,    // chamber over-temp cutoff
    PB_FAULT_CHAMBER_SENSOR,      // chamber thermistor open/short/uninit while armed
    PB_FAULT_PTC_SENSOR,          // PTC thermistor open/short/uninit while armed
    PB_FAULT_LINK_LOST,           // comms-loss watchdog while heating
    PB_FAULT_PANIC_OFF,           // front-panel long-press panic-off
    PB_FAULT_INHIBITED,           // permanent inhibit (reboot-only)
    PB_FAULT_EMERGENCY,           // generic external emergency_off trip
    PB_FAULT_NVS_UNREADABLE,      // boot fail-safe: persisted fault state unreadable
    PB_FAULT_STALLED,             // heater commanded on, chamber did not rise
    PB_FAULT__COUNT               // sentinel: any stored code >= this is treated as
                                  // corrupt and mapped to a generic latched fault
} pb_fault_reason_t;

// Stable API text for PB_FAULT_STALLED. pb_heater.c's fault table uses this
// macro so the persisted cause and the host test share one string.
#define PB_HEATER_FAULT_STALLED_STR "heater stalled"

// Read-only control telemetry for diagnostics and hardware validation. These
// values describe DragonBreath's product-owned control path; dc_pid remains a
// board-neutral math primitive with no knowledge of approach limits, safety
// governors, or the physical SSR.
typedef enum {
    PB_HEATER_CONSTRAINT_OFF = 0,
    PB_HEATER_CONSTRAINT_NONE,
    PB_HEATER_CONSTRAINT_APPROACH_LIMIT,
    PB_HEATER_CONSTRAINT_TARGET_REACHED,
    PB_HEATER_CONSTRAINT_LOCAL_FOLDBACK,
    PB_HEATER_CONSTRAINT_ELEMENT_FOLDBACK,
    PB_HEATER_CONSTRAINT_PID_ERROR,
} pb_heater_constraint_t;

typedef struct {
    // PID output after DragonBreath's active approach limit (normalized 0..1).
    float commanded_duty;
    // Product-owned maximum duty for the current temperature error (0..1).
    float approach_limit;
    pb_heater_constraint_t constraint;
} pb_heater_telemetry_t;

// Chamber-control method. BANGBANG is the v1.1.15 hysteresis on/off drive (the
// default); PID is the v1.1.16 dc_pid path with the near-target approach cap.
// Both keep every safety layer (over-temp/sensor/comms trips, local + element
// foldback); only the duty decision differs. Selectable so both can be tested.
typedef enum {
    PB_HEATER_METHOD_BANGBANG = 0,   // v1.1.15 — default
    PB_HEATER_METHOD_PID      = 1,   // v1.1.16 — opt-in
} pb_heater_method_t;

// Pure fail-safe decision for the boot-time fault restore (pb_heater_load_fault),
// inline so it can be host-tested without an NVS backend. Given the outcome of
// reading the persisted latch/code, decides whether to come up latched and with
// which code:
//   - namespace/key never written (fresh device)  -> NOT latched.
//   - a genuine read error (open or latch read)    -> FAIL SAFE: latch, NVS_UNREADABLE.
//   - a readable latch flag == 1                   -> latched with the stored code;
//       an out-of-range/NONE stored code is corrupt -> latch anyway (PB_FAULT_EMERGENCY).
// open_ok / latch_read_ok are false ONLY on a real error (the not-found cases are
// signalled separately via ns_not_found / latch_not_found).
static inline bool pb_heater_fault_decide(bool open_ok, bool ns_not_found,
                                          bool latch_read_ok, bool latch_not_found,
                                          uint8_t latch_val, uint8_t code_val,
                                          pb_fault_reason_t *out_code)
{
    pb_fault_reason_t code = PB_FAULT_NONE;
    bool latched = false;
    if (ns_not_found || latch_not_found) {
        latched = false;                                   // fresh device / never latched
    } else if (!open_ok || !latch_read_ok) {
        latched = true; code = PB_FAULT_NVS_UNREADABLE;    // can't read -> fail safe
    } else if (latch_val) {
        latched = true;
        code = (code_val < PB_FAULT__COUNT && code_val != PB_FAULT_NONE)
               ? (pb_fault_reason_t)code_val : PB_FAULT_EMERGENCY;   // corrupt code -> generic
    }
    if (out_code) *out_code = code;
    return latched;
}

// --- Safety limits ----------------------------------------------------------
// Fixed hardware-safety cutoffs — NEVER user-configurable.
#define PB_HEATER_PTC_CUTOFF_C   105.0f   // element over-temp -> force off (stock parity)
#define PB_HEATER_CHAMBER_MAX_C  85.0f    // chamber over-temp -> force off
#define PB_HEATER_HYSTERESIS_C   1.0f

// When regulation uses a remote/printer chamber sensor, the local chamber NTC can
// be much hotter because it sits in DragonBreath's outlet/near-heater airflow. Keep
// that local region below a non-latching SOFT ceiling instead of relying on the 85 C
// emergency trip as normal control. This limiter applies only while an external
// control temperature is active; local-sensor regulation is unchanged.
#define PB_HEATER_LOCAL_FOLDBACK_CUT_C     72.0f
#define PB_HEATER_LOCAL_FOLDBACK_RESUME_C  67.0f

// Pure hysteresis helper for the local thermal limiter. A bad local read holds the
// previous state; the fail-closed sensor-fault path in pb_heater_eval_trip() remains
// authoritative while armed.
static inline bool pb_heater_local_foldback_cut(bool chamber_ok, float chamber_c,
                                                 bool prev_cut)
{
    if (!chamber_ok) return prev_cut;
    if (chamber_c >= PB_HEATER_LOCAL_FOLDBACK_CUT_C) return true;
    if (chamber_c < PB_HEATER_LOCAL_FOLDBACK_RESUME_C) return false;
    return prev_cut;
}
// Soft element-temperature FOLDBACK, a layer strictly BELOW the hard cutoff: it holds
// the PTC element just under the 105 C trip so a marginal/hot install can reach set-point
// instead of tripping and needing a manual clear. It never adds heat and never delays the
// hard cutoff — if the element still reaches PB_HEATER_PTC_CUTOFF_C (welded SSR, runaway,
// sensor issue) the latching trip fires exactly as before.
//
// Implemented as a HYSTERESIS hard-cut rather than a proportional duty ramp: a linear
// ramp (full power at 100 C -> 0 only at 105 C) proved too gentle on a hot-running board
// — ~50% duty at 102-103 C kept feeding the element so it ratcheted up to ~104.8 C (just
// shy of the 105 C watchdog) with no real cool-down between the fast on/off ticks. The
// hysteresis instead forces the SSR FULLY OFF at the cut point and keeps it off until the
// element cools below the resume point, giving a genuine cool-down cycle and capping the
// peak with margin. The thresholds are PER BOARD VARIANT (selected by the Rref strap, see
// pb_ntc_rref_kohm()): the 33 kOhm (V1.0) board runs the element hotter / ratchets, so it
// gets a lower, more conservative cut; the 82 kOhm (V1.0.1) board tops out cooler and can
// hold a higher cut without approaching 105. Both stay below the 105 C hard cutoff.
#define PB_HEATER_PTC_FOLDBACK_CUT_82K_C     102.0f   // 82k board: element >= this -> cut
#define PB_HEATER_PTC_FOLDBACK_RESUME_82K_C   99.0f   //           hold off until below this
#define PB_HEATER_PTC_FOLDBACK_CUT_33K_C      99.0f   // 33k board: element >= this -> cut
#define PB_HEATER_PTC_FOLDBACK_RESUME_33K_C   96.0f   //           hold off until below this

// Resolve the foldback cut/resume thresholds for a board's Rref (kOhm). The 33 kOhm
// variant (incl. a floating strap defaulted to 33k) gets the conservative pair; anything
// else uses the 82 kOhm pair (the higher, more permissive default).
static inline void pb_heater_foldback_thresholds(int rref_kohm, float *cut_c, float *resume_c)
{
    if (rref_kohm == 33) { *cut_c = PB_HEATER_PTC_FOLDBACK_CUT_33K_C; *resume_c = PB_HEATER_PTC_FOLDBACK_RESUME_33K_C; }
    else                 { *cut_c = PB_HEATER_PTC_FOLDBACK_CUT_82K_C; *resume_c = PB_HEATER_PTC_FOLDBACK_RESUME_82K_C; }
}

// Optional user override of the foldback CUT (advanced setting; see the settable API
// below). The resume point always trails the cut by one hysteresis band. The override
// is bounded well under the fixed 105 C hard cutoff, so it can never defeat over-temp
// protection — it only shifts where the SOFT foldback engages. 0 = "auto" (use the
// board's per-Rref default from pb_heater_foldback_thresholds).
#define PB_HEATER_PTC_FOLDBACK_BAND_C   3.0f    // resume = cut - band
#define PB_HEATER_FB_CUT_MIN_C          90.0f
#define PB_HEATER_FB_CUT_MAX_C         104.0f   // < 105 hard cutoff, always

// Resolve the EFFECTIVE cut/resume: a positive user override wins (resume = cut - band),
// otherwise fall back to the board's per-Rref default. Pure/inline for host testing.
static inline void pb_heater_effective_foldback(float user_cut_c, int rref_kohm,
                                                 float *cut_c, float *resume_c)
{
    if (user_cut_c > 0.0f) { *cut_c = user_cut_c; *resume_c = user_cut_c - PB_HEATER_PTC_FOLDBACK_BAND_C; }
    else                     pb_heater_foldback_thresholds(rref_kohm, cut_c, resume_c);
}

// Pure element-foldback hysteresis, inline so it is host-testable without hardware.
// Returns whether to FORCE the SSR off this tick given the element temperature, whether
// its reading is valid, the previous cut-latch state, and the board's cut/resume points:
//   ptc >= cut_c               -> cut  (true)
//   ptc <  resume_c            -> allow (false)
//   resume_c <= ptc < cut_c    -> hold the previous state (the hysteresis band)
//   reading not OK             -> hold the previous state (a bad read is owned by the
//                                 sensor-fault trip / hard cutoff, not by the foldback)
static inline bool pb_heater_foldback_cut(bool ptc_ok, float ptc_c, bool prev_cut,
                                          float cut_c, float resume_c)
{
    if (!ptc_ok)            return prev_cut;
    if (ptc_c >= cut_c)     return true;
    if (ptc_c <  resume_c)  return false;
    return prev_cut;
}
// Settable set-point ceiling: default + absolute cap + floor. Raising the
// production cap above 70 C is a separate hw-validation item (80 C leaves only
// 5 C below the fixed 85 C chamber trip — not enough margin without measured
// worst-case lag/overshoot), so ABS_MAX stays at 70.
#define PB_HEATER_MAX_TARGET_C_DEFAULT  70.0f
#define PB_HEATER_ABS_MAX_TARGET_C      70.0f
#define PB_HEATER_MIN_TARGET_C          30.0f
// Comms deadman: no controller for this long while heating -> latch off. Runtime-
// configurable within [MIN, MAX]; never disabled or extended beyond MAX (5 min).
#define PB_HEATER_COMMS_TIMEOUT_MS_DEFAULT  (5 * 60 * 1000)
#define PB_HEATER_COMMS_TIMEOUT_MS_MIN      (10 * 1000)
#define PB_HEATER_COMMS_TIMEOUT_MS_MAX      (5 * 60 * 1000)
// Residual-heat cooldown-purge "cool down to" temperature: after heat ran, the fan
// keeps running until the chamber + PTC drop below this, then stops. Raise it for a
// hot room where the sensors can't reach the default (else the fan runs forever).
// This is a comfort/wear setting, NOT a safety cutoff — fault airflow and the fixed
// over-temp trips are independent.
#define PB_HEATER_COOL_RELEASE_C_DEFAULT    40.0f
#define PB_HEATER_COOL_RELEASE_MIN_C        30.0f
#define PB_HEATER_COOL_RELEASE_MAX_C        65.0f

// Pure safety-trip decision for pb_heater_tick(), inline so the fail-closed
// priority ordering can be host-tested without the ADC/SSR/RTOS backend. Given the
// freshest per-channel sensor reads (status-OK flags + instantaneous °C), whether a
// target is armed, and whether the comms deadman has expired, returns the fault the
// tick must latch — or PB_FAULT_NONE if it is safe to run the control loop. The
// order is load-bearing and MUST stay identical to pb_heater_tick():
//   1. PTC over-temp     — only trusted when the PTC sensor reads valid
//   2. chamber over-temp — only trusted when the chamber sensor reads valid
//   3. armed + chamber sensor NOT ok -> fail-closed (blind heater)
//   4. armed + PTC sensor NOT ok     -> fail-closed (unmonitored element)
//   5. armed + comms deadman expired -> link-lost watchdog
// The over-temp cutoffs fire regardless of `armed`; the sensor-fault and comms
// trips are gated on `armed` (an idle heater with a disconnected sensor is not a
// hazard). A non-OK sensor also means its temperature is NAN — the `*_ok` gate on
// each over-temp check keeps a NAN comparison from ever masking a real trip.
static inline pb_fault_reason_t pb_heater_eval_trip(
    bool ptc_ok, float ptc_c, bool chamber_ok, float chamber_c,
    bool armed, bool link_expired)
{
    if (ptc_ok && ptc_c >= PB_HEATER_PTC_CUTOFF_C)          return PB_FAULT_PTC_OVERTEMP;
    if (chamber_ok && chamber_c >= PB_HEATER_CHAMBER_MAX_C) return PB_FAULT_CHAMBER_OVERTEMP;
    if (armed && !chamber_ok)                               return PB_FAULT_CHAMBER_SENSOR;
    if (armed && !ptc_ok)                                   return PB_FAULT_PTC_SENSOR;
    if (armed && link_expired)                              return PB_FAULT_LINK_LOST;
    return PB_FAULT_NONE;
}

// Instant safety outranks a stalled-heat result from the same tick. Over-temp,
// a failed sensor, and the comms watchdog latch with their own cause; stall is
// only the cause when those checks are clear.
static inline pb_fault_reason_t pb_heater_combine_faults(pb_fault_reason_t safety,
                                                         pb_fault_reason_t stall)
{
    if (safety != PB_FAULT_NONE) return safety;
    return stall;
}

// Local chamber temperature used for set-point regulation. A finite smoothed
// sample wins; the instantaneous sample is the fallback before the average has
// a reading. Over-temp and open/short detection do not call this.
static inline float pb_heater_local_regulation_c(float instant_c, float smoothed_c)
{
    if (isfinite(smoothed_c)) return smoothed_c;
    return instant_c;
}

// Bang-bang minimum SSR dwell. The floor stops a 500 ms tick from chattering the
// relay; it cannot be configured to zero. The ceiling bounds how long a met
// target can be held on after the chamber has already arrived. Defaults match
// the PID window: the covered-chamber time constant is minutes, so 30 s of
// extra on-time is a fraction of a degree at the measured ~0.014 °C/s climb.
#define PB_HEATER_BB_MIN_ON_MS_DEFAULT   30000u
#define PB_HEATER_BB_MIN_OFF_MS_DEFAULT  30000u
#define PB_HEATER_BB_MIN_DWELL_MS_MIN    10000u
#define PB_HEATER_BB_MIN_DWELL_MS_MAX    120000u

static inline uint32_t pb_heater_clamp_bb_dwell_ms(uint32_t ms)
{
    if (ms < PB_HEATER_BB_MIN_DWELL_MS_MIN) return PB_HEATER_BB_MIN_DWELL_MS_MIN;
    if (ms > PB_HEATER_BB_MIN_DWELL_MS_MAX) return PB_HEATER_BB_MIN_DWELL_MS_MAX;
    return ms;
}

// 1 °C hysteresis. Inside the band the previous demand is held.
static inline bool pb_heater_bangbang_intent(bool prev_intent, float regulation_c,
                                              float target_c)
{
    if (regulation_c < (target_c - PB_HEATER_HYSTERESIS_C)) return true;
    if (regulation_c >= target_c) return false;
    return prev_intent;
}

// Regulation demand after the minimum on/off dwell. This is the demand only;
// a safety inhibit must still be able to force the SSR off (see
// pb_heater_bangbang_command). The first sample follows `heat_intent`
// immediately so a new session is not delayed by the minimum off-time. A
// backwards clock restarts the dwell and holds the current demand.
typedef struct {
    bool initialized;
    bool drive;
    int64_t since_us;
} pb_heater_bb_dwell_t;

static inline void pb_heater_bb_dwell_reset(pb_heater_bb_dwell_t *st)
{
    if (!st) return;
    st->initialized = false;
    st->drive = false;
    st->since_us = 0;
}

static inline bool pb_heater_bb_dwell_step(pb_heater_bb_dwell_t *st, bool heat_intent,
                                           int64_t now_us, int64_t min_on_us,
                                           int64_t min_off_us)
{
    if (!st) return false;
    if (min_on_us < 0) min_on_us = 0;
    if (min_off_us < 0) min_off_us = 0;
    if (!st->initialized) {
        st->initialized = true;
        st->drive = heat_intent;
        st->since_us = now_us;
        return st->drive;
    }
    if (now_us < st->since_us) {
        st->since_us = now_us;
        return st->drive;
    }
    const int64_t elapsed = now_us - st->since_us;
    bool next = st->drive;
    if (st->drive) {
        if (!heat_intent && elapsed >= min_on_us) next = false;
    } else if (heat_intent && elapsed >= min_off_us) {
        next = true;
    }
    if (next != st->drive) {
        st->drive = next;
        st->since_us = now_us;
    }
    return st->drive;
}

// Full-on or full-off SSR command. `safety_inhibited` (element or local
// foldback) forces off immediately and does not start a minimum-off dwell, so
// a cut cannot be extended by the anti-chatter timer. Never a duty cycle.
static inline bool pb_heater_bangbang_command(pb_heater_bb_dwell_t *st, bool heat_intent,
                                              bool safety_inhibited, int64_t now_us,
                                              int64_t min_on_us, int64_t min_off_us)
{
    const bool demand = pb_heater_bb_dwell_step(st, heat_intent, now_us, min_on_us, min_off_us);
    return demand && !safety_inhibited;
}

// Stalled-heat detector. While the SSR is commanded on, below the near-target
// band, the chamber must rise by `rise_c` within `window_us` of accumulated
// on-time. Off time (bang-bang dwell, PID off-portion, element foldback) does
// not count and does not erase progress. Reaching the near band drops the
// window so a loss-limited settle is not a fault. One sample's dt is capped so
// a single clock gap cannot complete the window.
//
// Defaults are set for a Snapmaker U1 with the official cover, where a
// foldback-limited climb runs about 0.014 °C/s. 1 °C in 300 s of actual on-time
// is roughly a quarter of that rate, so a flat heater trips and a slow healthy
// chamber does not. The most sensitive legal pair (2 °C in 180 s) is still
// under 0.014 °C/s. The 5 °C near band matches the chamber verify_heater
// example and the M191 release margin: inside it, the gain check pauses.
#define PB_HEATER_STALL_WINDOW_MS_DEFAULT  300000u
#define PB_HEATER_STALL_WINDOW_MS_MIN      180000u
#define PB_HEATER_STALL_WINDOW_MS_MAX      600000u
#define PB_HEATER_STALL_RISE_C_DEFAULT     1.0f
#define PB_HEATER_STALL_RISE_C_MIN         0.5f
#define PB_HEATER_STALL_RISE_C_MAX         2.0f
#define PB_HEATER_STALL_NEAR_C             5.0f
#define PB_HEATER_STALL_DT_CAP_US          5000000LL

static inline uint32_t pb_heater_clamp_stall_window_ms(uint32_t ms)
{
    if (ms < PB_HEATER_STALL_WINDOW_MS_MIN) return PB_HEATER_STALL_WINDOW_MS_MIN;
    if (ms > PB_HEATER_STALL_WINDOW_MS_MAX) return PB_HEATER_STALL_WINDOW_MS_MAX;
    return ms;
}

static inline float pb_heater_clamp_stall_rise_c(float rise_c)
{
    if (!isfinite(rise_c)) return PB_HEATER_STALL_RISE_C_DEFAULT;
    if (rise_c < PB_HEATER_STALL_RISE_C_MIN) return PB_HEATER_STALL_RISE_C_MIN;
    if (rise_c > PB_HEATER_STALL_RISE_C_MAX) return PB_HEATER_STALL_RISE_C_MAX;
    return rise_c;
}

typedef struct {
    bool have_time;
    int64_t last_us;
    bool watching;
    float baseline_c;
    int64_t on_us;
} pb_heater_stall_state_t;

static inline void pb_heater_stall_reset(pb_heater_stall_state_t *st)
{
    if (!st) return;
    st->have_time = false;
    st->last_us = 0;
    st->watching = false;
    st->baseline_c = 0.0f;
    st->on_us = 0;
}

static inline pb_fault_reason_t pb_heater_stall_step(
    pb_heater_stall_state_t *st, bool commanded_on, float chamber_c, float target_c,
    int64_t now_us, int64_t window_us, float rise_c, float near_c, int64_t dt_cap_us)
{
    if (!st) return PB_FAULT_NONE;

    int64_t dt = 0;
    if (st->have_time && now_us >= st->last_us) {
        dt = now_us - st->last_us;
        if (dt_cap_us > 0 && dt > dt_cap_us) dt = dt_cap_us;
    }
    st->last_us = now_us;
    st->have_time = true;

    if (!commanded_on || !isfinite(chamber_c) || !isfinite(target_c) || target_c <= 0.0f
        || !isfinite(rise_c) || rise_c <= 0.0f || window_us <= 0)
        return PB_FAULT_NONE;

    if (isfinite(near_c) && chamber_c >= (target_c - near_c)) {
        st->watching = false;
        st->on_us = 0;
        return PB_FAULT_NONE;
    }

    if (!st->watching) {
        st->watching = true;
        st->baseline_c = chamber_c;
        st->on_us = 0;
        return PB_FAULT_NONE;
    }

    st->on_us += dt;
    if (chamber_c >= st->baseline_c + rise_c) {
        st->baseline_c = chamber_c;
        st->on_us = 0;
        return PB_FAULT_NONE;
    }
    if (st->on_us >= window_us) return PB_FAULT_STALLED;
    return PB_FAULT_NONE;
}

// Bring up the SSR GPIO in a guaranteed-OFF state. Call before anything can
// request heat. Idempotent.
esp_err_t pb_heater_init(void);

// Set the desired chamber temperature (clamped to the runtime ceiling returned
// by pb_heater_get_max_target_c(), never above PB_HEATER_ABS_MAX_TARGET_C).
// 0 (or below) disables heating. Returns:
//   ESP_OK             - accepted
//   ESP_ERR_INVALID_ARG   - non-finite (NaN/Inf) target, rejected
//   ESP_ERR_INVALID_STATE - a positive target while a safety fault is latched
//                           (clear it with pb_heater_clear_fault first); maps to
//                           HTTP 409. Heat is never queued behind a fault latch.
esp_err_t pb_heater_set_target_c(float target_c);
float pb_heater_get_target_c(void);

// Copy one lock-consistent diagnostic snapshot. This is observational only and
// has no effect on PID state, watchdogs, leases, or heater output.
void pb_heater_get_telemetry(pb_heater_telemetry_t *out);
const char *pb_heater_constraint_str(pb_heater_constraint_t constraint);

// Optional external chamber measurement used ONLY for set-point regulation.
// Pass NAN to fall back to the local chamber NTC. The local chamber NTC and PTC
// remain authoritative for over-temperature trips, sensor-fault detection, and
// all other safety decisions regardless of this value.
void pb_heater_set_control_chamber_c(float temp_c);

// --- Runtime-configurable, persisted settings (pb_heater is the sole owner) ---
// Load persisted settings from NVS (namespace app_nvs). MUST be called AFTER
// nvs_init() — pb_heater_init() only sets conservative defaults (nvs isn't up
// yet). Values are clamped on read.
void  pb_heater_load_config(void);
// Restore a persisted fault latch from NVS. MUST be called AFTER nvs_init() and
// BEFORE the control task / HTTP API are exposed, so a device that latched off
// before a power cycle comes back up heater-OFF and commands-inhibited rather than
// silently ready to heat. Fail-safe: if the persisted state cannot be read
// reliably it latches a generic fault (PB_FAULT_NVS_UNREADABLE). A namespace that
// was never written (fresh device) is NOT a fault.
void  pb_heater_load_fault(void);
// Settable set-point ceiling. Setter clamps to [MIN_TARGET_C, ABS_MAX_TARGET_C],
// persists it, and pulls a live target down if it now exceeds the cap.
esp_err_t pb_heater_set_max_target_c(float max_c);
float     pb_heater_get_max_target_c(void);
// Comms deadman timeout. Setter clamps to [MS_MIN, MS_MAX] (never disabled or
// extended past 5 min) and persists it.
esp_err_t pb_heater_set_comms_timeout_ms(uint32_t ms);
uint32_t  pb_heater_get_comms_timeout_ms(void);
// Cooldown-purge "cool down to" temperature. Setter clamps to
// [COOL_RELEASE_MIN_C, COOL_RELEASE_MAX_C] and persists it. Read by pb_policy's
// residual-heat purge (pb_purge_decide).
esp_err_t pb_heater_set_cool_release_c(float c);
float     pb_heater_get_cool_release_c(void);
// Advanced: user override of the element-foldback CUT temperature. Setter clamps a
// positive value to [FB_CUT_MIN_C, FB_CUT_MAX_C] and persists it; pass <= 0 to clear
// the override and return to the board's per-Rref default. Getter returns the raw
// stored value (0 = auto). The resume point always trails by one hysteresis band.
esp_err_t pb_heater_set_fb_cut_c(float c);
float     pb_heater_get_fb_cut_c(void);

// Select the chamber-control method (persisted). Default is BANGBANG (v1.1.15);
// PID (v1.1.16) is opt-in. A change takes effect on the next control tick and
// resets the newly selected path's history so it starts clean.
esp_err_t          pb_heater_set_method(pb_heater_method_t method);
pb_heater_method_t pb_heater_get_method(void);

// Bang-bang minimum SSR on/off time. Setters clamp to
// [BB_MIN_DWELL_MS_MIN, BB_MIN_DWELL_MS_MAX] and persist. The command stays
// full on or full off; these timers are not a PWM period.
esp_err_t pb_heater_set_bb_min_on_ms(uint32_t ms);
uint32_t  pb_heater_get_bb_min_on_ms(void);
esp_err_t pb_heater_set_bb_min_off_ms(uint32_t ms);
uint32_t  pb_heater_get_bb_min_off_ms(void);

// Stalled-heat window and required rise. Setters clamp to the ranges above and
// persist. The near-target band (PB_HEATER_STALL_NEAR_C) is fixed. A trip
// latches PB_FAULT_STALLED through the same persisted hazard path as over-temp.
esp_err_t pb_heater_set_stall_window_ms(uint32_t ms);
uint32_t  pb_heater_get_stall_window_ms(void);
esp_err_t pb_heater_set_stall_rise_c(float rise_c);
float     pb_heater_get_stall_rise_c(void);

// Feed the comms watchdog: call whenever a live controller link is confirmed
// (Moonraker connected, or a fresh command). If not called within
// pb_heater_get_comms_timeout_ms() while heating, the heater latches off.
void pb_heater_notify_link_alive(void);

// Periodic control tick (call at ~2 Hz). Reads the local chamber + PTC temps and
// enforces every safety cutoff from those instantaneous samples. Set-point
// regulation uses the smoothed local chamber temperature (or the optional
// external chamber temperature when one is supplied). Bang-bang drives the SSR
// fully on or fully off with a minimum dwell; PID time-proportioning is opt-in
// and is still on/off segments, not phase-angle PWM. The TRIAC blower is not
// driven here.
void pb_heater_tick(void);

// Immediate, latching shutoff. Clears the target and latches off. Heat stays off
// until pb_heater_clear_fault() is called AND the condition has cleared.
// CONTROL-TASK ONLY: it writes the SSR GPIO directly, so calling it from another
// task would break the single-SSR-writer invariant. Off-task callers use
// pb_heater_request_panic_off() instead.
void pb_heater_emergency_off(const char *reason);

// Latch the heater off from ANY task without touching the SSR GPIO. Sets the
// same latch/target/reason as emergency_off but leaves the physical drop to the
// next pb_heater_tick() (control task), so the single-writer invariant holds.
// Used by the front-panel long-press ("panic-off"). To minimize the drop
// latency, wake the control task immediately after calling this.
void pb_heater_request_panic_off(const char *reason);

// Explicitly clear a latched safety fault (over-temp / sensor fault / comms loss).
// Setting a new target does NOT auto-clear it — this is a deliberate reset. The
// next tick re-evaluates safety and re-latches if the fault still holds. Also
// clears the persisted latch in NVS. Returns:
//   ESP_OK                - cleared (and the NVS clear committed)
//   ESP_ERR_INVALID_STATE - a permanent inhibit is latched (not clearable)
//   other                 - the RAM latch was cleared but persisting the clear
//                           FAILED (so it would return on reboot); callers should
//                           surface this (HTTP 500) rather than report success.
esp_err_t pb_heater_clear_fault(void);

// PERMANENT inhibit: force the heater off and refuse all heat until reboot. Unlike
// a latched fault this is NOT clearable by pb_heater_clear_fault()/API clear_fault —
// only a power cycle lifts it. Use for conditions under which the heater must
// never run again this boot (e.g. the control-loop watchdog could not be armed,
// so a hung loop would go undetected). Reports as a fault in API v2 state.
void pb_heater_inhibit(const char *reason);

// True once pb_heater_inhibit() has been called (reboot-only).
bool pb_heater_is_inhibited(void);

// True if a safety trip has latched the heater off (needs an explicit clear).
bool pb_heater_is_faulted(void);

// The reason string from the most recent trip (NULL if none / after clear). This
// is live session detail and is NOT persisted; after a reboot-restored latch it
// reflects the canonical string for the persisted code.
const char *pb_heater_fault_reason(void);

// The machine-readable cause of the current latch (PB_FAULT_NONE if not faulted).
// Stable across firmware versions and survives a reboot, unlike the reason string.
pb_fault_reason_t pb_heater_fault_code(void);

// Canonical, stable string for a fault code (never NULL; out-of-range -> generic).
const char *pb_heater_fault_str(pb_fault_reason_t code);

// True if the SSR is currently commanded on (momentary time-proportion state).
bool pb_heater_is_on(void);

// True in "heat mode": a target is armed and no fault is latched. Steady across
// the SSR's time-proportion cycling — use this (not pb_heater_is_on) for the fan/LED.
bool pb_heater_heat_mode(void);
