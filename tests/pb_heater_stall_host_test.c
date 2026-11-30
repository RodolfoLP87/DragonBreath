// SPDX-License-Identifier: MIT
// Host test for the stalled-heat latch. Time is accumulated only while the SSR
// is commanded on. A chamber already near the target does not trip. The code is
// a persisted hazard cause, appended after the existing fault codes.
#include "pb_heater.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(expr) do { \
    if (!(expr)) { \
        fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #expr); \
        exit(1); \
    } \
} while (0)

static pb_fault_reason_t step(pb_heater_stall_state_t *st, bool on, float chamber,
                              float target, int64_t now, int64_t window_us,
                              float rise, int64_t cap_us)
{
    return pb_heater_stall_step(st, on, chamber, target, now, window_us, rise,
                                PB_HEATER_STALL_NEAR_C, cap_us);
}

static void test_code_is_appended_and_persisted(void)
{
    CHECK(PB_FAULT_NONE == 0);
    CHECK(PB_FAULT_PTC_OVERTEMP == 1);
    CHECK(PB_FAULT_CHAMBER_OVERTEMP == 2);
    CHECK(PB_FAULT_CHAMBER_SENSOR == 3);
    CHECK(PB_FAULT_PTC_SENSOR == 4);
    CHECK(PB_FAULT_LINK_LOST == 5);
    CHECK(PB_FAULT_PANIC_OFF == 6);
    CHECK(PB_FAULT_INHIBITED == 7);
    CHECK(PB_FAULT_EMERGENCY == 8);
    CHECK(PB_FAULT_NVS_UNREADABLE == 9);
    CHECK(PB_FAULT_STALLED == 10);
    CHECK(PB_FAULT__COUNT == 11);
    CHECK(PB_FAULT_STALLED == PB_FAULT_NVS_UNREADABLE + 1);
    CHECK(strcmp(PB_HEATER_FAULT_STALLED_STR, "heater stalled") == 0);

    pb_fault_reason_t code = PB_FAULT_NONE;
    CHECK(pb_heater_fault_decide(true, false, true, false, 1, PB_FAULT_STALLED, &code));
    CHECK(code == PB_FAULT_STALLED);

    CHECK(pb_heater_combine_faults(PB_FAULT_PTC_OVERTEMP, PB_FAULT_STALLED)
          == PB_FAULT_PTC_OVERTEMP);
    CHECK(pb_heater_combine_faults(PB_FAULT_CHAMBER_OVERTEMP, PB_FAULT_STALLED)
          == PB_FAULT_CHAMBER_OVERTEMP);
    CHECK(pb_heater_combine_faults(PB_FAULT_CHAMBER_SENSOR, PB_FAULT_STALLED)
          == PB_FAULT_CHAMBER_SENSOR);
    CHECK(pb_heater_combine_faults(PB_FAULT_NONE, PB_FAULT_STALLED) == PB_FAULT_STALLED);
    CHECK(pb_heater_combine_faults(PB_FAULT_NONE, PB_FAULT_NONE) == PB_FAULT_NONE);
}

static void test_defaults_and_clamp(void)
{
    CHECK(PB_HEATER_STALL_WINDOW_MS_DEFAULT == 300000u);
    CHECK(PB_HEATER_STALL_WINDOW_MS_MIN == 180000u);
    CHECK(PB_HEATER_STALL_WINDOW_MS_MAX == 600000u);
    CHECK(PB_HEATER_STALL_RISE_C_DEFAULT == 1.0f);
    CHECK(PB_HEATER_STALL_RISE_C_MIN == 0.5f);
    CHECK(PB_HEATER_STALL_RISE_C_MAX == 2.0f);
    CHECK(PB_HEATER_STALL_NEAR_C == 5.0f);
    CHECK(PB_HEATER_STALL_DT_CAP_US == 5000000LL);

    // Worst legal pair still asks for less than the measured covered-U1 climb
    // (~0.014 °C/s): 2 °C / 180 s = 0.0111 °C/s.
    const float worst = PB_HEATER_STALL_RISE_C_MAX
                        / ((float)PB_HEATER_STALL_WINDOW_MS_MIN / 1000.0f);
    CHECK(worst < 0.014f);
    const float typical = PB_HEATER_STALL_RISE_C_DEFAULT
                          / ((float)PB_HEATER_STALL_WINDOW_MS_DEFAULT / 1000.0f);
    CHECK(typical < 0.005f);

    CHECK(pb_heater_clamp_stall_window_ms(0) == PB_HEATER_STALL_WINDOW_MS_MIN);
    CHECK(pb_heater_clamp_stall_window_ms(179999u) == PB_HEATER_STALL_WINDOW_MS_MIN);
    CHECK(pb_heater_clamp_stall_window_ms(900000u) == PB_HEATER_STALL_WINDOW_MS_MAX);
    CHECK(pb_heater_clamp_stall_window_ms(PB_HEATER_STALL_WINDOW_MS_DEFAULT)
          == PB_HEATER_STALL_WINDOW_MS_DEFAULT);

    CHECK(pb_heater_clamp_stall_rise_c(0.0f) == PB_HEATER_STALL_RISE_C_MIN);
    CHECK(pb_heater_clamp_stall_rise_c(0.1f) == PB_HEATER_STALL_RISE_C_MIN);
    CHECK(pb_heater_clamp_stall_rise_c(9.0f) == PB_HEATER_STALL_RISE_C_MAX);
    CHECK(pb_heater_clamp_stall_rise_c(NAN) == PB_HEATER_STALL_RISE_C_DEFAULT);
    CHECK(pb_heater_clamp_stall_rise_c(PB_HEATER_STALL_RISE_C_DEFAULT)
          == PB_HEATER_STALL_RISE_C_DEFAULT);
}

static void test_flat_on_time_trips(void)
{
    pb_heater_stall_state_t st;
    pb_heater_stall_reset(&st);
    const int64_t window = 300000000LL; // 300 s
    const float target = 60.0f;

    CHECK(step(&st, true, 25.0f, target, 0, window, 1.0f, 0) == PB_FAULT_NONE);
    CHECK(step(&st, true, 25.4f, target, window - 1, window, 1.0f, 0) == PB_FAULT_NONE);
    CHECK(step(&st, true, 25.4f, target, (window - 1) + window, window, 1.0f, 0)
          == PB_FAULT_STALLED);
}

static void test_rise_restarts_the_window(void)
{
    pb_heater_stall_state_t st;
    pb_heater_stall_reset(&st);
    const int64_t window = 300000000LL;
    const float target = 60.0f;

    CHECK(step(&st, true, 25.0f, target, 0, window, 1.0f, 0) == PB_FAULT_NONE);
    // Exactly the required rise, one millisecond before the window: no trip,
    // and the baseline moves so the next window starts clean.
    CHECK(step(&st, true, 26.0f, target, window - 1000, window, 1.0f, 0) == PB_FAULT_NONE);
    CHECK(step(&st, true, 26.0f, target, (window - 1000) + (window - 1), window, 1.0f, 0)
          == PB_FAULT_NONE);
    CHECK(step(&st, true, 26.4f, target, (window - 1000) + (window - 1) + window,
               window, 1.0f, 0) == PB_FAULT_STALLED);
}

static void test_off_time_does_not_count(void)
{
    pb_heater_stall_state_t st;
    pb_heater_stall_reset(&st);
    const int64_t window = 300000000LL;
    const float target = 60.0f;
    int64_t t = 0;

    CHECK(step(&st, true, 30.0f, target, t, window, 1.0f, 0) == PB_FAULT_NONE);
    t += 100000000LL; // 100 s on
    CHECK(step(&st, true, 30.2f, target, t, window, 1.0f, 0) == PB_FAULT_NONE);
    t += 500000000LL; // 500 s commanded off (foldback / bang-bang dwell)
    CHECK(step(&st, false, 30.2f, target, t, window, 1.0f, 0) == PB_FAULT_NONE);
    t += 150000000LL; // another 150 s on → 250 s accumulated, not 750 s
    CHECK(step(&st, true, 30.2f, target, t, window, 1.0f, 0) == PB_FAULT_NONE);
    t += 50000000LL;
    CHECK(step(&st, true, 30.2f, target, t, window, 1.0f, 0) == PB_FAULT_STALLED);
}

static void test_near_target_suspends(void)
{
    pb_heater_stall_state_t st;
    pb_heater_stall_reset(&st);
    const int64_t window = 180000000LL;
    const float target = 60.0f;
    const float near = target - PB_HEATER_STALL_NEAR_C;

    CHECK(step(&st, true, 40.0f, target, 0, window, 1.0f, 0) == PB_FAULT_NONE);
    CHECK(step(&st, true, 40.0f, target, window - 1000, window, 1.0f, 0) == PB_FAULT_NONE);
    // Exactly at the near band the gain check drops, even if the SSR stays on.
    CHECK(step(&st, true, near, target, window, window, 1.0f, 0) == PB_FAULT_NONE);
    // Leaving the band starts a fresh window, so the earlier on-time is gone.
    CHECK(step(&st, true, 40.0f, target, window + 1000, window, 1.0f, 0) == PB_FAULT_NONE);
    CHECK(step(&st, true, 40.0f, target, window + 1000 + window - 1, window, 1.0f, 0)
          == PB_FAULT_NONE);
    CHECK(step(&st, true, 40.0f, target, window + 1000 + window - 1 + window,
               window, 1.0f, 0) == PB_FAULT_STALLED);

    // Just outside the band is still supervised. A flat trace there trips.
    pb_heater_stall_reset(&st);
    CHECK(step(&st, true, near - 0.1f, target, 0, window, 1.0f, 0) == PB_FAULT_NONE);
    CHECK(step(&st, true, near - 0.1f, target, window, window, 1.0f, 0) == PB_FAULT_STALLED);
}

static void test_clock_and_bad_config_do_not_false_trip(void)
{
    pb_heater_stall_state_t st;
    pb_heater_stall_reset(&st);
    const int64_t window = 300000000LL;

    CHECK(step(&st, true, 25.0f, 60.0f, 10000000, window, 1.0f, 5000000) == PB_FAULT_NONE);
    // One hour forward counts only the 5 s cap, not the whole gap.
    CHECK(step(&st, true, 25.0f, 60.0f, 10000000 + 3600LL * 1000000LL, window, 1.0f, 5000000)
          == PB_FAULT_NONE);
    // Backwards jump adds nothing.
    CHECK(step(&st, true, 25.0f, 60.0f, 1000000, window, 1.0f, 5000000) == PB_FAULT_NONE);

    CHECK(step(&st, true, NAN, 60.0f, 2000000, window, 1.0f, 0) == PB_FAULT_NONE);
    CHECK(step(&st, true, 25.0f, 0.0f, 3000000, window, 1.0f, 0) == PB_FAULT_NONE);
    CHECK(step(&st, true, 25.0f, 60.0f, 4000000, 0, 1.0f, 0) == PB_FAULT_NONE);
    CHECK(step(&st, false, 25.0f, 60.0f, 9000000, window, 1.0f, 0) == PB_FAULT_NONE);
}

int main(void)
{
    test_code_is_appended_and_persisted();
    test_defaults_and_clamp();
    test_flat_on_time_trips();
    test_rise_restarts_the_window();
    test_off_time_does_not_count();
    test_near_target_suspends();
    test_clock_and_bad_config_do_not_false_trip();
    puts("pb_heater stalled-heat checks: PASS");
    return 0;
}
