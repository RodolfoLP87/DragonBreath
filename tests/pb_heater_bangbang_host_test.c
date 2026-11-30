// SPDX-License-Identifier: MIT
// Host test for bang-bang chamber regulation: 1 °C hysteresis plus a minimum
// SSR on-time and off-time. The command is strictly full-on or full-off.
#include "pb_heater.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define CHECK(expr) do { \
    if (!(expr)) { \
        fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #expr); \
        exit(1); \
    } \
} while (0)

static void test_defaults_and_clamp(void)
{
    CHECK(PB_HEATER_BB_MIN_ON_MS_DEFAULT == 30000u);
    CHECK(PB_HEATER_BB_MIN_OFF_MS_DEFAULT == 30000u);
    CHECK(PB_HEATER_BB_MIN_DWELL_MS_MIN == 10000u);
    CHECK(PB_HEATER_BB_MIN_DWELL_MS_MAX == 120000u);
    CHECK(PB_HEATER_BB_MIN_DWELL_MS_MIN > 0u);
    CHECK(PB_HEATER_BB_MIN_ON_MS_DEFAULT >= PB_HEATER_BB_MIN_DWELL_MS_MIN);
    CHECK(PB_HEATER_BB_MIN_ON_MS_DEFAULT <= PB_HEATER_BB_MIN_DWELL_MS_MAX);
    CHECK(PB_HEATER_BB_MIN_OFF_MS_DEFAULT >= PB_HEATER_BB_MIN_DWELL_MS_MIN);
    CHECK(PB_HEATER_BB_MIN_OFF_MS_DEFAULT <= PB_HEATER_BB_MIN_DWELL_MS_MAX);

    CHECK(pb_heater_clamp_bb_dwell_ms(0) == PB_HEATER_BB_MIN_DWELL_MS_MIN);
    CHECK(pb_heater_clamp_bb_dwell_ms(1) == PB_HEATER_BB_MIN_DWELL_MS_MIN);
    CHECK(pb_heater_clamp_bb_dwell_ms(999999u) == PB_HEATER_BB_MIN_DWELL_MS_MAX);
    CHECK(pb_heater_clamp_bb_dwell_ms(PB_HEATER_BB_MIN_ON_MS_DEFAULT)
          == PB_HEATER_BB_MIN_ON_MS_DEFAULT);
    CHECK(pb_heater_clamp_bb_dwell_ms(PB_HEATER_BB_MIN_DWELL_MS_MIN)
          == PB_HEATER_BB_MIN_DWELL_MS_MIN);
    CHECK(pb_heater_clamp_bb_dwell_ms(PB_HEATER_BB_MIN_DWELL_MS_MAX)
          == PB_HEATER_BB_MIN_DWELL_MS_MAX);
}

static void test_hysteresis_band(void)
{
    const float target = 60.0f;
    // Below target - 1 °C turns on. Exactly one degree under holds the previous
    // demand: the band is open at the bottom.
    CHECK(pb_heater_bangbang_intent(false, target - PB_HEATER_HYSTERESIS_C - 0.01f, target));
    CHECK(!pb_heater_bangbang_intent(false, target - PB_HEATER_HYSTERESIS_C, target));
    CHECK(pb_heater_bangbang_intent(true, target - 0.5f, target));
    CHECK(!pb_heater_bangbang_intent(false, target - 0.5f, target));
    CHECK(!pb_heater_bangbang_intent(true, target, target));
    CHECK(!pb_heater_bangbang_intent(true, target + 2.0f, target));
}

static void test_min_on_and_min_off(void)
{
    pb_heater_bb_dwell_t dwell;
    pb_heater_bb_dwell_reset(&dwell);
    const int64_t on_us = 30000000;
    const int64_t off_us = 30000000;

    // The first decision follows the chamber immediately. A session does not
    // sit through a minimum-off delay before it is allowed to heat.
    CHECK(pb_heater_bb_dwell_step(&dwell, true, 0, on_us, off_us));

    // Intent dropped, but the on-dwell has not elapsed: SSR stays fully on.
    CHECK(pb_heater_bb_dwell_step(&dwell, false, 10000000, on_us, off_us));
    CHECK(pb_heater_bb_dwell_step(&dwell, false, 29999999, on_us, off_us));
    // Exactly at the minimum, the off request is honored.
    CHECK(!pb_heater_bb_dwell_step(&dwell, false, 30000000, on_us, off_us));

    // Intent returned, but the off-dwell has not elapsed: SSR stays fully off.
    CHECK(!pb_heater_bb_dwell_step(&dwell, true, 40000000, on_us, off_us));
    CHECK(!pb_heater_bb_dwell_step(&dwell, true, 59999999, on_us, off_us));
    CHECK(pb_heater_bb_dwell_step(&dwell, true, 60000000, on_us, off_us));
}

static void test_hold_is_not_a_maximum(void)
{
    pb_heater_bb_dwell_t dwell;
    pb_heater_bb_dwell_reset(&dwell);
    const int64_t dwell_us = 30000000;
    CHECK(pb_heater_bb_dwell_step(&dwell, true, 0, dwell_us, dwell_us));
    // Ten minutes of uninterrupted demand stays on. Minimum on-time never
    // forces a cycle, so this is not PWM.
    for (int i = 1; i <= 1200; i++) {
        bool on = pb_heater_bb_dwell_step(&dwell, true, (int64_t)i * 500000, dwell_us, dwell_us);
        CHECK(on);
    }
}

static void test_backwards_clock_does_not_release_early(void)
{
    pb_heater_bb_dwell_t dwell;
    pb_heater_bb_dwell_reset(&dwell);
    const int64_t dwell_us = 30000000;
    CHECK(pb_heater_bb_dwell_step(&dwell, true, 10000000, dwell_us, dwell_us));
    CHECK(pb_heater_bb_dwell_step(&dwell, false, 20000000, dwell_us, dwell_us));
    // Timer jumped backwards. The on-dwell restarts; it must not expire.
    CHECK(pb_heater_bb_dwell_step(&dwell, false, 1000000, dwell_us, dwell_us));
    CHECK(pb_heater_bb_dwell_step(&dwell, false, 20000000, dwell_us, dwell_us));
}

static void test_safety_inhibit_is_immediate_and_not_pwm(void)
{
    pb_heater_bb_dwell_t dwell;
    pb_heater_bb_dwell_reset(&dwell);
    const int64_t dwell_us = 30000000;

    CHECK(pb_heater_bangbang_command(&dwell, true, false, 0, dwell_us, dwell_us));
    // Foldback / local cut forces the SSR fully off during the minimum on-time.
    CHECK(!pb_heater_bangbang_command(&dwell, true, true, 5000000, dwell_us, dwell_us));
    // Releasing the cut does not impose a minimum off-time. The dwell still
    // wants heat, so the SSR returns fully on.
    CHECK(pb_heater_bangbang_command(&dwell, true, false, 6000000, dwell_us, dwell_us));

    int command = pb_heater_bangbang_command(&dwell, true, false, 7000000, dwell_us, dwell_us);
    CHECK(command == 0 || command == 1);
    CHECK(command == 1);
}

static void test_regulation_uses_smoothed_samples(void)
{
    // The 5-sample average is the process variable. A hotter instantaneous
    // sample must not move the bang-bang decision while a finite average exists.
    CHECK(pb_heater_local_regulation_c(62.0f, 58.0f) == 58.0f);
    CHECK(pb_heater_local_regulation_c(58.0f, NAN) == 58.0f);

    const float target = 60.0f;
    float regulated = pb_heater_local_regulation_c(target + 5.0f, target - 2.0f);
    CHECK(pb_heater_bangbang_intent(false, regulated, target));

    // The same hot instantaneous sample still trips the chamber cutoff. Safety
    // does not consult the average.
    CHECK(pb_heater_eval_trip(true, 40.0f, true, PB_HEATER_CHAMBER_MAX_C, false, false)
          == PB_FAULT_CHAMBER_OVERTEMP);
    CHECK(pb_heater_local_regulation_c(PB_HEATER_CHAMBER_MAX_C, 60.0f) == 60.0f);
}

int main(void)
{
    test_defaults_and_clamp();
    test_hysteresis_band();
    test_min_on_and_min_off();
    test_hold_is_not_a_maximum();
    test_backwards_clock_does_not_release_early();
    test_safety_inhibit_is_immediate_and_not_pwm();
    test_regulation_uses_smoothed_samples();
    puts("pb_heater bang-bang dwell checks: PASS");
    return 0;
}
