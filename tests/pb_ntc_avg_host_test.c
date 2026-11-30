// SPDX-License-Identifier: MIT
// Host test for the chamber NTC moving average used as the regulation process
// variable. Open/short classification stays on the instantaneous sample.
#include "pb_ntc.h"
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

static void test_window_and_mean(void)
{
    CHECK(PB_NTC_AVG_WINDOW == 5);

    pb_ntc_avg_t avg;
    pb_ntc_avg_reset(&avg);
    CHECK(isnan(pb_ntc_avg_mean(&avg)));

    CHECK(pb_ntc_avg_push(&avg, 20.0f) == 20.0f);
    CHECK(pb_ntc_avg_push(&avg, 30.0f) == 25.0f);

    pb_ntc_avg_reset(&avg);
    const float primed[5] = { 10.0f, 20.0f, 30.0f, 40.0f, 50.0f };
    float mean = 0.0f;
    for (int i = 0; i < 5; i++) mean = pb_ntc_avg_push(&avg, primed[i]);
    CHECK(fabsf(mean - 30.0f) < 1e-4f);

    // The oldest sample (10) drops out. Mean of 20,30,40,50,60 is 40.
    mean = pb_ntc_avg_push(&avg, 60.0f);
    CHECK(fabsf(mean - 40.0f) < 1e-4f);
    CHECK(fabsf(pb_ntc_avg_mean(&avg) - 40.0f) < 1e-4f);
}

static void test_spike_is_diluted(void)
{
    pb_ntc_avg_t avg;
    pb_ntc_avg_reset(&avg);
    float mean = 0.0f;
    for (int i = 0; i < 4; i++) mean = pb_ntc_avg_push(&avg, 20.0f);
    mean = pb_ntc_avg_push(&avg, 40.0f);
    // A one-sample spike must not become the regulated temperature.
    CHECK(fabsf(mean - 24.0f) < 1e-4f);
    CHECK(mean < 40.0f);
}

static void test_non_finite_does_not_enter_the_window(void)
{
    pb_ntc_avg_t avg;
    pb_ntc_avg_reset(&avg);
    CHECK(pb_ntc_avg_push(&avg, 21.0f) == 21.0f);
    float mean = pb_ntc_avg_push(&avg, NAN);
    CHECK(mean == 21.0f);
    CHECK(pb_ntc_avg_mean(&avg) == 21.0f);
}

static void test_regulation_follows_average_safety_uses_instant(void)
{
    pb_ntc_avg_t avg;
    pb_ntc_avg_reset(&avg);
    for (int i = 0; i < 5; i++) pb_ntc_avg_push(&avg, 50.0f);
    float smoothed = pb_ntc_avg_mean(&avg);
    float instant = 90.0f;

    CHECK(pb_heater_local_regulation_c(instant, smoothed) == 50.0f);
    // An open/short (or an over-temp) decision is made from the instant sample,
    // even when the average still looks nominal.
    CHECK(pb_heater_eval_trip(true, 40.0f, false, NAN, true, false)
          == PB_FAULT_CHAMBER_SENSOR);
    CHECK(pb_heater_eval_trip(true, 40.0f, true, instant, false, false)
          == PB_FAULT_CHAMBER_OVERTEMP);
    CHECK(pb_ntc_classify(0xFFF, 3.29f) == PB_NTC_OPEN);
    CHECK(pb_ntc_classify(0x00, 0.0f) == PB_NTC_SHORT);
}

int main(void)
{
    test_window_and_mean();
    test_spike_is_diluted();
    test_non_finite_does_not_enter_the_window();
    test_regulation_follows_average_safety_uses_instant();
    puts("pb_ntc moving-average checks: PASS");
    return 0;
}
