#include "intergrid/intergrid.h"

#include <math.h>
#include <stdio.h>

#define PI 3.141592653589793
#define SAMPLE_INTERVAL 0.001
#define TEST_SAMPLES 500
#define FREQUENCY_TOLERANCE 0.1
#define PERIOD_TOLERANCE 0.00005

// Disable protection to isolate frequency measurements.
void ig_on_protect(Ig *ig, Pf *pf) {
  (void)ig;
  (void)pf;
}

// Compare measured and expected values within a tolerance.
static int check_value(const char *name, double measured,
                       double expected, double tolerance) {
  double error = fabs(measured - expected);
  int passed = error <= tolerance;

  printf("%-12s measured=%10.6f expected=%10.6f error=%10.6f %s\n",
         name, measured, expected, error,
         passed ? "PASS" : "FAIL");

  return passed;
}

// Send one voltage sample to the measurement system.
static void send_sample(Ig *ig, double time, double voltage) {
  float volts[1] = {(float)voltage};
  float amps[1] = {0.0f};

  ig_on_sample(ig, NULL, time, volts, amps, 1);
}

// Generate samples while preserving measurement state and time.
static void generate_signal(Ig *ig, double *time, double frequency,
                            double amplitude, double dc_offset,
                            int samples) {
  for (int i = 0; i < samples; i += 1) {
    double voltage = dc_offset +
        amplitude * sin(2.0 * PI * frequency * (*time));

    send_sample(ig, *time, voltage);

    *time += SAMPLE_INTERVAL;
  }
}

// Validate period, frequency and measurement validity.
static int check_frequency(Ig *ig, double expected_frequency,
                           bool expected_valid) {
  IgMeasurements *m = &ig->measurements;

  double expected_period = expected_valid ?
      1.0 / expected_frequency : 0.0;

  int passed = 1;

  passed &= check_value("Frequency",
                        m->lines_volts_frequency[0],
                        expected_frequency,
                        FREQUENCY_TOLERANCE);

  passed &= check_value("Period",
                        m->lines_volts_period[0],
                        expected_period,
                        PERIOD_TOLERANCE);

  passed &= check_value("Valid",
                        m->lines_frequency_valid[0],
                        expected_valid, 0.0);

  return passed;
}

// Validate frequency estimation using a known input signal.
static int test_signal(const char *name, double frequency,
                       double amplitude, double dc_offset,
                       bool expected_valid) {
  Ig ig = {0};
  double time = 0.0;

  printf("\n--- %s ---\n", name);

  generate_signal(&ig, &time, frequency, amplitude,
                  dc_offset, TEST_SAMPLES);

  double expected_frequency = expected_valid ?
      frequency : 0.0;

  return check_frequency(&ig, expected_frequency, expected_valid);
}

// Verify that frequency becomes invalid and recovers after signal loss.
static int test_signal_recovery(void) {
  Ig ig = {0};
  double time = 0.0;
  int passed = 1;

  printf("\n--- Signal interruption and recovery ---\n");

  // Establish a valid 60 Hz measurement.
  generate_signal(&ig, &time, 60.0, 12.0 * sqrt(2.0),
                  0.0, TEST_SAMPLES);

  printf("\nBefore interruption:\n");
  passed &= check_frequency(&ig, 60.0, true);

  // Remove the AC signal long enough to clear the sample window.
  generate_signal(&ig, &time, 0.0, 0.0,
                  0.0, TEST_SAMPLES);

  printf("\nDuring interruption:\n");
  passed &= check_frequency(&ig, 0.0, false);

  // Restore the original signal.
  generate_signal(&ig, &time, 60.0, 12.0 * sqrt(2.0),
                  0.0, TEST_SAMPLES);

  printf("\nAfter restoration:\n");
  passed &= check_frequency(&ig, 60.0, true);

  return passed;
}

// Verify that a long sampling gap resets frequency tracking.
static int test_sampling_gap(void) {
  Ig ig = {0};
  double time = 0.0;
  int passed = 1;

  printf("\n--- Sampling interruption ---\n");

  generate_signal(&ig, &time, 60.0, 12.0 * sqrt(2.0),
                  0.0, TEST_SAMPLES);

  printf("\nBefore sampling gap:\n");
  passed &= check_frequency(&ig, 60.0, true);

  // Introduce a gap greater than the allowed sample interval.
  time += 0.02;

  generate_signal(&ig, &time, 60.0, 12.0 * sqrt(2.0),
                  0.0, 1);

  printf("\nAfter sampling gap:\n");
  passed &= check_frequency(&ig, 0.0, false);

  // Resume normal sampling.
  generate_signal(&ig, &time, 60.0, 12.0 * sqrt(2.0),
                  0.0, TEST_SAMPLES);

  printf("\nAfter sampling resumes:\n");
  passed &= check_frequency(&ig, 60.0, true);

  return passed;
}

// Verify that repeated timestamps invalidate frequency tracking.
static int test_invalid_timestamp(void) {
  Ig ig = {0};
  double time = 0.0;
  int passed = 1;

  printf("\n--- Invalid timestamp ---\n");

  generate_signal(&ig, &time, 60.0, 12.0 * sqrt(2.0),
                  0.0, TEST_SAMPLES);

  printf("\nBefore repeated timestamp:\n");
  passed &= check_frequency(&ig, 60.0, true);

  // Repeat the timestamp of the previous sample.
  double repeated_time =
      ig.measurements.lines_frequency_state[0].previous_time;

  send_sample(&ig, repeated_time, 0.0);

  printf("\nAfter repeated timestamp:\n");
  passed &= check_frequency(&ig, 0.0, false);

  return passed;
}

// Keep amplitude above the threshold without producing periodic crossings.
static int test_missing_crossings(void) {
  Ig ig = {0};
  double time = 0.0;
  int passed = 1;

  printf("\n--- Missing crossings ---\n");

  generate_signal(&ig, &time, 60.0, 12.0 * sqrt(2.0),
                  0.0, TEST_SAMPLES);

  printf("\nBefore crossings stop:\n");
  passed &= check_frequency(&ig, 60.0, true);

  // A decreasing ramp retains Vpp but has no sustained rising crossings.
  for (int i = 0; i < TEST_SAMPLES; i += 1) {
    send_sample(&ig, time, 20.0 - 0.02 * i);
    time += SAMPLE_INTERVAL;
  }

  printf("\nAfter crossings stop:\n");
  passed &= check_frequency(&ig, 0.0, false);

  return passed;
}

int main(void) {
  int passed = 1;

  passed &= test_signal("Normal AC signal",
                        60.0, 12.0 * sqrt(2.0), 0.0, true);

  passed &= test_signal("50 Hz AC signal",
                        50.0, 10.0, 0.0, true);

  passed &= test_signal("AC signal with DC offset",
                        60.0, 10.0, 5.0, true);

  passed &= test_signal("Zero voltage",
                        0.0, 0.0, 0.0, false);

  passed &= test_signal("Constant voltage",
                        0.0, 0.0, 5.0, false);

  passed &= test_signal("Insufficient amplitude",
                        60.0, 0.05, 0.0, false);

  passed &= test_signal_recovery();
  passed &= test_sampling_gap();
  passed &= test_invalid_timestamp();
  passed &= test_missing_crossings();

  printf("\nFrequency analysis tests: %s\n",
         passed ? "PASS" : "FAIL");

  return passed ? 0 : 1;
}
