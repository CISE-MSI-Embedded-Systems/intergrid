#include "intergrid/intergrid.h"

#include <math.h>
#include <stdio.h>

#define PI 3.141592653589793
#define SAMPLE_INTERVAL 0.001
#define SIGNAL_FREQUENCY 60.0
#define TEST_SAMPLES 300

// Disable protection to isolate measurement calculations.
void ig_on_protect(Ig *ig, Pf *pf) {
  (void)ig;
  (void)pf;
}

// Compare measured and expected values within a tolerance.
static int check_value(const char *name, double measured,
                       double expected, double tolerance) {
  double error = fabs(measured - expected);

  int passed = error <= tolerance;

  printf("%-12s measured=%8.4f expected=%8.4f error=%8.4f %s\n",
         name, measured, expected, error,
         passed ? "PASS" : "FAIL");

  return passed;
}

// Validate measurements using a signal with known properties.
static int test_signal(const char *name, double amplitude,
                       double dc_offset) {
  Ig ig = {0};

  float volts[1];
  float amps[1] = {0.0f};

  printf("\n--- %s ---\n", name);

  // Generate samples at 1 kHz.
  for (int i = 0; i < TEST_SAMPLES; i += 1) {
    double time = i * SAMPLE_INTERVAL;

    volts[0] = dc_offset +
        amplitude * sin(2.0 * PI * SIGNAL_FREQUENCY * time);

    ig_on_sample(&ig, NULL, time, volts, amps, 1);
  }

  IgMeasurements *m = &ig.measurements;

  // Theoretical values for a sinusoidal signal with DC offset.
  double expected_rms =
      sqrt(amplitude * amplitude / 2.0 + dc_offset * dc_offset);

  double expected_vpp = 2.0 * amplitude;

  // Allow for discrete sampling and floating-point error.
  int passed = 1;

  passed &= check_value("RMS", m->lines_volts_rms[0],
                        expected_rms, 0.01);

  passed &= check_value("Vpp", m->lines_volts_vpp[0],
                        expected_vpp, 0.1);

  passed &= check_value("Amplitude", m->lines_volts_amplitude[0],
                        amplitude, 0.05);

  passed &= check_value("DC offset", m->lines_volts_dc_offset[0],
                        dc_offset, 0.01);

  passed &= check_value("Window ready", m->lines_ready[0],
                        1.0, 0.0);

  return passed;
}

int main(void) {
  int passed = 1;

  passed &= test_signal("Normal AC signal", 16.97056275, 0.0);
  passed &= test_signal("AC signal with DC offset", 10.0, 5.0);
  passed &= test_signal("Constant voltage", 0.0, 5.0);
  passed &= test_signal("Zero voltage", 0.0, 0.0);

  printf("\nVoltage analysis tests: %s\n",
         passed ? "PASS" : "FAIL");

  return passed ? 0 : 1;
}