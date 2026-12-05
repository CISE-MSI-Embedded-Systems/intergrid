// measure.c: turning raw samples into RMS values.
//
// An AC voltage swings from +17 V to -17 V sixty times a second, so a single
// sample says little. RMS (root mean square) gives one steady number: square
// every sample, average the squares, take the square root. A healthy 12 V
// source reads 12.0. The window is 100 samples = 100 ms = six 60 Hz cycles.

#include "intergrid/intergrid.h"
#include <math.h>

#define IG_FREQUENCY_MIN_AMPLITUDE 0.1 // Minimum AC amplitude required for frequency estimation (V).
#define IG_FREQUENCY_CROSSING_TIMEOUT 0.1 // Maximum time without a rising crossing (s).
#define IG_FREQUENCY_MAX_SAMPLE_GAP 0.005 // Maximum allowed interval between consecutive samples (s).

// Running RMS over the last IG_RMS_WINDOW_SAMPLES samples.
// RMS = sqrt(mean of the squares). Instead of re-adding 100 squares on every
// sample, we keep their sum and only swap the oldest square for the newest.
static inline double rms_update(IgRmsSamples *rms, double sample) {
  if (rms->count == IG_RMS_WINDOW_SAMPLES) {
    double old = rms->samples[rms->index];
    rms->sum_squared -= old * old;
  } else {
    rms->count++;
  }

  rms->samples[rms->index] = sample;
  rms->sum_squared += sample * sample;

  rms->index = (rms->index + 1) % IG_RMS_WINDOW_SAMPLES;

  // Adding and subtracting floating-point numbers millions of times lets tiny
  // rounding errors pile up. Once per trip around the buffer, rebuild the sum
  // from the stored samples so the error can never grow.
  if (rms->index == 0) {
    double sum = 0.0;
    for (int i = 0; i < rms->count; i += 1)
      sum += rms->samples[i] * rms->samples[i];
    rms->sum_squared = sum;
  }

  // Rounding could leave the sum a hair below zero; sqrt() of a negative
  // number is not a number, so clamp it.
  if (rms->sum_squared < 0.0)
    rms->sum_squared = 0.0;

  return sqrt(rms->sum_squared / (double)rms->count);
}

// DC offset (V): mean of the voltage samples in the window.
static inline double dc_offset_update(const IgRmsSamples *samples) {
  if (samples->count == 0) {
    return 0.0;
  }

  double sum = 0.0;

  for (int i = 0; i < samples->count; i += 1) {
    sum += samples->samples[i];
  }

  return sum / (double)samples->count;
}

// Peak-to-peak voltage (V): maximum minus minimum sample.
static inline double vpp_update(const IgRmsSamples *samples) {
  if (samples->count == 0) {
    return 0.0;
  }

  double min = samples->samples[0];
  double max = samples->samples[0];

  for (int i = 1; i < samples->count; i += 1) {
    if (samples->samples[i] < min) {
      min = samples->samples[i];
    }

    if (samples->samples[i] > max) {
      max = samples->samples[i];
    }
  }

  return max - min;
}

// Detects a rising crossing and estimates its time by linear interpolation.
static inline bool rising_crossing_update(IgFrequencyState *state,
                                         double voltage, double time,
                                         double dc_offset,
                                         double *crossing_time) {
  bool crossing = false;

  if (state->has_previous_sample && time > state->previous_time) {
    double previous = state->previous_voltage - dc_offset;
    double current = voltage - dc_offset;

    if (previous < 0.0 && current >= 0.0) {
      double fraction = -previous / (current - previous);

      *crossing_time = state->previous_time +
          fraction * (time - state->previous_time);

      crossing = true;
    }
  }

  state->previous_voltage = voltage;
  state->previous_time = time;
  state->has_previous_sample = true;

  return crossing;
}

// Clears frequency measurements and crossing history.
static inline void frequency_reset(IgMeasurements *m, int line) {
  IgFrequencyState *state = &m->lines_frequency_state[line];

  // Reset the stored samples and crossing timestamps.
  state->previous_voltage = 0.0;
  state->previous_time = 0.0;
  state->last_crossing_time = 0.0;

  state->has_previous_sample = false;
  state->has_previous_crossing = false;

  // Clear outdated measurements and mark them as invalid.
  m->lines_volts_period[line] = 0.0f;
  m->lines_volts_frequency[line] = 0.0f;
  m->lines_frequency_valid[line] = false;
}

// Calculates period and frequency from consecutive rising crossings.
static inline void frequency_update(IgMeasurements *m, int line,
                                    double voltage, double time) {
  IgFrequencyState *state = &m->lines_frequency_state[line];

  // Reject signals with insufficient AC amplitude.
  if (m->lines_volts_amplitude[line] < IG_FREQUENCY_MIN_AMPLITUDE) {
    frequency_reset(m, line);
    return;
  }

  // Reset frequency tracking after invalid sample intervals.
  if (state->has_previous_sample) {
    double sample_interval = time - state->previous_time;

    if (sample_interval <= 0.0 ||
        sample_interval > IG_FREQUENCY_MAX_SAMPLE_GAP) {
      frequency_reset(m, line);
    }
  }

  // Invalidate measurements when rising crossings stop occurring.
  if (state->has_previous_crossing &&
      time - state->last_crossing_time >
          IG_FREQUENCY_CROSSING_TIMEOUT) {
    frequency_reset(m, line);
  }

  double crossing_time = 0.0;

  // Return if no rising crossing is detected.
  if (!rising_crossing_update(state, voltage, time,
                             m->lines_volts_dc_offset[line],
                             &crossing_time)) {
    return;
  }

  // Calculate period and frequency once two crossings are available.
  if (state->has_previous_crossing) {
    double period = crossing_time - state->last_crossing_time;

    // Avoid division by zero or negative periods.
    if (period > 0.0) {
      m->lines_volts_period[line] = period;
      m->lines_volts_frequency[line] = 1.0 / period;
      m->lines_frequency_valid[line] = true;
    }
  }

  // Store the crossing time for the next period calculation.
  state->last_crossing_time = crossing_time;
  state->has_previous_crossing = true;
}

// Called every 1 ms to update measurements, mark full windows,
// and run the protection logic.
void ig_on_sample(Ig *ig, Pf *pf, double time, const float *buf_volts,
                  const float *buf_amps, uint8_t len) {
  // Never write past our arrays, whatever the caller passes.
  if (len > IG_CONFIG_LINES_MAX)
    len = IG_CONFIG_LINES_MAX;

  ig->time = time;

  IgMeasurements *m = &ig->measurements;

  for (int i = 0; i < len; i += 1) {
    m->lines_volts_rms[i] =
        rms_update(&m->lines_volts_rms_samples[i], buf_volts[i]);
    m->lines_amps_rms[i] =
        rms_update(&m->lines_amps_rms_samples[i], buf_amps[i]);

    m->lines_volts_dc_offset[i] =
        dc_offset_update(&m->lines_volts_rms_samples[i]);

    m->lines_volts_vpp[i] =
        vpp_update(&m->lines_volts_rms_samples[i]);

    // Half of Vpp gives the amplitude of a symmetric signal.
    m->lines_volts_amplitude[i] = m->lines_volts_vpp[i] / 2.0f;

    m->lines_ready[i] =
        m->lines_volts_rms_samples[i].count == IG_RMS_WINDOW_SAMPLES;

    // Wait for a full window before estimating frequency.
    if (m->lines_ready[i]) {
      frequency_update(m, i, buf_volts[i], time);
    } else {
      frequency_reset(m, i);
    }
  }
  m->lines_len = len;

  ig_on_protect(ig, pf);
}
