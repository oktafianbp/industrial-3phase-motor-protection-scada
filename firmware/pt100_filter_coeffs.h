/* Auto-generated static IIR filter coefficients for MAX31865 PT100 (2 Hz poll) */
#ifndef PT100_FILTER_COEFFS_H
#define PT100_FILTER_COEFFS_H

#define PT100_SAMPLE_HZ 2.0f
#define PT100_CUTOFF_HZ 0.25f
#define PT100_GLITCH_DEBOUNCE_SAMPLES 6
static const float PT100_IIR_B[3] = {0.09763107f, 0.19526215f, 0.09763107f};
static const float PT100_IIR_A[3] = {1.00000000f, -0.94280904f, 0.33333333f};

#endif /* PT100_FILTER_COEFFS_H */
