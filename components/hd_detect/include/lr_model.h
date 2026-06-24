// Auto-generated Logistic Regression (binary) model
// 1 = OCCUPIED, 0 = NOT_OCCUPIED
// H-6 fix: arrays moved to lr_model_data.c to avoid duplicate copies per TU.
// L-5 fix: LR_FEATURE_NAMES removed (unused).

#pragma once

#include <stdint.h>
#include <math.h>
#define LR_NUM_FEATURES 9

/* H-6 fix: extern declarations — definitions in lr_model_data.c */
extern const float LR_SCALER_MEAN[LR_NUM_FEATURES];
extern const float LR_SCALER_SCALE[LR_NUM_FEATURES];
extern const float LR_WEIGHTS[LR_NUM_FEATURES];
extern const float LR_BIAS;

static inline float lr_sigmoid(float x) {
  if (x >= 0.0f) {
    float z = expf(-x);
    return 1.0f / (1.0f + z);
  } else {
    float z = expf(x);
    return z / (1.0f + z);
  }
}

static inline float lr_predict_prob_occupied(const float* x) {
  float z = LR_BIAS;
  for (int i = 0; i < LR_NUM_FEATURES; ++i) {
    float xn = (x[i] - LR_SCALER_MEAN[i]) / LR_SCALER_SCALE[i];
    z += LR_WEIGHTS[i] * xn;
  }
  return lr_sigmoid(z);
}
