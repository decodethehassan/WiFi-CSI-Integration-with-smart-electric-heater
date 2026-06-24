/**
 * @file lr_model_data.c
 * @brief Logistic Regression model data — moved from lr_model.h (H-6 fix).
 *
 * Previously these arrays were static in the header, causing each .c file
 * that included lr_model.h to get its own copy, wasting flash.
 */
#include "lr_model.h"

const float LR_SCALER_MEAN[LR_NUM_FEATURES] = {
  -2.196978852f, 1982.931118f, 880.2592145f, -64632.5426f, -0.8773413897f, 882.9166163f, 1.758308157f, 883.2755287f, -1.333534743f
};

const float LR_SCALER_SCALE[LR_NUM_FEATURES] = {
  307.9818037f, 489.7581771f, 261.3739618f, 2438.707031f, 113.9248231f, 114.7182665f, 37.02455561f, 70.45833702f, 281.6979547f
};

const float LR_WEIGHTS[LR_NUM_FEATURES] = {
  -0.06806583762f, 0.07781291611f, -0.05132007124f, 0.09366388087f, -0.07940683356f, 0.06843406352f, 0.2028991855f, -0.8073989866f, -0.04011439898f
};

const float LR_BIAS = -0.07673525366f;
