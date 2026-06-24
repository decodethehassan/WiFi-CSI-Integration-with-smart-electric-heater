/**
 * @file hd_doppler.h
 * @brief 16-point DFT on a 1-Hz ring of motion_z values → breathing and
 *        micro-motion band energy features.
 *
 * Why this matters
 * ----------------
 * A person sitting still (reading, sleeping) produces almost no bin-to-bin
 * amplitude change per frame.  But breathing creates a PERIODIC fluctuation
 * in the motion signal at 0.15–0.35 Hz, and unconscious micro-movements
 * create energy at 0.35–0.5 Hz.  A 16-point DFT on the last 16 seconds of
 * 1-Hz motion data captures both bands reliably.
 *
 * DFT bin frequencies at fs=1 Hz, N=16:
 *   bin k → f = k/16 Hz
 *   bin 0 : 0 Hz (DC — ignored)
 *   bins 2–5  : 0.125–0.3125 Hz  → breathing band
 *   bins 6–8  : 0.375–0.5 Hz    → micro-motion / fast breathing
 *   (Nyquist = 0.5 Hz at 1-Hz sampling)
 *
 * Memory: HD_DOP_WIN floats = 64 bytes.
 */
#pragma once
#include "hd_config.h"

/* ---- Bin groupings (inclusive) ----------------------------------------- */
#define HD_DOP_BREATH_LO   2    /* 0.125 Hz */
#define HD_DOP_BREATH_HI   5    /* 0.3125 Hz */
#define HD_DOP_MICRO_LO    6    /* 0.375 Hz  */
#define HD_DOP_MICRO_HI    8    /* 0.5 Hz    */

/* ---- API --------------------------------------------------------------- */

void hd_doppler_init(void);
void hd_doppler_reset(void);

/**
 * @brief Push one 1-second motion_z mean into the ring and update features.
 *        Call once per second at the 1-second window boundary.
 *
 * @param mz_mean_1s   1-second mean of motion_z (the "mz_mean" from win_acc).
 * @param out_breath   Output: total power in breathing band.   May be NULL.
 * @param out_micro    Output: total power in micro-motion band. May be NULL.
 */
void hd_doppler_update(float mz_mean_1s,
                       float *out_breath,
                       float *out_micro);

/** Returns true once at least HD_DOP_WIN/2 samples have been collected. */
int hd_doppler_fill(void);
