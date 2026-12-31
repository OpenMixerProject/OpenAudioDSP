/* SPDX-License-Identifier: MIT */
#ifndef SHARC_DSP_H
#define SHARC_DSP_H
#ifdef __cplusplus
extern "C" {
#endif
void sharc_vec_add_f(const float *, const float *, float *, int);
void sharc_vec_sub_f(const float *, const float *, float *, int);
void sharc_vec_mul_f(const float *, const float *, float *, int);
void sharc_vec_scale_f(const float *, float, float *, int);
void sharc_vec_offset_f(const float *, float, float *, int);
void sharc_biquad_trans_pm_f(float *, const float __pm *, float *, int, int);
void sharc_biquad_df2_f(const float *, float *, int, const float *, float *, int);
void sharc_biquad_f(const float *, float *, int, const float *, float *, int);
void sharc_fft_twiddles(float *, int);
void sharc_fft_f(float *, int, const float *);
void sharc_window_hann_f(float *, int, int);
#ifdef __cplusplus
}
#endif
#endif
