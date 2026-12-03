#ifndef VEGAPILOT_MATH_UTILS_H
#define VEGAPILOT_MATH_UTILS_H

#include "../common/types.h"

#define VP_MATH_PI_F 3.14159265358979323846f

bool vp_math_f32_is_finite(float value);
vp_result_t vp_math_f32_clamp(float value, float lower, float upper,
                              float *out_value);
vp_result_t vp_math_wrap_pi(float angle_rad, float *out_angle_rad);

vp_vec3f_t vp_vec3f_add(vp_vec3f_t a, vp_vec3f_t b);
vp_vec3f_t vp_vec3f_subtract(vp_vec3f_t a, vp_vec3f_t b);
vp_vec3f_t vp_vec3f_scale(vp_vec3f_t value, float scale);
float vp_vec3f_dot(vp_vec3f_t a, vp_vec3f_t b);
vp_vec3f_t vp_vec3f_cross(vp_vec3f_t a, vp_vec3f_t b);
vp_result_t vp_vec3f_norm(vp_vec3f_t value, float *out_norm);
vp_result_t vp_vec3f_normalize(vp_vec3f_t value, float minimum_norm,
                               vp_vec3f_t *out_unit);

vp_quatf_t vp_quatf_multiply(vp_quatf_t a, vp_quatf_t b);
vp_quatf_t vp_quatf_conjugate(vp_quatf_t value);
float vp_quatf_dot(vp_quatf_t a, vp_quatf_t b);
vp_result_t vp_quatf_normalize(vp_quatf_t value, float minimum_norm,
                               vp_quatf_t *out_unit);
vp_result_t vp_quatf_rotate_vector(vp_quatf_t rotation,
                                   vp_vec3f_t vector,
                                   vp_vec3f_t *out_rotated);
vp_result_t vp_quatf_align_sign(vp_quatf_t reference,
                                vp_quatf_t candidate,
                                vp_quatf_t *out_aligned);

#endif /* VEGAPILOT_MATH_UTILS_H */
