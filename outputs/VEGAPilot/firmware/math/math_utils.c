#include "math_utils.h"

#include <float.h>
#include <math.h>

static bool vec3_is_finite(const vp_vec3f_t value)
{
    return vp_math_f32_is_finite(value.x) &&
           vp_math_f32_is_finite(value.y) &&
           vp_math_f32_is_finite(value.z);
}

static bool quat_is_finite(const vp_quatf_t value)
{
    return vp_math_f32_is_finite(value.w) &&
           vp_math_f32_is_finite(value.x) &&
           vp_math_f32_is_finite(value.y) &&
           vp_math_f32_is_finite(value.z);
}

bool vp_math_f32_is_finite(const float value)
{
    return isfinite(value) != 0;
}

vp_result_t vp_math_f32_clamp(const float value,
                              const float lower,
                              const float upper,
                              float *out_value)
{
    if (out_value == 0 || !vp_math_f32_is_finite(value) ||
        !vp_math_f32_is_finite(lower) || !vp_math_f32_is_finite(upper) ||
        lower > upper) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    *out_value = value < lower ? lower : (value > upper ? upper : value);
    return VP_RESULT_OK;
}

vp_result_t vp_math_wrap_pi(const float angle_rad, float *out_angle_rad)
{
    float wrapped;

    if (out_angle_rad == 0 || !vp_math_f32_is_finite(angle_rad)) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    wrapped = fmodf(angle_rad, 2.0f * VP_MATH_PI_F);
    if (wrapped >= VP_MATH_PI_F) {
        wrapped -= 2.0f * VP_MATH_PI_F;
    } else if (wrapped < -VP_MATH_PI_F) {
        wrapped += 2.0f * VP_MATH_PI_F;
    }
    if (!vp_math_f32_is_finite(wrapped)) {
        return VP_RESULT_DATA_INVALID;
    }
    *out_angle_rad = wrapped;
    return VP_RESULT_OK;
}

vp_vec3f_t vp_vec3f_add(const vp_vec3f_t a, const vp_vec3f_t b)
{
    const vp_vec3f_t result = {a.x + b.x, a.y + b.y, a.z + b.z};
    return result;
}

vp_vec3f_t vp_vec3f_subtract(const vp_vec3f_t a, const vp_vec3f_t b)
{
    const vp_vec3f_t result = {a.x - b.x, a.y - b.y, a.z - b.z};
    return result;
}

vp_vec3f_t vp_vec3f_scale(const vp_vec3f_t value, const float scale)
{
    const vp_vec3f_t result = {value.x * scale, value.y * scale,
                               value.z * scale};
    return result;
}

float vp_vec3f_dot(const vp_vec3f_t a, const vp_vec3f_t b)
{
    return (a.x * b.x) + (a.y * b.y) + (a.z * b.z);
}

vp_vec3f_t vp_vec3f_cross(const vp_vec3f_t a, const vp_vec3f_t b)
{
    const vp_vec3f_t result = {
        (a.y * b.z) - (a.z * b.y),
        (a.z * b.x) - (a.x * b.z),
        (a.x * b.y) - (a.y * b.x),
    };
    return result;
}

vp_result_t vp_vec3f_norm(const vp_vec3f_t value, float *out_norm)
{
    float maximum;
    float scaled_norm;

    if (out_norm == 0 || !vec3_is_finite(value)) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    maximum = fmaxf(fabsf(value.x), fmaxf(fabsf(value.y), fabsf(value.z)));
    if (maximum == 0.0f) {
        *out_norm = 0.0f;
        return VP_RESULT_OK;
    }
    scaled_norm = sqrtf((value.x / maximum) * (value.x / maximum) +
                        (value.y / maximum) * (value.y / maximum) +
                        (value.z / maximum) * (value.z / maximum));
    *out_norm = maximum * scaled_norm;
    if (!vp_math_f32_is_finite(*out_norm)) {
        return VP_RESULT_DATA_INVALID;
    }
    return VP_RESULT_OK;
}

vp_result_t vp_vec3f_normalize(const vp_vec3f_t value,
                               const float minimum_norm,
                               vp_vec3f_t *out_unit)
{
    float maximum;
    float scaled_norm;
    vp_vec3f_t result;

    if (out_unit == 0 || !vec3_is_finite(value) ||
        !vp_math_f32_is_finite(minimum_norm) || minimum_norm < 0.0f) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    maximum = fmaxf(fabsf(value.x), fmaxf(fabsf(value.y), fabsf(value.z)));
    if (maximum == 0.0f || maximum < minimum_norm / 2.0f) {
        return VP_RESULT_DATA_INVALID;
    }
    scaled_norm = sqrtf((value.x / maximum) * (value.x / maximum) +
                        (value.y / maximum) * (value.y / maximum) +
                        (value.z / maximum) * (value.z / maximum));
    if (maximum * scaled_norm < minimum_norm) {
        return VP_RESULT_DATA_INVALID;
    }
    result.x = (value.x / maximum) / scaled_norm;
    result.y = (value.y / maximum) / scaled_norm;
    result.z = (value.z / maximum) / scaled_norm;
    *out_unit = result;
    return VP_RESULT_OK;
}

vp_quatf_t vp_quatf_multiply(const vp_quatf_t a, const vp_quatf_t b)
{
    const vp_quatf_t result = {
        (a.w * b.w) - (a.x * b.x) - (a.y * b.y) - (a.z * b.z),
        (a.w * b.x) + (a.x * b.w) + (a.y * b.z) - (a.z * b.y),
        (a.w * b.y) - (a.x * b.z) + (a.y * b.w) + (a.z * b.x),
        (a.w * b.z) + (a.x * b.y) - (a.y * b.x) + (a.z * b.w),
    };
    return result;
}

vp_quatf_t vp_quatf_conjugate(const vp_quatf_t value)
{
    const vp_quatf_t result = {value.w, -value.x, -value.y, -value.z};
    return result;
}

float vp_quatf_dot(const vp_quatf_t a, const vp_quatf_t b)
{
    return (a.w * b.w) + (a.x * b.x) + (a.y * b.y) + (a.z * b.z);
}

vp_result_t vp_quatf_normalize(const vp_quatf_t value,
                               const float minimum_norm,
                               vp_quatf_t *out_unit)
{
    float maximum;
    float scaled_norm;
    vp_quatf_t result;

    if (out_unit == 0 || !quat_is_finite(value) ||
        !vp_math_f32_is_finite(minimum_norm) || minimum_norm < 0.0f) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    maximum = fmaxf(fabsf(value.w),
                    fmaxf(fabsf(value.x), fmaxf(fabsf(value.y),
                                                fabsf(value.z))));
    if (maximum == 0.0f || maximum < minimum_norm / 2.0f) {
        return VP_RESULT_DATA_INVALID;
    }
    scaled_norm = sqrtf((value.w / maximum) * (value.w / maximum) +
                        (value.x / maximum) * (value.x / maximum) +
                        (value.y / maximum) * (value.y / maximum) +
                        (value.z / maximum) * (value.z / maximum));
    if (maximum * scaled_norm < minimum_norm) {
        return VP_RESULT_DATA_INVALID;
    }
    result.w = (value.w / maximum) / scaled_norm;
    result.x = (value.x / maximum) / scaled_norm;
    result.y = (value.y / maximum) / scaled_norm;
    result.z = (value.z / maximum) / scaled_norm;
    *out_unit = result;
    return VP_RESULT_OK;
}

vp_result_t vp_quatf_rotate_vector(const vp_quatf_t rotation,
                                   const vp_vec3f_t vector,
                                   vp_vec3f_t *out_rotated)
{
    vp_quatf_t unit_rotation;
    vp_quatf_t pure_vector;
    vp_quatf_t rotated;
    vp_result_t result;

    if (out_rotated == 0 || !vec3_is_finite(vector)) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    result = vp_quatf_normalize(rotation, FLT_MIN, &unit_rotation);
    if (result != VP_RESULT_OK) {
        return result;
    }
    pure_vector.w = 0.0f;
    pure_vector.x = vector.x;
    pure_vector.y = vector.y;
    pure_vector.z = vector.z;
    rotated = vp_quatf_multiply(
        vp_quatf_multiply(unit_rotation, pure_vector),
        vp_quatf_conjugate(unit_rotation));
    if (!quat_is_finite(rotated)) {
        return VP_RESULT_DATA_INVALID;
    }
    out_rotated->x = rotated.x;
    out_rotated->y = rotated.y;
    out_rotated->z = rotated.z;
    return VP_RESULT_OK;
}

vp_result_t vp_quatf_align_sign(const vp_quatf_t reference,
                                const vp_quatf_t candidate,
                                vp_quatf_t *out_aligned)
{
    vp_quatf_t unit_reference;
    vp_quatf_t unit_candidate;
    float dot;
    if (out_aligned == 0 || !quat_is_finite(reference) ||
        !quat_is_finite(candidate)) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (vp_quatf_normalize(reference, FLT_MIN, &unit_reference) !=
            VP_RESULT_OK ||
        vp_quatf_normalize(candidate, FLT_MIN, &unit_candidate) !=
            VP_RESULT_OK) {
        return VP_RESULT_DATA_INVALID;
    }
    dot = vp_quatf_dot(unit_reference, unit_candidate);
    if (!vp_math_f32_is_finite(dot)) {
        return VP_RESULT_DATA_INVALID;
    }
    *out_aligned = dot < 0.0f
                       ? (vp_quatf_t){-candidate.w, -candidate.x,
                                      -candidate.y, -candidate.z}
                       : candidate;
    return VP_RESULT_OK;
}
