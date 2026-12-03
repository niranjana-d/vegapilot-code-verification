#include <assert.h>
#include <math.h>

#include "math_utils.h"

static void test_scalar_helpers(void)
{
    float value;
    assert(vp_math_f32_clamp(3.0f, -1.0f, 2.0f, &value) == VP_RESULT_OK);
    assert(value == 2.0f);
    assert(vp_math_f32_clamp(NAN, -1.0f, 2.0f, &value) ==
           VP_RESULT_INVALID_ARGUMENT);
    assert(vp_math_wrap_pi(3.0f * VP_MATH_PI_F, &value) == VP_RESULT_OK);
    assert(fabsf(value + VP_MATH_PI_F) < 0.00001f);
    assert(vp_math_wrap_pi(3.0e38f, &value) == VP_RESULT_OK);
    assert(vp_math_f32_is_finite(value));
}

static void test_vector_helpers(void)
{
    const vp_vec3f_t a = {1.0f, 0.0f, 0.0f};
    const vp_vec3f_t b = {0.0f, 1.0f, 0.0f};
    const vp_vec3f_t cross = vp_vec3f_cross(a, b);
    vp_vec3f_t unit;
    float norm;

    assert(cross.x == 0.0f && cross.y == 0.0f && cross.z == 1.0f);
    assert(vp_vec3f_norm((vp_vec3f_t){3.0f, 4.0f, 0.0f}, &norm) ==
           VP_RESULT_OK);
    assert(fabsf(norm - 5.0f) < 0.00001f);
    assert(vp_vec3f_normalize((vp_vec3f_t){0.0f, 3.0f, 4.0f}, 0.1f,
                              &unit) == VP_RESULT_OK);
    assert(fabsf(unit.y - 0.6f) < 0.00001f);
    assert(fabsf(unit.z - 0.8f) < 0.00001f);
    assert(vp_vec3f_normalize((vp_vec3f_t){0.0f, 0.0f, 0.0f}, 0.1f,
                              &unit) == VP_RESULT_DATA_INVALID);
}

static void test_quaternion_helpers(void)
{
    const vp_quatf_t identity = {1.0f, 0.0f, 0.0f, 0.0f};
    const float half_angle = VP_MATH_PI_F / 4.0f;
    const vp_quatf_t quarter_turn = {cosf(half_angle), 0.0f, 0.0f,
                                     sinf(half_angle)};
    const vp_vec3f_t vector = {1.0f, 0.0f, 0.0f};
    vp_vec3f_t rotated;
    vp_quatf_t unit;
    vp_quatf_t aligned;

    assert(vp_quatf_normalize((vp_quatf_t){0.0f, 0.0f, 0.0f, 0.0f},
                              0.0001f, &unit) == VP_RESULT_DATA_INVALID);
    assert(vp_quatf_rotate_vector(quarter_turn, vector, &rotated) ==
           VP_RESULT_OK);
    assert(fabsf(rotated.x) < 0.00001f);
    assert(fabsf(rotated.y - 1.0f) < 0.00001f);
    assert(fabsf(rotated.z) < 0.00001f);
    assert(vp_quatf_align_sign(identity,
                               (vp_quatf_t){-1.0f, 0.0f, 0.0f, 0.0f},
                               &aligned) == VP_RESULT_OK);
    assert(aligned.w == 1.0f);
}

int main(void)
{
    test_scalar_helpers();
    test_vector_helpers();
    test_quaternion_helpers();
    return 0;
}
