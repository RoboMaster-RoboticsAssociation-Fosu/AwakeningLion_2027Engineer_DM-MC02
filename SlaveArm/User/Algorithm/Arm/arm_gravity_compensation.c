/**
 ******************************************************************************
 * @file    arm_gravity_compensation.c
 * @brief   Gravity torque model adapted to calibrated mechanism angles.
 ******************************************************************************
 */

#include "arm_gravity_compensation.h"

#include <math.h>

/** @brief Fixed URDF transforms and cleaned 8-pose minimum-norm coefficients. */
static const struct
{
    float offset_m[3];
    float mount[9];              /* Row-major rotation from link zero to parent. */
    float first_moment_kg_m[3];
    float mass_kg;
} g_arm_fitted_model[ARM_GRAVITY_FITTED_AXES] = {
    {{0.0f, 0.0f, 0.005f},
     {1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f},
     {0.0f, 0.0f, 0.0f}, 0.0f}, /* Yaw */
    {{0.0f, -0.04565f, 0.078f},
     {1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, -1.0f, 0.0f},
     {-0.539417618f, -0.031724491f, 0.0f}, 0.0f}, /* Pitch1 */
    {{-0.25267225f, -0.025412494f, 0.045f},
     {0.0f, -0.139173101f, -0.990268069f, 0.0f, 0.990268069f, -0.139173101f, 1.0f, 0.0f, 0.0f},
     {0.0009171f, 0.247950912f, 0.538583239f}, 0.137102062f}, /* Roll1 */
    {{0.038025f, 0.0f, 0.116f},
     {0.0f, 0.0f, -1.0f, -0.139173088f, -0.990268071f, 0.0f, -0.990268071f, 0.139173088f, 0.0f},
     {0.164385447f, -0.030153962f, -0.000917112f}, 0.19961259f}, /* Pitch2 */
    {{-0.003469142f, 0.08f, 0.0366f},
     {0.0f, 0.0f, 1.0f, 0.0f, 1.0f, 0.0f, -1.0f, 0.0f, 0.0f},
     {-0.000566487f, 0.023773028f, 0.164385447f}, 0.19659643f}, /* Roll2 */
    {{0.022367241f, 0.0f, 0.32675f},
     {0.0f, 0.0f, -1.0f, 0.0f, 1.0f, 0.0f, 1.0f, 0.0f, 0.0f},
     {-0.009874054f, -0.052628955f, 0.000566492f}, 0.250296704f}, /* Pitch3 */
    {{0.0455f, 0.0f, 0.0335f},
     {0.0f, 0.0f, 1.0f, 0.0f, 1.0f, 0.0f, -1.0f, 0.0f, 0.0f},
     {-0.004710363f, 0.028698528f, -0.009874054f}, 0.249866412f}, /* Roll3 */
};

bool ArmGravityCompensation_CalculateFitted(const float angle_rad[ARM_GRAVITY_FITTED_AXES],
                                           float torque_nm[ARM_GRAVITY_FITTED_AXES])
{
    float gravity[ARM_GRAVITY_FITTED_AXES][3];
    float cosine[ARM_GRAVITY_FITTED_AXES], sine[ARM_GRAVITY_FITTED_AXES];
    float parent_g[3] = {0.0f, 0.0f, -9.80665f};
    float moment[3] = {0.0f, 0.0f, 0.0f};
    float result[ARM_GRAVITY_FITTED_AXES];
    float mass = 0.0f;
    unsigned i, k;

    if (angle_rad == 0 || torque_nm == 0) { return false; }
    /* All seven URDF joint axes are local +Z. Propagate gravity into each link. */
    for (i = 0U; i < ARM_GRAVITY_FITTED_AXES; ++i)
    {
        float local[3];
        const float *mount = g_arm_fitted_model[i].mount;
        if (!isfinite(angle_rad[i])) { return false; }
        cosine[i] = cosf(angle_rad[i]);
        sine[i] = sinf(angle_rad[i]);
        for (k = 0U; k < 3U; ++k)
        {
            local[k] = mount[k] * parent_g[0] + mount[3U + k] * parent_g[1] + mount[6U + k] * parent_g[2];
        }
        parent_g[0] = gravity[i][0] = cosine[i] * local[0] + sine[i] * local[1];
        parent_g[1] = gravity[i][1] = -sine[i] * local[0] + cosine[i] * local[1];
        parent_g[2] = gravity[i][2] = local[2];
    }
    /* Accumulate mass and first moment from wrist to base, shifting each
     * subtree to the next joint before accumulating its holding torque. */
    for (i = ARM_GRAVITY_FITTED_AXES; i > 0U; )
    {
        float rotated[3];
        --i;
        const float *mount = g_arm_fitted_model[i].mount;
        mass += g_arm_fitted_model[i].mass_kg;
        for (k = 0U; k < 3U; ++k) { moment[k] += g_arm_fitted_model[i].first_moment_kg_m[k]; }
        result[i] = gravity[i][0] * moment[1] - gravity[i][1] * moment[0];
        if (!isfinite(result[i])) { return false; }
        rotated[0] = cosine[i] * moment[0] - sine[i] * moment[1];
        rotated[1] = sine[i] * moment[0] + cosine[i] * moment[1];
        rotated[2] = moment[2];
        for (k = 0U; k < 3U; ++k)
        {
            const unsigned row = 3U * k;
            moment[k] = mount[row] * rotated[0] + mount[row + 1U] * rotated[1] +
                mount[row + 2U] * rotated[2] + mass * g_arm_fitted_model[i].offset_m[k];
        }
    }
    for (i = 0U; i < ARM_GRAVITY_FITTED_AXES; ++i) { torque_nm[i] = result[i]; }
    return true;
}
