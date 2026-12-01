/**
 ******************************************************************************
 * @file    arm_gravity_compensation.c
 * @brief   Gravity torque model adapted to calibrated mechanism angles.
 ******************************************************************************
 */

#include "arm_gravity_compensation.h"

#include <math.h>

static const float g_arm_gravity_m_s2 = 9.80665f;

/** @brief Fixed URDF transforms and fitted link inertial coefficients.
 * XY first moments use the 2026-12-01 Pitch and Roll sweeps and earlier
 * small-angle measurements. Each current pair uses both measured angles
 * and its stationary torque band. Four Pitch poses were kept for validation.
 */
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
     {-0.597272483f, -0.024161600f, 0.0f}, 0.0f}, /* Pitch1 */
    {{-0.25267225f, -0.025412494f, 0.045f},
     {0.0f, -0.139173101f, -0.990268069f, 0.0f, 0.990268069f, -0.139173101f, 1.0f, 0.0f, 0.0f},
     {0.002268534f, 0.135116222f, 0.538583239f}, 0.137102062f}, /* Roll1 */
    {{0.038025f, 0.0f, 0.116f},
     {0.0f, 0.0f, -1.0f, -0.139173088f, -0.990268071f, 0.0f, -0.990268071f, 0.139173088f, 0.0f},
     {0.185598866f, 0.087044863f, -0.000917112f}, 0.19961259f}, /* Pitch2 */
    {{-0.003469142f, 0.08f, 0.0366f},
     {0.0f, 0.0f, 1.0f, 0.0f, 1.0f, 0.0f, -1.0f, 0.0f, 0.0f},
     {-0.007239851f, 0.036566467f, 0.164385447f}, 0.19659643f}, /* Roll2 */
    {{0.022367241f, 0.0f, 0.32675f},
     {0.0f, 0.0f, -1.0f, 0.0f, 1.0f, 0.0f, 1.0f, 0.0f, 0.0f},
     {-0.005981250f, -0.031392836f, 0.000566492f}, 0.250296704f}, /* Pitch3 */
    {{0.0455f, 0.0f, 0.0335f},
     {0.0f, 0.0f, 1.0f, 0.0f, 1.0f, 0.0f, -1.0f, 0.0f, 0.0f},
     {0.003733559f, 0.004198470f, -0.009874054f}, 0.249866412f}, /* Roll3 */
};

bool ArmGravityCompensation_CalculateFitted(const float angle_rad[ARM_GRAVITY_FITTED_AXES],
                                           float torque_nm[ARM_GRAVITY_FITTED_AXES])
{
    float gravity[ARM_GRAVITY_FITTED_AXES][3];
    float cosine[ARM_GRAVITY_FITTED_AXES], sine[ARM_GRAVITY_FITTED_AXES];
    float parent_g[3] = {0.0f, 0.0f, -g_arm_gravity_m_s2};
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

bool ArmGravityCompensation_CalculateFittedLimits(float limit_nm[ARM_GRAVITY_FITTED_AXES])
{
    float result[ARM_GRAVITY_FITTED_AXES];
    float downstream_mass_kg = 0.0f;
    float downstream_moment_bound = 0.0f;

    if (limit_nm == 0) { return false; }
    for (unsigned i = ARM_GRAVITY_FITTED_AXES; i > 0U; )
    {
        --i;
        const float *first_moment = g_arm_fitted_model[i].first_moment_kg_m;
        float x = first_moment[0];
        float y = first_moment[1];
        float z = first_moment[2];
        if (i + 1U < ARM_GRAVITY_FITTED_AXES)
        {
            /* Shift the entire child mass to this origin before applying the norm bound. */
            const float *offset = g_arm_fitted_model[i + 1U].offset_m;
            x += downstream_mass_kg * offset[0];
            y += downstream_mass_kg * offset[1];
            z += downstream_mass_kg * offset[2];
        }

        /* Rotation preserves the child moment norm. Only the local XY moment
         * and the transverse gravity component can produce torque about +Z. */
        float transverse_gravity = g_arm_gravity_m_s2;
        if (i == 0U)
        {
            const float *mount = g_arm_fitted_model[i].mount;
            transverse_gravity *= sqrtf(mount[6] * mount[6] + mount[7] * mount[7]);
        }
        float transverse_moment = sqrtf(x * x + y * y);
        float bound = transverse_gravity * (transverse_moment + downstream_moment_bound);
        if (!isfinite(bound)) { return false; }
        /* Round strictly upward in 0.1 N.m steps to cover floating-point error. */
        result[i] = bound > 0.0f ? (floorf(bound * 10.0f) + 1.0f) / 10.0f : 0.0f;
        downstream_moment_bound += sqrtf(x * x + y * y + z * z);
        downstream_mass_kg += g_arm_fitted_model[i].mass_kg;
    }
    for (unsigned i = 0U; i < ARM_GRAVITY_FITTED_AXES; ++i) { limit_nm[i] = result[i]; }
    return true;
}
