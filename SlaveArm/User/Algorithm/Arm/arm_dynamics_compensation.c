/**
 ******************************************************************************
 * @file    arm_dynamics_compensation.c
 * @brief   Measured joint-space gravity, drive friction and effective inertia.
 ******************************************************************************
 */

#include "arm_dynamics_compensation.h"
#include "arm_control_math.h"

#include <math.h>

static const float g_arm_gravity_m_s2 = 9.80665f;

/** @brief Fixed URDF transforms and fitted link inertial coefficients.
 * Updated XY first moments from paired empty-grip measurements, including
 * the signed torque change across each 2026-12-03 focused sweep;
 * replay parameters and held-out residuals are under data/analysis.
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
     {-0.653376633f, -0.040191429f, 0.0f}, 0.0f}, /* Pitch1 */
    {{-0.25267225f, -0.025412494f, 0.045f},
     {0.0f, -0.139173101f, -0.990268069f, 0.0f, 0.990268069f, -0.139173101f, 1.0f, 0.0f, 0.0f},
     {-0.001859667f, 0.032725629f, 0.538583239f}, 0.137102062f}, /* Roll1 */
    {{0.038025f, 0.0f, 0.116f},
     {0.0f, 0.0f, -1.0f, -0.139173088f, -0.990268071f, 0.0f, -0.990268071f, 0.139173088f, 0.0f},
     {0.182070610f, 0.125288572f, -0.000917112f}, 0.19961259f}, /* Pitch2 */
    {{-0.003469142f, 0.08f, 0.0366f},
     {0.0f, 0.0f, 1.0f, 0.0f, 1.0f, 0.0f, -1.0f, 0.0f, 0.0f},
     {-0.006203950f, 0.005812426f, 0.164385447f}, 0.19659643f}, /* Roll2 */
    {{0.022367241f, 0.0f, 0.32675f},
     {0.0f, 0.0f, -1.0f, 0.0f, 1.0f, 0.0f, 1.0f, 0.0f, 0.0f},
     {0.008136533f, -0.031186999f, 0.000566492f}, 0.250296704f}, /* Pitch3 */
    {{0.0455f, 0.0f, 0.0335f},
     {0.0f, 0.0f, 1.0f, 0.0f, 1.0f, 0.0f, -1.0f, 0.0f, 0.0f},
     {0.003733559f, 0.004198470f, -0.009874054f}, 0.249866412f}, /* Roll3 */
};

/* Signed plateau identified from the common residual outside the two approach
 * torques at Pitch1 30/40 deg, elbow at 120 deg and distal chain aligned.
 * Yaw about vertical and the wrist's terminal roll do not select this fit. */
static const float g_pitch1_low_correction_nm = 0.437604565f;

static float arm_pitch1_low_correction(const float angle_rad[ARM_GRAVITY_FITTED_AXES])
{
    /* Plateau half-widths: 5 deg at Pitch1 and 0.05 rad at the other axes.
     * Fade smoothly to zero over another 10 deg / 0.20 rad, respectively. */
    float pitch_distance = (fabsf(angle_rad[1] - 0.610865238f) - 0.087266463f) / 0.174532925f;
    float distal_error = fmaxf(fabsf(angle_rad[2]), fabsf(angle_rad[3] - 2.094395102f));
    distal_error = fmaxf(distal_error, fmaxf(fabsf(angle_rad[4]), fabsf(angle_rad[5])));
    float distance = fmaxf(pitch_distance, (distal_error - 0.05f) / 0.20f);
    float gain = 1.0f - fminf(1.0f, fmaxf(0.0f, distance));
    return g_pitch1_low_correction_nm * gain * gain * (3.0f - 2.0f * gain);
}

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
        ArmControl_SinCos(angle_rad[i], &sine[i], &cosine[i]);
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
    result[1] += arm_pitch1_low_correction(angle_rad);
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
        if (i == 1U) { bound += fabsf(g_pitch1_low_correction_nm); }
        if (!isfinite(bound)) { return false; }
        /* Round strictly upward in 0.1 N.m steps to cover floating-point error. */
        result[i] = bound > 0.0f ? (floorf(bound * 10.0f) + 1.0f) / 10.0f : 0.0f;
        downstream_moment_bound += sqrtf(x * x + y * y + z * z);
        downstream_mass_kg += g_arm_fitted_model[i].mass_kg;
    }
    for (unsigned i = 0U; i < ARM_GRAVITY_FITTED_AXES; ++i) { limit_nm[i] = result[i]; }
    return true;
}

/** @brief Empty-grip identification, 9 training segments; axes follow the calibrated chain.
 * Coulomb friction is continuous through reversal at 0.025 rad/s. Only Pitch3 and Roll3
 * retain viscous terms positive across all leave-one-path-out fits. Bound their contribution
 * at the largest observed reference speeds. Wrist torque here is the combined wrist effort.
 */
static float arm_friction_torque(unsigned int axis, float speed)
{
    static const float coulomb_nm[7] = {1.451f, 0.844f, 0.605f, 1.012f, 0.126f, 0.316f, 0.127f};
    float torque = coulomb_nm[axis] * tanhf(speed / 0.025f);
    if (axis == 5U) { torque += 0.615f * fminf(0.281f, fmaxf(-0.281f, speed)); }
    if (axis == 6U) { torque += 0.105f * fminf(0.300f, fmaxf(-0.300f, speed)); }
    return torque;
}

/** @brief Limit acceleration to the fitted range of the three identified axes. */
static float arm_inertia_torque(unsigned int axis, float acceleration)
{
    static const float inertia[3] = {1.238f, 0.361f, 0.478f};
    static const float limit[3] = {0.300f, 0.442f, 0.552f};
    if (axis < 1U || axis > 3U) { return 0.0f; }
    unsigned int k = axis - 1U;
    return inertia[k] * fminf(limit[k], fmaxf(-limit[k], acceleration));
}

void ArmDynamics_Friction(const float velocity[7], float friction_nm[7])
{
    for (unsigned int i = 0U; i < 7U; ++i) { friction_nm[i] = arm_friction_torque(i, velocity[i]); }
}

void ArmDynamics_Inertia(const float velocity[7], const float previous[7],
                         float elapsed_s, float inertia_nm[7])
{
    for (unsigned int i = 0U; i < 7U; ++i) { inertia_nm[i] = 0.0f; }
    if (!(elapsed_s > 0.0f) || !isfinite(elapsed_s)) { return; }
    for (unsigned int i = 1U; i <= 3U; ++i)
    {
        inertia_nm[i] = arm_inertia_torque(i, (velocity[i] - previous[i]) / elapsed_s);
    }
}

/** @brief Fade only the effort that would drive farther toward a finite joint stop. */
static float arm_limit_hand_effort(float torque, float angle, float low, float high)
{
    float margin = torque < 0.0f ? angle - low : high - angle;
    return torque * fminf(1.0f, fmaxf(0.0f, margin / 0.10f));
}

void ArmDynamics_UpdateHandAssist(ArmHandAssist_t *assist, unsigned int axis, uint32_t sample_ms,
                                  float angle_rad, float speed_rad_s, float min_rad, float max_rad)
{
    uint32_t elapsed_ms = sample_ms - assist->window_ms;
    if (axis >= 7U || !isfinite(angle_rad) || !isfinite(speed_rad_s))
    {
        *assist = (ArmHandAssist_t){0};
        return;
    }
    /* No derivative across entry, stale samples, rest or a change of motion direction. */
    if (!assist->initialized || elapsed_ms > 24U || fabsf(speed_rad_s) <= 0.05f ||
        speed_rad_s * assist->filtered_rad_s < 0.0f)
    {
        *assist = (ArmHandAssist_t){.window_ms = sample_ms, .angle_rad = angle_rad, .initialized = true};
        return;
    }
    if (elapsed_ms < 12U) { return; }
    float dt = 0.001f * (float)elapsed_ms;
    float encoder_speed = (angle_rad - assist->angle_rad) / dt;
    float previous = assist->filtered_rad_s;
    assist->angle_rad = angle_rad;
    assist->window_ms = sample_ms;
    /* Two independent indications of motion suppress velocity-code jitter at rest. */
    float confirmed = fminf(fabsf(speed_rad_s), fabsf(encoder_speed));
    if (encoder_speed * speed_rad_s <= 0.0f || confirmed <= 0.05f)
    {
        assist->filtered_rad_s = assist->friction_nm = assist->inertia_nm = 0.0f;
        return;
    }
    float speed = copysignf(confirmed, speed_rad_s);
    assist->filtered_rad_s = previous + (dt / (0.05f + dt)) * (speed - previous);
    /* Fractional cancellation only. Above 0.6 rad/s, bound assistance power by tapering torque.
     * The first moving window seeds the derivative, including after a reversal. */
    float gain = fminf(1.0f, (confirmed - 0.05f) / 0.10f) *
                 fminf(1.0f, 0.60f / fabsf(speed_rad_s));
    float friction = 0.35f * gain * arm_friction_torque(axis, assist->filtered_rad_s);
    float inertia = 0.0f;
    if (previous != 0.0f)
    {
        float acceleration = (assist->filtered_rad_s - previous) / dt;
        inertia = 0.25f * gain * arm_inertia_torque(axis, acceleration);
    }
    else { assist->filtered_rad_s = speed; }
    assist->friction_nm = arm_limit_hand_effort(friction, angle_rad, min_rad, max_rad);
    assist->inertia_nm = arm_limit_hand_effort(inertia, angle_rad, min_rad, max_rad);
}
