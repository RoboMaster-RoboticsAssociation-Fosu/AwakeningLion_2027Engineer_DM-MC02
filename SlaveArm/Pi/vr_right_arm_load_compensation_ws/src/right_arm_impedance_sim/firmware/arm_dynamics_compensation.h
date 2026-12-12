/**
 ******************************************************************************
 * @file    arm_dynamics_compensation.h
 * @brief   Mechanical-arm dynamics feedforward in calibrated joint space.
 ******************************************************************************
 */

#ifndef ARM_DYNAMICS_COMPENSATION_H
#define ARM_DYNAMICS_COMPENSATION_H

#include <stdbool.h>
#include <stdint.h>

#define ARM_GRAVITY_FITTED_AXES 7U

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Evaluate the fitted horizontal-bench model in calibrated joint space.
 * @param angle_rad Yaw, Pitch1, Roll1, Pitch2, Roll2, Pitch3, Roll3, in rad.
 * @param torque_nm Joint-side holding torques in the same order, in N.m.
 * @return false for invalid input and leaves the output intact.
 */
bool ArmGravityCompensation_CalculateFitted(const float angle_rad[ARM_GRAVITY_FITTED_AXES],
                                           float torque_nm[ARM_GRAVITY_FITTED_AXES]);

/**
 * @brief Compute conservative fitted-model torque bounds over all joint angles.
 * @param limit_nm Joint-side absolute bounds in N.m, in the same order as CalculateFitted.
 * @return false for invalid input or a non-finite bound and leaves the output intact.
 */
bool ArmGravityCompensation_CalculateFittedLimits(float limit_nm[ARM_GRAVITY_FITTED_AXES]);

/** @brief Calibrated joint-side friction for a timed reference (rad/s to N.m). */
void ArmDynamics_Friction(const float velocity[7], float friction_nm[7]);

/** @brief Diagonal inertial torque from successive accepted reference velocities.
 * A new trajectory supplies zero elapsed time to clear the previous acceleration.
 */
void ArmDynamics_Inertia(const float velocity[7], const float previous[7],
                         float elapsed_s, float inertia_nm[7]);

/** @brief Per-joint encoder window and last bounded manual assistance (joint-side N.m). */
typedef struct
{
    uint32_t window_ms;
    float angle_rad;
    float filtered_rad_s;
    float friction_nm;
    float inertia_nm;
    bool initialized;
} ArmHandAssist_t;

/** @brief Step one valid encoder sample. Zero-initialize on mode exit or feedback loss.
 * angle and speed are measured in calibrated joint coordinates. Use the CAN receive stamp.
 */
void ArmDynamics_UpdateHandAssist(ArmHandAssist_t *assist, unsigned int axis, uint32_t sample_ms,
                                  float angle_rad, float speed_rad_s, float min_rad, float max_rad);

#ifdef __cplusplus
}
#endif

#endif /* ARM_DYNAMICS_COMPENSATION_H */
