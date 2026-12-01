/**
 ******************************************************************************
 * @file    arm_gravity_compensation.h
 * @brief   Mechanical-arm gravity compensation in calibrated joint space.
 ******************************************************************************
 */

#ifndef ARM_GRAVITY_COMPENSATION_H
#define ARM_GRAVITY_COMPENSATION_H

#include <stdbool.h>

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

#ifdef __cplusplus
}
#endif

#endif /* ARM_GRAVITY_COMPENSATION_H */
