/** @file arm_control_math.h @brief Paired joint trigonometry for the 1 ms arm loop. */
#ifndef ARM_CONTROL_MATH_H
#define ARM_CONTROL_MATH_H
#include <math.h>
#if defined(__ARM_ARCH_7EM__) || defined(ARM_CONTROL_TEST_CMSIS)
#include "dsp/controller_functions.h"
#endif

/** Input in radians. The M7 library shares range reduction and table lookup between outputs. */
static inline void ArmControl_SinCos(float radians, float *sine, float *cosine)
{
#if defined(__ARM_ARCH_7EM__) || defined(ARM_CONTROL_TEST_CMSIS)
    /* Preserve libm range reduction after many turns on the continuous wrist. */
    if (fabsf(radians) <= 64.0f) {
        arm_sin_cos_f32(radians * 57.2957795131f, sine, cosine);
        return;
    }
#endif
    *sine = sinf(radians);
    *cosine = cosf(radians);
}
#endif
