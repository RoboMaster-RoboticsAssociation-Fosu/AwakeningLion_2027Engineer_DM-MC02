/** @file arm_cartesian_impedance.h @brief Base-frame TCP regulator. All efforts are joint-side Nm. */
#ifndef ARM_CARTESIAN_IMPEDANCE_H
#define ARM_CARTESIAN_IMPEDANCE_H
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float p[3], xyzw[4];
} ArmTcpPose_t;

typedef struct {
    ArmTcpPose_t pose;
    float twist[6], stiffness[6], damping[6], payload_kg, opening;
    uint32_t epoch, feedback_ms, revision;
} ArmTcpReference_t;

typedef struct {
    ArmTcpPose_t equilibrium;
    float twist[6], posture[7], gain_k[6], gain_d[6];
    float effort[7]; /* Motion torque, with payload and fitted gravity added separately. */
    float payload_support[7]; /* Kept outside the motion-energy budget. */
    uint8_t braking;
    bool lead_limited;
    float static_error[6]; /* Persistent part of the governed TCP error, discarded at unloading. */
} ArmTcpController_t;

/** URDF chain to the calibrated right_tool0, in right_base_link. Row-major base-frame Jacobian. */
void ArmTcp_Kinematics(const float q[7], ArmTcpPose_t *pose, float jac[6][7]);
/** Latch actual q on a fresh admission. */
void ArmTcp_ResetHeld(ArmTcpController_t *ctrl, const float q[7]);
/** Advance one feedback interval. hold is the maximum command lifetime in seconds. */
bool ArmTcp_StepHeld(ArmTcpController_t *ctrl, const ArmTcpReference_t *ref,
                 const float q[7], const float dq[7], const float lo[7], const float hi[7],
                 const float speed[7], const float inertia[7], float hold, float dt);
/** Generalized joint effort before the wrist allocation and motor slew. */
/** Joint-side dynamic effort that can be unloaded within the available speed margin. */
float ArmTcp_ImpulseLimit(unsigned axis, float ratio, float inertia, float velocity_room, float horizon);

void ArmTcp_CheckedJointEffort(const ArmTcpController_t *ctrl, const float gravity[8],
                        const float q[7], const float dq[7], const float lo[7], const float hi[7],
                        const float scale[8], const float caps[8], const float inertia[7], float delay,
                        const float reference_q[7], float total[7], float budget[7], uint8_t limited[7]);
void ArmTcp_JointEffort(const ArmTcpController_t *ctrl, const float gravity[8],
                        const float q[7], const float dq[7], const float lo[7], const float hi[7],
                        const float scale[8], const float caps[8], const float inertia[7], float delay,
                        float total[7], float budget[7], uint8_t limited[7]);
/** Apply joint braking, allocate the coupled wrist and slew the complete eight motor-shaft commands. */
void ArmTcp_Allocate(const ArmTcpController_t *ctrl, const float gravity[8], float grip,
                     const float q[7], const float dq[7], const float lo[7], const float hi[7],
                     const float scale[8], const float caps[8], const float inertia[7], float delay,
                     float dt, float motor[8]);
#endif
