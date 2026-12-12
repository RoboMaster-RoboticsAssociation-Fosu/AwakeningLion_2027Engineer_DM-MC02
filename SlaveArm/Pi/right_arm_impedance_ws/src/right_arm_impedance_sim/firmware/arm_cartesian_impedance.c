/** @file arm_cartesian_impedance.c @brief Measured-state Cartesian impedance with a bounded moving equilibrium. */
#include "arm_cartesian_impedance.h"
#include "arm_control_math.h"
#include <math.h>
#include <string.h>

/* Fixed XYZ offsets and XYZW mount rotations from the calibrated URDF. */
static const float mounts[8][7] = {
    {0.0000000000e+00f, -5.7500001000e-10f, 5.0000000000e-03f, 0.0000000000e+00f, 0.0000000000e+00f, 0.0000000000e+00f, 1.0000000000e+00f},
    {0.0000000000e+00f, -4.5650000000e-02f, 7.8000000000e-02f, -7.0710677171e-01f, 0.0000000000e+00f, 0.0000000000e+00f, 7.0710679066e-01f},
    {-2.5267225000e-01f, -2.5412494000e-02f, 4.5000000000e-02f, 4.9325274899e-02f, -7.0538429516e-01f, 4.9325276221e-02f, 7.0538431406e-01f},
    {3.8025000000e-02f, -1.1851105000e-10f, 1.1600000000e-01f, 7.0538430494e-01f, -4.9325252002e-02f, -7.0538430494e-01f, 4.9325289803e-02f},
    {-3.4691420000e-03f, 8.0000000000e-02f, 3.6600000000e-02f, 0.0000000000e+00f, 7.0710677171e-01f, 0.0000000000e+00f, 7.0710679066e-01f},
    {2.2367241000e-02f, 0.0000000000e+00f, 3.2675000000e-01f, 0.0000000000e+00f, -7.0710677171e-01f, 0.0000000000e+00f, 7.0710679066e-01f},
    {4.5500000000e-02f, 0.0000000000e+00f, 3.3500000000e-02f, 0.0000000000e+00f, 7.0710677171e-01f, 0.0000000000e+00f, 7.0710679066e-01f},
    {3.4812059572e-09f, -2.4999832866e-03f, 8.3862486400e-02f, 0.0000000000e+00f, 0.0000000000e+00f, 0.0000000000e+00f, 1.0000000000e+00f},
};
static void cross(const float a[3], const float b[3], float v[3])
{
    v[0]=a[1]*b[2]-a[2]*b[1]; v[1]=a[2]*b[0]-a[0]*b[2]; v[2]=a[0]*b[1]-a[1]*b[0];
}
static float norm3(const float *v) { return sqrtf(v[0]*v[0]+v[1]*v[1]+v[2]*v[2]); }
static void multiply(const float a[4], const float b[4], float out[4])
{
    float v[4];
    cross(a,b,v);
    for (unsigned i=0;i<3;i++) { v[i]+=a[3]*b[i]+b[3]*a[i]; }
    v[3]=a[3]*b[3]-a[0]*b[0]-a[1]*b[1]-a[2]*b[2];
    memcpy(out,v,sizeof(v));
}
static void rotate(const float a[4], const float x[3], float y[3])
{
    float t[3],u[3]; cross(a,x,t); cross(a,t,u);
    for(unsigned i=0;i<3;i++) { y[i]=x[i]+2.0f*(a[3]*t[i]+u[i]); }
}
static void rotation_error(const float target[4], const float actual[4], float out[3])
{
    float inv[]={-actual[0],-actual[1],-actual[2],actual[3]}, d[4];
    multiply(target,inv,d);
    /* For small quaternion errors, 2 asin(v)/v = 2 + v²/3 + O(v⁴). */
    float len2=d[0]*d[0]+d[1]*d[1]+d[2]*d[2];
    float s;
    if (len2 < 0.0004f) {
        s=2.0f+len2/3.0f;
    } else {
        float len=sqrtf(len2);
        s=2.0f*atan2f(len,fabsf(d[3]))/len;
    }
    if (d[3]<0.0f) {s=-s;}
    for(unsigned i=0;i<3;i++) { out[i]=d[i]*s; }
}
static void advance_rotation(float rot[4], const float delta[3])
{
    /* Both callers are bounded by the 0.025 rad rotational lead. The omitted
     * cosine term is at most (0.025/2)^4 / 24, below float32 resolution. */
    float a2=delta[0]*delta[0]+delta[1]*delta[1]+delta[2]*delta[2];
    float s=0.5f-a2/48.0f;
    float d[]={delta[0]*s,delta[1]*s,delta[2]*s,1.0f-a2/8.0f};
    multiply(d,rot,rot);
    float n=sqrtf(rot[0]*rot[0]+rot[1]*rot[1]+rot[2]*rot[2]+rot[3]*rot[3]);
    float inv=1.0f/n;
    for(unsigned i=0;i<4;i++) { rot[i]*=inv; }
}
void ArmTcp_Kinematics(const float q[7], ArmTcpPose_t *pose, float jac[6][7])
{
    const float z[]={0,0,1}; float pivots[7][3],axis[7][3];
    *pose=(ArmTcpPose_t){.xyzw={0,0,0,1}};
    for(unsigned j=0;j<8;j++) {
        float v[3]; rotate(pose->xyzw,mounts[j],v);
        for(unsigned i=0;i<3;i++) {pose->p[i]+=v[i];}
        multiply(pose->xyzw,&mounts[j][3],pose->xyzw);
        if(j<7) {
            memcpy(pivots[j],pose->p,sizeof(v)); rotate(pose->xyzw,z,axis[j]);
            float joint[]={0,0,0,0};
            ArmControl_SinCos(0.5f*q[j],&joint[2],&joint[3]);
            multiply(pose->xyzw,joint,pose->xyzw);
        }
    }
    for(unsigned j=0;j<7;j++) {
        float r[3],v[3]; for(unsigned i=0;i<3;i++) {r[i]=pose->p[i]-pivots[j][i];}
        cross(axis[j],r,v);
        for(unsigned i=0;i<3;i++) {jac[i][j]=v[i];jac[3+i][j]=axis[j][i];}
    }
}
void ArmTcp_ResetHeld(ArmTcpController_t *c, const float q[7])
{
    float j[6][7]; *c=(ArmTcpController_t){0}; memcpy(c->posture,q,sizeof(c->posture));
    ArmTcp_Kinematics(q,&c->equilibrium,j);
}
/* Integrate the local setpoint with bounded speed, acceleration and lead.
 * The blocked direction accumulates neither future positions nor reference velocity. */
static void govern(ArmTcpController_t *c, const ArmTcpPose_t *actual, const ArmTcpReference_t *ref,
                   unsigned group, float dt)
{
    const unsigned off=3U*group;
    const float vmax=group?0.30f:0.060f, acc=group?0.8f:0.18f, lead=group?0.025f:0.007f;
    float e[3],change[3],step[3];
    if(group) {rotation_error(ref->pose.xyzw,c->equilibrium.xyzw,e);}
    else {for(unsigned i=0;i<3;i++) {e[i]=ref->pose.p[i]-c->equilibrium.p[i];}}
    float length=norm3(e);
    float gain=length>1e-8f?fminf(1.0f/dt,sqrtf(2.0f*acc/length)):0.0f;
    for(unsigned i=0;i<3;i++) {change[i]=gain*e[i]+ref->twist[off+i];}
    float ratio=fminf(1.0f,vmax/fmaxf(norm3(change),1e-8f));
    for(unsigned i=0;i<3;i++) {change[i]=ratio*change[i]-c->twist[off+i];}
    ratio=fminf(1.0f,acc*dt/fmaxf(norm3(change),1e-8f));
    for(unsigned i=0;i<3;i++) {c->twist[off+i]+=ratio*change[i];step[i]=c->twist[off+i]*dt;}
    if(group) {advance_rotation(c->equilibrium.xyzw,step);rotation_error(c->equilibrium.xyzw,actual->xyzw,e);}
    else {for(unsigned i=0;i<3;i++) {c->equilibrium.p[i]+=step[i];e[i]=c->equilibrium.p[i]-actual->p[i];}}
    length=norm3(e);
    if(length>lead) {
        c->lead_limited=true;
        float outward=0.0f;
        for(unsigned i=0;i<3;i++) {e[i]/=length;outward+=e[i]*c->twist[off+i];}
        for(unsigned i=0;i<3;i++) {c->twist[off+i]-=fmaxf(0,outward)*e[i];e[i]*=lead;}
        if(group) {memcpy(c->equilibrium.xyzw,actual->xyzw,sizeof(actual->xyzw));advance_rotation(c->equilibrium.xyzw,e);}
        else {for(unsigned i=0;i<3;i++) {c->equilibrium.p[i]=actual->p[i]+e[i];}}
    }
}
/* Remove the task-space component from weak redundant-posture torque using
 * a rank-tolerant row-space orthonormalization. Degenerate rows do not introduce a division by zero. */
static void posture_torque(float j[6][7], const float *q0,const float *q,const float *dq,float out[7])
{
    float basis[6][7]; memcpy(basis,j,sizeof(basis));
    for(unsigned k=0;k<7;k++) {out[k]=4.0f*(q0[k]-q[k])-1.4f*dq[k];}
    for(unsigned i=0;i<6;i++) {
        for(unsigned n=0;n<i;n++) {
            float d=0;for(unsigned k=0;k<7;k++) {d+=basis[n][k]*basis[i][k];}
            for(unsigned k=0;k<7;k++) {basis[i][k]-=d*basis[n][k];}
        }
        float n2=0;for(unsigned k=0;k<7;k++) {n2+=basis[i][k]*basis[i][k];}
        float inv=n2>1e-8f?1.0f/sqrtf(n2):0.0f;
        float d=0;for(unsigned k=0;k<7;k++) {basis[i][k]*=inv;d+=out[k]*basis[i][k];}
        for(unsigned k=0;k<7;k++) {out[k]-=d*basis[i][k];}
    }
}
/* Solve the fast spring/damper implicitly over a held effort interval.
 * For W=D+hK, solve (I+h W J M^-1 J') F = K e + W dv.
 * Scaling by sqrt(W) makes the six-axis system symmetric positive definite,
 * including at singular postures or with disabled gain axes. M is the
 * commissioning inertia bound in joint coordinates, not an identified full matrix. */
static void motion_wrench(const float jac[6][7], const float stiffness[6], const float damping[6],
                          const float error[6], const float dv[6],
                           const float inertia[7], float hold, float wrench[6])
{
    float root[6], factor[6][6] = {{0}}, x[6];
    for (unsigned i=0; i<6; ++i) {
        root[i]=sqrtf(damping[i]+hold*stiffness[i]);
        for (unsigned j=0; j<=i; ++j) {
            float coupling=0.0f;
            for (unsigned k=0; k<7; ++k) { coupling+=jac[i][k]*jac[j][k]/inertia[k]; }
            float entry=(i==j ? 1.0f : 0.0f)+hold*root[i]*root[j]*coupling;
            for (unsigned k=0; k<j; ++k) { entry-=factor[i][k]*factor[j][k]; }
            factor[i][j]=i==j ? sqrtf(entry) : entry/factor[j][j];
        }
        float rhs=root[i]*dv[i]+(root[i]>0.0f ? stiffness[i]*error[i]/root[i] : 0.0f);
        for (unsigned k=0; k<i; ++k) { rhs-=factor[i][k]*x[k]; }
        x[i]=rhs/factor[i][i];
    }
    for (int i=5; i>=0; --i) {
        for (int j=i+1; j<6; ++j) { x[i]-=factor[j][i]*x[j]; }
        x[i]/=factor[i][i];
        wrench[i]=root[i]*x[i];
    }
}
bool ArmTcp_StepHeld(ArmTcpController_t *c,const ArmTcpReference_t *ref,const float q[7],const float dq[7],
                 const float lo[7],const float hi[7],const float speed[7],const float inertia[7],float hold,float dt)
{
    if(!(dt>0 && dt<=0.010f && isfinite(hold) && hold>0)) {return false;}
    float quat2=0;
    for(unsigned i=0;i<4;i++) {quat2+=ref->pose.xyzw[i]*ref->pose.xyzw[i];}
    if(!(fabsf(quat2-1)<0.002f && ref->payload_kg>=0 && ref->payload_kg<=0.8f)) {return false;}
    for(unsigned i=0;i<6;i++) {
        if(!isfinite(ref->twist[i]) || !(ref->stiffness[i]>=0 && ref->stiffness[i]<=(i<3?4940:142)) ||
           !(ref->damping[i]>=0 && ref->damping[i]<=(i<3?352.3f:4.0f)) ||
           (i<3 && !(fabsf(ref->pose.p[i])<2.0f))) {return false;}
    }
    for(unsigned k=0;k<7;k++) {
        if(!isfinite(q[k]) || !isfinite(dq[k]) || !(speed[k]>0 && isfinite(speed[k])) ||
           !(isfinite(inertia[k]) && inertia[k]>0)) {return false;}
    }
    ArmTcpPose_t actual;float j[6][7],e[6],f[6],dv[6];
    ArmTcp_Kinematics(q,&actual,j);
    c->braking=0;c->lead_limited=false;
    govern(c,&actual,ref,0,dt);govern(c,&actual,ref,1,dt);
    rotation_error(c->equilibrium.xyzw,actual.xyzw,&e[3]);
    for(unsigned i=0;i<3;i++) {e[i]=c->equilibrium.p[i]-actual.p[i];}
    for(unsigned i=0;i<6;i++) {
        float v=0;for(unsigned k=0;k<7;k++) {v+=j[i][k]*dq[k];}
        float blend=dt/(0.12f+dt);
        c->gain_k[i]+=blend*(ref->stiffness[i]-c->gain_k[i]);c->gain_d[i]+=blend*(ref->damping[i]-c->gain_d[i]);
        dv[i]=c->twist[i]-v;
    }

    float fast[6];
    for (unsigned i=0; i<6; ++i) {
        /* Keep only spring deflection that persists in the same direction.
         * Unloading removes stored deflection immediately, including a reversal. */
        float last=c->static_error[i];
        if (last*e[i]<=0.0f) { last=0.0f; }
        if (fabsf(last)>fabsf(e[i])) { last=e[i]; }
        /* A 1.6 s spring recovery separates sustained opposition from delayed
         * motion feedback. Selected in the measured-pose delay/release sweep. */
        const float recovery_s=1.6f;
        c->static_error[i]=last+(dt/(recovery_s+dt))*(e[i]-last);
        fast[i]=e[i]-c->static_error[i];
    }
    motion_wrench(j,c->gain_k,c->gain_d,fast,dv,inertia,hold,f);
    /* Render a small part of the spring immediately with velocity damping.
     * The slow remainder builds the same static stiffness. Both pass through the
     * drive budget. The split is evaluated against delayed motion and release. */
    for (unsigned i=0; i<6; ++i) {
        const float prompt=0.05f;
        /* Lateral release at the transport gains is more sensitive to delayed
         * velocity feedback. Select its lead from both signs at 80 ms. */
        const float lead_s=(i==1U)?0.12f:0.28f;
        f[i]+=c->gain_k[i]*((1.0f-prompt)*c->static_error[i]+prompt*(e[i]+lead_s*dv[i]));
    }
    posture_torque(j,c->posture,q,dq,c->effort);
    for(unsigned k=0;k<7;k++) {
        c->payload_support[k]=j[2][k]*9.80665f*ref->payload_kg;
        for(unsigned i=0;i<6;i++) {c->effort[k]+=j[i][k]*f[i];}
        float d=dq[k]>=0?hi[k]-q[k]:q[k]-lo[k];
        /* Commissioning envelope. Deceleration is a planning assumption until measured on the rig. */
        float bound=fminf(fminf(k==6U ? 0.50f : 0.40f,0.5f*speed[k]),sqrtf(2.0f*0.5f*fmaxf(0,d-0.01f)));
        if(fabsf(dq[k])>bound) {c->braking|=(uint8_t)(1U<<k);}
        if(!isfinite(c->effort[k])) {return false;}
    }
    return true;
}

/* Upper-side motion budget is applied before adding identified static support. */
static const float rise_nm_s[8]={36.0f,160.0f,48.0f,120.0f,14.0f,14.0f,6.4f,6.4f};
float ArmTcp_ImpulseLimit(unsigned axis, float ratio, float inertia, float velocity_room, float horizon)
{
    if (axis>=7 || !(horizon>0.f && inertia>0.f && velocity_room>0.f && fabsf(ratio)>0.f)) {return 0.f;}
    float impulse=inertia*velocity_room;
    float rate=rise_nm_s[axis]*fabsf(ratio);
    return 2.f*impulse/(horizon+sqrtf(horizon*horizon+2.f*impulse/rate));
}

void ArmTcp_CheckedJointEffort(const ArmTcpController_t *ctrl, const float gravity[8],
                        const float q[7], const float dq[7], const float lo[7], const float hi[7],
                        const float scale[8], const float caps[8], const float inertia[7], float delay,
                        const float reference_q[7], float total[7], float budget[7], uint8_t limited[7])
{
    for (unsigned i=0; i<7; ++i) {
        float effort=ctrl->effort[i];
        limited[i]=0U;
        if (ctrl->braking & (1U<<i)) {
            float brake=copysignf(fminf(caps[i]*fabsf(scale[i]),2.0f*fabsf(dq[i])),dq[i]);
            effort=dq[i]>0 ? fminf(effort,-brake) : fmaxf(effort,-brake);
        }
        if (effort != ctrl->effort[i]) { limited[i] |= 1U; }
        if ((q[i]<=lo[i]+0.01f && effort<0) || (q[i]>=hi[i]-0.01f && effort>0)) { limited[i] |= 2U; }
        if (q[i]<=lo[i]+0.01f) { effort=fmaxf(0,effort); }
        if (q[i]>=hi[i]-0.01f) { effort=fminf(0,effort); }

        /* Commissioning estimates, half the empty-plant diagonal. Reserve velocity
         * headroom for sensing/dispatch delay and for unloading a preloaded motor.
         * Actual lower inertia bounds and braking distances require bench measurement. */
        /* A sample can still drive the physical arm at age 100 ms. Use that
         * interval when budgeting motion impulse; static support is added separately. */
        float direction=effort<0.0f ? -1.0f : 1.0f;
        /* Lift and lateral traces saturated Pitch2, Yaw and the wrist. Only borrow
         * impulse headroom toward a checked joint waypoint. A reversed effort,
         * active brake or shrinking stopping distance removes that allowance. */
        float base=i==6U ? 0.65f : 0.48f;
        float ceiling=base;
        if (reference_q && (i==0U || i>=3U) && !(ctrl->braking & (1U<<i))) {
            float gap=reference_q[i]-q[i];
            if (i==6U) { gap=remainderf(gap,6.283185307f); }
            float advance=fminf(1.0f,fmaxf(0.0f,direction*gap/(base*delay)));
            float distance=fmaxf(0.0f,(direction>0 ? hi[i]-q[i] : q[i]-lo[i])-0.01f);
            /* v*delay + v^2/(2a) <= distance at the existing a=0.5 rad/s^2. */
            float stop_speed=sqrtf(distance+0.25f*delay*delay)-0.5f*delay;
            ceiling+=advance*fmaxf(0.0f,fminf(0.95f,stop_speed)-base);
        }
        float room=fmaxf(0.0f,ceiling-direction*dq[i]);
        float maximum=ArmTcp_ImpulseLimit(i,scale[i],inertia[i],room,delay);
        budget[i]=maximum;
        if (fabsf(effort)>maximum) { limited[i] |= 4U; }
        effort=copysignf(fminf(fabsf(effort),maximum),effort)+ctrl->payload_support[i];
        total[i]=effort+gravity[i];
    }
}

void ArmTcp_JointEffort(const ArmTcpController_t *ctrl, const float gravity[8],
                        const float q[7], const float dq[7], const float lo[7], const float hi[7],
                        const float scale[8], const float caps[8], const float inertia[7], float delay,
                        float total[7], float budget[7], uint8_t limited[7])
{
    /* Keep the existing binary interface for consumers without a checked waypoint. */
    ArmTcp_CheckedJointEffort(ctrl,gravity,q,dq,lo,hi,scale,caps,inertia,delay,NULL,total,budget,limited);
}

void ArmTcp_Allocate(const ArmTcpController_t *ctrl, const float gravity[8], float grip,
                     const float q[7], const float dq[7], const float lo[7], const float hi[7],
                     const float scale[8], const float caps[8], const float inertia[7], float delay,
                     float dt, float motor[8])
{
    float total[7], budget[7];
    uint8_t limited[7];
    ArmTcp_JointEffort(ctrl,gravity,q,dq,lo,hi,scale,caps,inertia,delay,total,budget,limited);
    for (unsigned i=0; i<8; ++i) {
        float effort=i<7 ? total[i] : grip+gravity[7];
        /* Virtual work for c=g-r gives t_r=T_roll-T_c, t_g=T_c. */
        if (i==6) { effort-=grip; }
        float target=effort/scale[i];
        float cap=caps[i];
        target=fminf(cap,fmaxf(-cap,target));
        /* Unload an existing torque up to four times faster than building it.
         * Crossing zero cannot accelerate buildup in the opposite direction. */
        float step=rise_nm_s[i]*dt;
        if (fabsf(target)<fabsf(motor[i]) || target*motor[i]<=0) {
            step=fmaxf(step,fminf(fabsf(motor[i]),4.0f*step));
        }
        motor[i]+=fminf(step,fmaxf(-step,target-motor[i]));
    }
}
