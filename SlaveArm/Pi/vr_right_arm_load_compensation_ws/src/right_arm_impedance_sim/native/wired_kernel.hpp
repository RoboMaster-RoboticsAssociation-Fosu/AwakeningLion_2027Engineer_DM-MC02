#pragma once
// Pi mixed-rate MPC, momentum observer and final constrained impedance controller. All generalized forces use joint-side units.
// No device I/O: the caller supplies time-aligned motor observations and checked references.
#include "wired_mpc.hpp"
#include "joint_speed_limit.hpp"
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <deque>
#include <stdexcept>
#include <utility>
#include <vector>
#include "arm_dynamics_compensation.h"

using V = Eigen::Matrix<double,7,1>;
using M = Eigen::Matrix<double,7,7>;
using S = Eigen::Matrix<double,6,1>;
using J = Eigen::Matrix<double,6,7>;
using P = Eigen::Vector3d;
using R = Eigen::Matrix3d;
using Chain = std::vector<std::pair<P,R>>;

struct Frame { P p; R r; J j; };
struct Command { double at; V tau, feed, reference_q, reference_v; };

// The cost is 1/2 (tau-ideal)' H (tau-ideal). Projected coordinate
// minimization preserves feasibility at each iterate and exposes its KKT error.
static V allocate(const M& h,const V& ideal,const V& lo,const V& hi,double& error) {
    V x=ideal.cwiseMax(lo).cwiseMin(hi);
    V gradient=h*(x-ideal);
    for(int pass=0;pass<48;++pass) {
        for(int i=0;i<7;++i) {
            double value=std::clamp(x[i]-gradient[i]/h(i,i),lo[i],hi[i]);
            gradient.noalias()+=h.col(i)*(value-x[i]);
            x[i]=value;
        }
        error=(x-(x-gradient.cwiseQuotient(h.diagonal())).cwiseMax(lo).cwiseMin(hi)).cwiseAbs().maxCoeff();
        if(error<1.e-7)break;
    }
    return x;
}

class CartesianQP {
    Chain chain;
    M empty;
    V loss,low,high,peak,rated,rise;
    std::deque<Command> history;
    double previous=-1.,origin=0.,previous_ref=-1.;
    V heat_credit=V::Zero(), sensed_v=V::Zero(), filtered_acc=V::Zero();
    V initial=V::Zero(),last=V::Zero(),previous_rv=V::Zero(),acc=V::Zero();
    wired::ProgressMpc mpc;
    double last_mpc = -1.;
    V mpc_nominal = V::Zero(), momentum = V::Zero(), residual = V::Zero();
    V joint_velocity_damping = V::Zero();
    V last_sample = V::Constant(-1.);
    M last_mass = M::Zero();
    double observer_s = .060097, residual_weight = .201708, feedback_weight = .091925;
    double mpc_velocity_weight = .00004447, mpc_slew_weight = 19.8214;
    double tracking_stiffness = 1., tracking_damping = 1., tracking_feedback = -1.;
    double tracking_release_s = .18, reference_activity = 0.;
    Frame fk(const V& q) const {
        Frame f{P::Zero(),R::Identity(),J::Zero()};
        for(int i=0;i<7;++i) {
            f.p+=f.r*chain[i].first; f.r=f.r*chain[i].second;
            f.j.col(i).head<3>()=f.p; f.j.col(i).tail<3>()=f.r.col(2);
            f.r=f.r*Eigen::AngleAxisd(q[i],P::UnitZ());
        }
        f.p+=f.r*chain[7].first; f.r=f.r*chain[7].second;
        for(int i=0;i<7;++i)f.j.col(i).head<3>()=f.j.col(i).tail<3>().cross(f.p-f.j.col(i).head<3>());
        return f;
    }
    V gravity(const V& q,const J& j,double mass) const {
        auto a=q.cast<float>().eval(); Eigen::Matrix<float,7,1> out;
        if(!ArmGravityCompensation_CalculateFitted(a.data(),out.data()))throw std::runtime_error("gravity feedback");
        return out.cast<double>()+mass*9.80665*j.row(2).transpose();
    }
    static V friction(const V& v) {
        auto a=v.cast<float>().eval(); Eigen::Matrix<float,7,1> out;
        ArmDynamics_Friction(a.data(),out.data()); return out.cast<double>();
    }
public:
    double horizon, kkt=0.;
    V requested=V::Zero(), headroom=V::Zero();
    using LimitFlags = Eigen::Matrix<int,7,1>;
    LimitFlags limited=LimitFlags::Zero(), peak_limited=LimitFlags::Zero();
    LimitFlags slew_limited=LimitFlags::Zero(), braking_limited=LimitFlags::Zero();
    uint64_t mpc_steps=0;
    CartesianQP(Chain mounts,M inertia,V damping,V lower,V upper,V caps,V continuous,V rates,double delay):
        chain(std::move(mounts)),empty(inertia),loss(damping),low(lower),high(upper),peak(caps),rated(continuous),rise(rates),mpc(chain,inertia,damping,lower,upper,caps,rates,delay),horizon(delay) {
        if(chain.size()!=8 || !empty.allFinite() || empty.llt().info()!=Eigen::Success ||
           (rated.array()<=0.).any() || (peak.array()<rated.array()).any() || (rise.array()<=0.).any())
            throw std::invalid_argument("controller model");
    }
    void set_tuning(double observer, double residual, double feedback, double velocity, double slew) {
        if (!std::isfinite(observer + residual + feedback) || observer <= 0. ||
            residual < 0. || residual > 1. || feedback < 0. || feedback > 1.)
            throw std::invalid_argument("invalid wired impedance tuning");
        mpc.set_tracking_weights(velocity,slew);
        observer_s=observer; residual_weight=residual; feedback_weight=feedback;
        mpc_velocity_weight=velocity; mpc_slew_weight=slew;
    }
    void set_tracking(double stiffness, double damping, double feedback, double release) {
        if (!std::isfinite(stiffness + damping + feedback + release) ||
            stiffness <= 0. || damping <= 0. || feedback < 0. || feedback > 1. || release <= 0.)
            throw std::invalid_argument("invalid impedance tracking gains");
        tracking_stiffness=stiffness; tracking_damping=damping;
        tracking_feedback=feedback; tracking_release_s=release;
    }
    // Joint-side damping in N·m·s/rad, applied to the velocity tracking error.
    void set_joint_velocity_damping(const V& damping) {
        if (!damping.allFinite() || (damping.array() < 0.).any())
            throw std::invalid_argument("invalid joint velocity damping");
        joint_velocity_damping = damping;
    }
    double stiffness_scale() const { return 1.+reference_activity*(tracking_stiffness-1.); }
    double damping_scale() const { return 1.+reference_activity*(tracking_damping-1.); }
    std::unique_ptr<CartesianQP> fresh() const {
        auto controller=std::make_unique<CartesianQP>(chain,empty,loss,low,high,peak,rated,rise,horizon);
        controller->set_tuning(observer_s,residual_weight,feedback_weight,mpc_velocity_weight,mpc_slew_weight);
        controller->set_joint_velocity_damping(joint_velocity_damping);
        if (tracking_feedback>=0.) {
            controller->set_tracking(tracking_stiffness,tracking_damping,tracking_feedback,tracking_release_s);
        }
        return controller;
    }
    V step(double t,const V& q,const V& v,const V& rq,const V& rv,double ref_at,
           const S& hold_k,const S& hold_d,double mass,double observed,const V& measured,const V& oq,const V& ov,const V& applied,const V& sample_times) {
        if(!q.allFinite()||!v.allFinite()||!rq.allFinite()||!rv.allFinite()||!applied.allFinite()||
           !measured.allFinite()||!oq.allFinite()||!ov.allFinite()||!sample_times.allFinite()||
           (sample_times.array()>t+1.e-8).any()||!hold_k.allFinite()||!hold_d.allFinite()||
           (hold_k.array()<0).any()||(hold_d.array()<0).any()||
           !std::isfinite(t+ref_at+mass+observed+horizon)||mass<0.||observed>t+1.e-8||
           t<0.||horizon<0.||horizon>.15|| (previous>=0. && (t<=previous || t-previous>.15+1.e-8)))
            throw std::invalid_argument("invalid time or control data");
        double dt=previous<0.?.005:t-previous; previous=t;
        // Planned reference speed selects the blend. A push on a stopped
        // reference keeps the disturbance rejection gains.
        const double demand=std::min(1.,rv.cwiseAbs().maxCoeff()/.10);
        const double blend_s=demand>reference_activity ? .012 : tracking_release_s;
        reference_activity+=(-std::expm1(-dt/blend_s))*(demand-reference_activity);
        const S k=hold_k*stiffness_scale();
        const S d=hold_d*damping_scale();
        const double feedback_mix=tracking_feedback>=0. ?
            feedback_weight+reference_activity*(tracking_feedback-feedback_weight) : feedback_weight;
        const bool takeover=history.empty();
        if(takeover){origin=t; initial=last=applied; heat_credit=.25*rated.cwiseProduct(rated);}
        if(ref_at!=previous_ref) {
            acc.setZero();
            if(previous_ref>=0. && ref_at>previous_ref && !rv.isZero(0.))
                acc=((rv-previous_rv)/(ref_at-previous_ref)).cwiseMax(-4.).cwiseMin(4.);
            previous_ref=ref_at;previous_rv=rv;
        }
        const Frame current=fk(q), goal=fk(rq);
        M mass_matrix=empty+mass*current.j.topRows<3>().transpose()*current.j.topRows<3>();
        const V support=gravity(q,current.j,mass);
        // Each observer row consumes a distinct CAN measurement once, including the coupled wrist.
        M observed_mass=mass_matrix;
        V observed_support=support;
        if (!(q.array()==oq.array()).all()) {
            const Frame frame=fk(oq);
            observed_mass=empty+mass*frame.j.topRows<3>().transpose()*frame.j.topRows<3>();
            observed_support=gravity(oq,frame.j,mass);
        }
        const V p=observed_mass*ov;
        const V free=measured-observed_support-loss.cwiseProduct(ov)-friction(ov);
        for (int i=0;i<7;++i) {
            const double elapsed=sample_times[i]-last_sample[i];
            if (last_sample[i]>=0. && elapsed<.0005) continue;
            if (last_sample[i]<0. || elapsed>.150) {
                momentum[i]=p[i]; residual[i]=0.;
            } else {
                momentum[i]+=elapsed*free[i]+(observed_mass.row(i)-last_mass.row(i)).dot(ov);
                const double correction=-std::expm1(-elapsed/observer_s)*(p[i]-momentum[i]);
                momentum[i]+=correction;
                residual[i]=std::clamp(correction/elapsed,-peak[i],peak[i]);
            }
            last_sample[i]=sample_times[i]; last_mass.row(i)=observed_mass.row(i);
        }
        // Fade MPC path progress between the planning speed and the H7 speed
        // envelope. Keep the accepted path and let the solver resume progress.
        const V hardware_speed = V::Constant(right_arm_impedance::joint_speed_limit_rad_s);
        const V planning_speed = hardware_speed - V::Constant(.2);
        const V reserve = (hardware_speed - v.cwiseAbs()).cwiseQuotient(hardware_speed-planning_speed);
        const double path_rate_limit = std::clamp(reserve.minCoeff(),0.,1.);
        if (last_mpc<0. || t-last_mpc>=.010-1.e-8 || t-last_mpc+dt>.150) {
            mpc_nominal=mpc.solve(t,q,v,rq,rv,k,d,mass,observed,measured,oq,ov,applied,horizon,path_rate_limit);
            last_mpc=t; ++mpc_steps;
        }
        // Predict deviations from the checked reference in flight when H7 sampled.
        const V ff=gravity(rq,goal.j,mass)+friction(rv)+loss.cwiseProduct(rv)+mass_matrix*acc;
        // Reconstruct deviations from the reference in flight when H7 sampled.
        if(takeover)history.push_back({t-horizon-dt,last,support,q,v});
        while(history.size()>1 && history[1].at<=observed-horizon)history.pop_front();
        size_t index=0;
        while(index+1<history.size() && history[index+1].at<=t-horizon)++index;
        const Command& nominal=history[index];
        V deviation=q-nominal.reference_q, vd=v-nominal.reference_v;
        deviation[6]=std::remainder(deviation[6],2.*std::acos(-1.));
        if(takeover)sensed_v=vd;
        filtered_acc+=(-std::expm1(-dt/.045))*((vd-sensed_v)/dt-filtered_acc);
        sensed_v=vd;
        V motor=applied-history.front().feed;
        const V anchor=motor-mass_matrix*filtered_acc;
        const V initial_friction=friction(v)-friction(nominal.reference_v)+loss.cwiseProduct(vd);
        const int steps=std::max(1,int(std::ceil(horizon/.004)));
        const double h=horizon/steps;
        auto dynamics=mass_matrix.ldlt();
        for(int s=0;s<steps;++s) {
            const double source=t-horizon+s*h;
            while(index+1<history.size() && history[index+1].at<=source)++index;
            const Command& u=history[index];
            V increment=u.tau-u.feed-motor;
            motor+=increment.cwiseMax(-rise*h).cwiseMin(rise*h);
            const V fd=friction(u.reference_v+vd)-friction(u.reference_v)+loss.cwiseProduct(vd);
            vd+=h*dynamics.solve(motor-anchor+initial_friction-fd);
            deviation+=h*vd;
        }
        const V qp=rq+deviation,vp=rv+vd;
        const Frame f=fk(qp);
        Eigen::AngleAxisd angle(goal.r*f.r.transpose());
        S err,twist_error;
        err<<goal.p-f.p,angle.axis()*angle.angle();
        twist_error=goal.j*rv-f.j*vp;
        const M gram=f.j.transpose()*f.j;
        M null=(gram+.0001*M::Identity()).ldlt().solve(.0001*M::Identity());
        V posture=rq-qp;posture[6]=std::remainder(posture[6],2.*std::acos(-1.));
        const M stiff=f.j.transpose()*k.asDiagonal()*f.j+4.*null;
        const M damp=f.j.transpose()*d.asDiagonal()*f.j+1.4*null;
        V force=f.j.transpose()*(k.cwiseProduct(err)+d.cwiseProduct(twist_error))+null*(4.*posture+1.4*(rv-vp));
        // Implicit PD solves the six-axis spring over the sample interval and
        // avoids direct differentiation of encoder velocity.
        const double implicit=std::max(.010,.5*dt+horizon);
        // Implicit impedance on the error coordinates; its DC equilibrium
        // still satisfies the requested Cartesian spring under constant load.
        V operating=anchor+friction(vp)-friction(rv)+loss.cwiseProduct(vd)-initial_friction;
        requested=ff+operating+mass_matrix*(mass_matrix+implicit*damp+implicit*implicit*stiff).ldlt().solve(force-operating);
        const double blend=std::clamp((t-origin)/.100,0.,1.);
        requested=initial+blend*blend*(3.-2.*blend)*(requested-initial);

        // An offline I²t envelope: sustained RMS torque is limited to the rated
        // value. The 250 ms rated-energy reserve is a sensitivity assumption,
        // not a thermal rating or a substitute for drive temperature feedback.
        const V rated2=rated.cwiseProduct(rated);
        heat_credit=(heat_credit+dt*(rated2-last.cwiseProduct(last))).cwiseMax(0.).cwiseMin(.25*rated2);
        V cap=peak.cwiseMin((rated2+heat_credit/dt).cwiseSqrt());
        // The measured motor torque anchors the dynamics predictor. The command
        // slew interval follows the previous command on the source clock.
        const V slew_lo=last-rise*dt, slew_hi=last+rise*dt;
        V lo=(-cap).cwiseMax(slew_lo),hi=cap.cwiseMin(slew_hi);
        // A shrinking magnitude envelope can overtake the slew interval.
        for (int i=0;i<7;++i) {
            if (lo[i]>hi[i]) lo[i]=hi[i]=std::clamp(last[i],-cap[i],cap[i]);
        }
        const V drive_lo=lo, drive_hi=hi;
        const V predicted_friction=friction(vp);
        for(int i=0;i<7;++i) {
            // Prioritize moving inward near the physical endpoint. Speed braking
            // tightens smoothly before the final drive-level interlock operates.
            const double vmax=planning_speed[i];
            const double horizon_stop=std::max(.08,horizon+dt);
            double vhi=std::min(vmax,(high[i]-qp[i])/horizon_stop);
            double vlo=std::max(-vmax,(low[i]-qp[i])/horizon_stop);
            const double pivot=support[i]+predicted_friction[i]+loss[i]*vp[i];
            double upper=pivot+mass_matrix(i,i)*(vhi-std::max(vp[i],v[i]))/horizon_stop;
            double lower=pivot+mass_matrix(i,i)*(vlo-std::min(vp[i],v[i]))/horizon_stop;
            double l=std::clamp(lower,lo[i],hi[i]),u=std::clamp(upper,lo[i],hi[i]);
            if (l>u && v[i]>0.) l=u;
            lo[i]=l;hi[i]=std::max(l,u);
        }
        // Dimensionless objective: preserve task accelerations after normalizing
        // each Jacobian column, with a joint penalty for the redundant direction.
        J map=f.j*dynamics.solve(M::Identity());
        for(int i=0;i<7;++i) map.col(i)/=std::max(.001,map.col(i).norm());
        M cost=M::Identity()+map.transpose()*map;
        // Mix before the final constrained solve so that the observer cannot bypass the actuator envelope.
        requested=mpc_nominal+feedback_mix*(requested-mpc_nominal)-residual_weight*residual;
        // Dampen motion the Cartesian feedback may not see, including wrist null-space motion.
        requested += joint_velocity_damping.cwiseProduct(rv-v);
        if (takeover) requested=initial;
        last=allocate(cost,requested,lo,hi,kkt);
        headroom=(cap-support.cwiseAbs()).cwiseMax(0.);
        limited=((last-requested).cwiseAbs().array()>1.e-6).cast<int>();
        peak_limited=(requested.cwiseAbs().array()>peak.array()).cast<int>();
        for (int i=0;i<7;++i) {
            slew_limited[i]=limited[i] && ((last[i]<=slew_lo[i]+1.e-6 && lo[i]<=slew_lo[i]+1.e-6) ||
                                           (last[i]>=slew_hi[i]-1.e-6 && hi[i]>=slew_hi[i]-1.e-6));
            braking_limited[i]=limited[i] && ((last[i]<=lo[i]+1.e-6 && lo[i]>drive_lo[i]+1.e-6) ||
                                              (last[i]>=hi[i]-1.e-6 && hi[i]<drive_hi[i]-1.e-6));
        }
        if(!last.allFinite())throw std::runtime_error("QP output");
        history.push_back({t,last,ff,rq,rv});
        return last;
    }
};
