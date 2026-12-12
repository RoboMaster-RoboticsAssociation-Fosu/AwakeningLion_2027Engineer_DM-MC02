// Joint-side predictive impedance for the Pi. Geometry, inertia, limits and gains
// come from the same installed model as the offline Python reference.
#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <stdexcept>
#include <pybind11/eigen.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include "arm_dynamics_compensation.h"
#include "joint_speed_limit.hpp"

namespace py = pybind11;
using V = Eigen::Matrix<double,7,1>;
using I = Eigen::Matrix<int,7,1>;
using M = Eigen::Matrix<double,7,7>;
using J = Eigen::Matrix<double,6,7>;
using Gain = Eigen::Matrix<double,6,1>;
using R = Eigen::Matrix3d;
using P = Eigen::Vector3d;
using Chain = std::vector<std::pair<P,R>>;
struct Sample { double t; V q,v; };

// LAPACK's full right singular basis agrees with NumPy at the redundant wrist.
extern "C" void dgesdd_(char*, int*, int*, double*, int*, double*, double*, int*,
                         double*, int*, double*, int*, int*, int*);
static V null_axis(J jac) {
    char job='A'; int rows=6, cols=7, nwork=512, status;
    double singular[6], left[36], work[512]; int iwork[48]; M vt;
    dgesdd_(&job,&rows,&cols,jac.data(),&rows,singular,left,&rows,vt.data(),&cols,
            work,&nwork,iwork,&status);
    if (status) throw std::runtime_error("Jacobian SVD failed");
    return vt.row(6).transpose();
}
static double unit(double x) { return std::clamp(x,0.,1.); }
static double smooth(double x) { x=unit(x); return x*x*(3.-2.*x); }
static double attenuation(double x) { const double xx=x*x; return 1./(1.+xx*xx); }
static V difference(const V& a,const V& b) {
    V delta=a-b;
    delta[6]=std::atan2(std::sin(delta[6]),std::cos(delta[6]));
    return delta;
}
static V friction(const V& velocity) {
    const auto v=velocity.cast<float>().eval(); Eigen::Matrix<float,7,1> out;
    ArmDynamics_Friction(v.data(),out.data());
    return out.cast<double>();
}
class Controller {
    Chain chain;
    M empty;
    V loss,low,high,cap,rise,speed,band,spring,damper;
    double omega, window, start=-1., time_model=0., time_load=-1., time_block=0., time_ref=-1.;
    double previous_t=0., activity=0.;
    V takeover, initial, initial_support, preload, mq,mv,motor,cmd,block_v,previous_net;
    V impulse=V::Zero(), estimate=V::Zero(), gain=V::Ones(), last_ref=V::Zero(), acceleration=V::Zero();
    std::deque<Sample> history;
    std::deque<std::pair<double,V>> path;
    std::deque<V> windows;

    J jacobian(const V& q) const {
        J jac; P position=P::Zero(); R rotation=R::Identity();
        for (int i=0;i<7;++i) {
            position += rotation*chain[i].first;
            rotation = rotation*chain[i].second;
            jac.col(i).head<3>()=position;
            jac.col(i).tail<3>()=rotation.col(2);
            rotation = rotation*Eigen::AngleAxisd(q[i],P::UnitZ());
        }
        position += rotation*chain[7].first;
        for (int i=0;i<7;++i) jac.col(i).head<3>()=jac.col(i).tail<3>().cross(position-jac.col(i).head<3>());
        return jac;
    }
    V support(const V& q,const J& jac,double mass) const {
        const auto angles=q.cast<float>().eval(); Eigen::Matrix<float,7,1> g;
        if (!ArmGravityCompensation_CalculateFitted(angles.data(),g.data()))
            throw std::runtime_error("Invalid gravity input");
        return g.cast<double>()+mass*9.80665*jac.row(2).transpose();
    }
    M inertia(const J& jac,double mass) const {
        return empty+mass*jac.topRows<3>().transpose()*jac.topRows<3>();
    }
    // Integrate the calibrated reference model at the original 4 ms maximum substep.
    Sample predict(double t,const V& rq,const V& rv,double mass,V& ff) {
        double next=std::max(t+horizon,time_model), duration=next-time_model;
        int count=std::max(1,static_cast<int>(std::ceil(duration/.004)));
        double h=duration/count;
        for(int s=0;h>0. && s<count;++s) {
            for(int i=0;i<7;++i) {
                double slew=rise[i]*h;
                if(std::abs(cmd[i])<std::abs(motor[i]) || cmd[i]*motor[i]<=0.)
                    slew=std::max(slew,std::min(std::abs(motor[i]),4.*slew));
                motor[i]+=std::clamp(cmd[i]-motor[i],-slew,slew);
            }
            J j=jacobian(mq);
            V net=motor-support(mq,j,mass)-friction(mv)-loss.cwiseProduct(mv);
            mv+=h*inertia(j,mass).ldlt().solve(net); mq+=h*mv;
        }
        time_model=next; history.push_back({next,mq,mv});
        while(history.size()>1 && history[1].t<=t) history.pop_front();
        Sample at=history.front();
        if(history.size()>1 && t>at.t) {
            double f=(t-at.t)/(history[1].t-at.t);
            at.q+=f*(history[1].q-at.q); at.v+=f*(history[1].v-at.v);
        }
        J j=jacobian(mq);
        V acc=acceleration+omega*omega*difference(rq,mq)+2.3*omega*(rv-mv);
        cmd=(support(mq,j,mass)+friction(mv)+loss.cwiseProduct(mv)+inertia(j,mass)*acc).cwiseMax(-cap).cwiseMin(cap);
        ff=cmd-support(at.q,jacobian(at.q),mass);
        return at;
    }
    void observe(double t,const V& measured,const V& q,const V& v,double mass,double local) {
        if(t<=time_load) return;
        if(time_load>=0. && t-time_load>.100) {
            windows.clear(); impulse.setZero(); estimate.setZero(); time_load=-1.;
        }
        J j=jacobian(q);
        V net=measured-support(q,j,mass)-local*preload-friction(v)-loss.cwiseProduct(v);
        if(time_load<0.) { time_block=t; block_v=v; }
        else {
            impulse+=.5*(t-time_load)*(net+previous_net);
            if(t-time_block>=window) {
                windows.push_back((impulse-inertia(j,mass)*(v-block_v))/(t-time_block));
                if(windows.size()>4) windows.pop_front();
                time_block=t; block_v=v; impulse.setZero();
            }
        }
        previous_net=net; time_load=t;
        if(windows.size()==4) {
            V lo=windows.front(),hi=lo;
            for(const V& x:windows) { lo=lo.cwiseMin(x); hi=hi.cwiseMax(x); }
            estimate=lo.cwiseMax(0.)+hi.cwiseMin(0.);
        }
    }
public:
    double horizon;
    // Read the wire horizon once, at construction under the Python GIL.
    const double effort_ttl_s;
    V requested=V::Zero(),headroom=V::Zero();
    I limited=I::Zero(),peak_limited=I::Zero();
    Controller(Chain mounts,M inertia0,V damping,V lower,V upper,V caps,V rates,double latency,double bandwidth,double observer):
        chain(std::move(mounts)),empty(inertia0),loss(damping),low(lower),high(upper),cap(caps),rise(rates),
        omega(bandwidth),window(std::max(.039,observer)),horizon(latency),
        effort_ttl_s(.001 * py::module_::import("acceptance_clock").attr("EFFORT_TTL_MS").cast<double>()) {
        if(chain.size()!=8) throw std::invalid_argument("Expected seven joints and TCP");
        speed=V::Constant(right_arm_impedance::joint_speed_limit_rad_s); band=.1*speed;
        spring=.5*rise.cwiseQuotient(speed); damper=.022*rise.cwiseQuotient(speed);
    }
    V step(double t,const V& q,const V& v,const V& rq,const V& rv,double rt,const Gain& k,const Gain& d,
           double mass,double ot,const V& measured,const V& oq,const V& ov,const V& applied) {
        if(!q.allFinite() || !v.allFinite() || !rq.allFinite() || !rv.allFinite() || !k.allFinite() ||
           !d.allFinite() || !measured.allFinite() || !oq.allFinite() || !ov.allFinite() || !applied.allFinite() ||
           !std::isfinite(t) || !std::isfinite(rt) || !std::isfinite(ot) || !std::isfinite(mass) ||
           !std::isfinite(horizon) || horizon<0. || horizon>effort_ttl_s+1e-9 || t<0. || (start>=0. && (t<previous_t || t-previous_t>effort_ttl_s+1e-9)))
            throw std::invalid_argument("Invalid or discontinuous board sample");
        const J j=jacobian(q); const V g=support(q,j,mass);
        if(start<0.) {
            start=t; takeover=oq; initial_support=support(oq,jacobian(oq),mass); initial=applied;
            preload=measured-initial_support; mq=q; mv.setZero(); cmd=motor=g;
            time_model=previous_t=t; history.push_back({t,q,mv});
        }
        if(rt!=time_ref) {
            acceleration.setZero();
            if(time_ref>=0. && rt>time_ref && !rv.isZero(0.))
                acceleration=((rv-last_ref)/(rt-time_ref)).cwiseMax(-4.).cwiseMin(4.);
            last_ref=rv; time_ref=rt;
        }
        const double local=unit(2.-difference(q,takeover).cwiseAbs().cwiseQuotient(band).maxCoeff());
        V gravity=g+local*(initial-initial_support), ff;
        const auto model=predict(t,rq,rv,mass,ff);
        V error=model.q-q; error[6]=std::atan2(std::sin(error[6]),std::cos(error[6]));
        V dv=model.v-v;
        const double dt=t-previous_t; previous_t=t;
        activity=std::max({model.v.cwiseAbs().maxCoeff(),rv.cwiseAbs().maxCoeff(),activity*std::exp(-dt/.5)});
        const double still=attenuation(activity/.04);
        path.emplace_back(t,error);
        while(path.size()>1 && path[1].first<t-.24) path.pop_front();
        V reversal=-(path.back().second-path.front().second).cwiseAbs();
        for(size_t n=1;n<path.size();++n) reversal+=(path[n].second-path[n-1].second).cwiseAbs();
        for(int i=0;i<7;++i) {
            gain[i]=std::min(1./(1.+std::pow(std::max(0.,reversal[i])/.006,2)),gain[i]-std::expm1(-dt/.8)*(1.-gain[i]));
            double sign=error[i]>=0.?1.:-1.;
            error[i]=sign*std::clamp(sign*(error[i]+.4*still*horizon*dv[i]),0.,std::abs(error[i]));
        }
        const V null=null_axis(j); M nn=null*null.transpose();
        M K=j.transpose()*k.asDiagonal()*j+4.*nn, D=j.transpose()*d.asDiagonal()*j+1.4*nn;
        Eigen::PartialPivLU<M> ks(M::Identity()+spring.cwiseInverse().asDiagonal()*K);
        V elastic=K*ks.solve(error);
        V drag=D*(M::Identity()+damper.cwiseInverse().asDiagonal()*D).partialPivLu().solve(dv);
        observe(ot,measured,oq,ov,mass,local);
        V extra=K*ks.solve(estimate.cwiseQuotient(spring));
        const V root=spring.cwiseSqrt();
        double weight=std::min(1.,(K*error-elastic).cwiseQuotient(root).norm()/std::max(1e-12,extra.cwiseQuotient(root).norm()));
        double coherent=0.;
        if(windows.size()==4) {
            V lo=windows.front(),hi=lo;
            for(const V& x:windows) { lo=lo.cwiseMin(x); hi=hi.cwiseMax(x); }
            coherent=attenuation((hi-lo).cwiseQuotient(rise).norm()/(.0001+estimate.cwiseQuotient(rise).norm()));
        }
        double quiet=attenuation(dv.cwiseAbs().maxCoeff()/.055);
        V result=gravity+elastic+drag+ff+still*std::max(quiet,coherent)*weight*extra;
        V hold=gravity+still*coherent*estimate;
        result=hold+(.15+.85*gain.array()).matrix().cwiseProduct(result-hold);
        V edge_g=gravity+.5*local*(initial_support-g), err=difference(rq,q);
        V edge_tau=edge_g+(.8*empty+mass*j.topRows<3>().transpose()*j.topRows<3>())*acceleration+loss.cwiseProduct(rv);
        for(int i=0;i<7;++i) {
            double remaining=std::min(q[i]-low[i],high[i]-q[i]), inward=(q[i]-low[i]<high[i]-q[i])?1.:-1.;
            double tk=rise[i]*.018/band[i], inner=.06*band[i];
            edge_tau[i]+=tk*std::clamp(err[i],-band[i],band[i])+
                rise[i]*.010/speed[i]*std::clamp(rv[i]-v[i],-speed[i],speed[i])+
                inward*unit(1.-remaining/inner)*tk*std::clamp(inward*err[i],0.,inner);
            double edge=smooth((band[i]-remaining)/(.5*band[i]));
            gravity[i]+=edge*(edge_g[i]-gravity[i]);
            result[i]+=edge*(edge_tau[i]-result[i]);
            result[i]=initial[i]+smooth((t-start)/.100)*(result[i]-initial[i]);
            requested[i]=result[i]; headroom[i]=std::max(0.,cap[i]-(result[i]>=gravity[i]?gravity[i]:-gravity[i]));
            bool over=std::abs(v[i])>speed[i] && v[i]*(result[i]-gravity[i])>0.;
            if(over) result[i]=gravity[i];
            bool boundary=(q[i]<=low[i]+.01 && result[i]<gravity[i])||(q[i]>=high[i]-.01 && result[i]>gravity[i]);
            if(boundary) result[i]=gravity[i];
            limited[i]=int(over)+2*int(boundary); peak_limited[i]=std::abs(result[i])>cap[i];
        }
        if(!result.allFinite()) throw std::runtime_error("Invalid torque calculation");
        return result.cwiseMax(-cap).cwiseMin(cap);
    }
};
PYBIND11_MODULE(pi_joint_impedance,m) {
    py::class_<Controller>(m,"Controller")
        .def(py::init<Chain,M,V,V,V,V,V,double,double,double>())
        .def("step",&Controller::step,py::call_guard<py::gil_scoped_release>())
        .def_readwrite("horizon",&Controller::horizon)
        .def_readonly("requested",&Controller::requested).def_readonly("headroom",&Controller::headroom)
        .def_readonly("limited",&Controller::limited).def_readonly("peak_limited",&Controller::peak_limited);
}
