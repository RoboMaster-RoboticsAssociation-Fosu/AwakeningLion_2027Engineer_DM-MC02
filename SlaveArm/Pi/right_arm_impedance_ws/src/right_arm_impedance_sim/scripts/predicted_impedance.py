"""Joint efforts for a Cartesian equilibrium, sampled on the H7 feedback clock."""
from collections import deque

import numpy as np
from statics import JOINT_SPEED_LIMIT_RAD_S


CONTROLLER_VERSION = "grant-baseline-20261205"


class PredictiveImpedance:
    """Track the planned equilibrium with separate reference feedforward and measured feedback."""

    def __init__(self, arm, empty_inertia, damping, variant, horizon, bandwidth=16., observer_s=.035):
        if variant != 'blend':
            raise ValueError('Expected Cartesian compliance control')
        self.arm = arm
        self.empty = np.array(empty_inertia, copy=True)
        self.damping = np.asarray(damping)
        self.horizon = horizon
        ratio = np.abs(arm.config['motor_signed_ratio'][:7])
        self.cap = ratio * arm.config['motor_catalogue']['peak_Nm'][:7]
        self.rise = ratio * np.array([36., 160., 48., 120., 14., 14., 6.4])
        self.max_speed = np.full(7, JOINT_SPEED_LIMIT_RAD_S)
        self.travel_band = .100 * self.max_speed
        # The final six percent of the travel blend provides inward support only
        # when a disturbance has displaced the joint from its admissible reference.
        self.inward_band = .06 * self.travel_band
        self.travel_k = self.rise * 0.018 / self.travel_band
        self.travel_d = self.rise * .010 / self.max_speed
        # A series joint compliance bounds the stiffness reachable over the drive link.
        # The drive slew and measured travel rate set the joint-side bounds.
        self.spring_cap = 0.5 * self.rise / self.max_speed
        self.damper_cap = 0.022 * self.rise / self.max_speed
        self.takeover_t = None
        self.omega = bandwidth
        self.history = deque()
        self.window_s = max(.039, observer_s)
        self.load_time = None
        self.balance_windows = deque(maxlen=4)
        self.balance_impulse = np.zeros(7)
        self.load_estimate = np.zeros(7)
        self.motion_activity = 0.
        self.stamp = None
        self.relative_path = deque()
        self.feedback_gain = np.ones(7)
        self.last_ref_t = None
        self.last_ref_v = np.zeros(7)
        self.acc = np.zeros(7)

    def reference_model(self, t, ref_q, ref_v, mass):
        """Advance the delay-free tracking model, then sample its history at the feedback time.

        Planner feedforward is generated on this model. No measured acceleration or motor
        pressure enters its fast tracking loop after the initial synchronization.
        """
        arm = self.arm
        when = max(t + self.horizon, self.model_time)
        duration = when - self.model_time
        count = max(1, int(np.ceil(duration/.004)))
        h = duration/count
        for _ in range(count if h > 0. else 0):
            unloading = (abs(self.model_cmd)<abs(self.model_motor)) | (self.model_cmd*self.model_motor<=0)
            rise = self.rise*h
            allowed = np.where(unloading,np.maximum(rise,np.minimum(abs(self.model_motor),4.*rise)),rise)
            self.model_motor += np.clip(self.model_cmd-self.model_motor,-allowed,allowed)
            _,_,jac = arm.fk(self.model_q)
            inertia = self.empty + mass*jac[:3].T@jac[:3]
            load = arm.gravity(self.model_q) + mass*9.80665*jac[2]
            loss = arm.motion_feedforward(self.model_v,self.model_v,0.)[0] + self.damping*self.model_v
            self.model_v += h*np.linalg.solve(inertia,self.model_motor-load-loss)
            self.model_q += h*self.model_v
        self.model_time = when
        self.history.append((when,self.model_q.copy(),self.model_v.copy()))
        while len(self.history)>1 and self.history[1][0]<=t:
            self.history.popleft()
        s,q0,v0 = self.history[0]
        qm,vm = q0,v0
        if len(self.history)>1 and t>s:
            e,q1,v1 = self.history[1]
            a = (t-s)/(e-s)
            qm,vm = q0+a*(q1-q0),v0+a*(v1-v0)
        _,_,jac = arm.fk(self.model_q)
        inertia = self.empty + mass*jac[:3].T@jac[:3]
        load = arm.gravity(self.model_q) + mass*9.80665*jac[2]
        error = ref_q-self.model_q
        error[6] = np.arctan2(np.sin(error[6]),np.cos(error[6]))
        acc = self.acc + self.omega**2*error + 2.3*self.omega*(ref_v-self.model_v)
        friction = arm.motion_feedforward(self.model_v,self.model_v,0.)[0]
        self.model_cmd = np.clip(load + friction + self.damping*self.model_v + inertia@acc,-self.cap,self.cap)
        # Predict gravity along the planned motion during transit; apply the physical
        # gravity correction relative to the model state at the observation time.
        _,_,current_j = arm.fk(qm)
        at_observation = arm.gravity(qm) + mass*9.80665*current_j[2]
        return qm,vm,self.model_cmd-at_observation

    def observe_load(self, obs, mass, local):
        """Update only on fresh drive time. A gap invalidates the accumulated impulse."""
        # The comparison plant also carries its packet-acceptance timestamp.
        at, eff, oq, ov = obs[:4]
        if self.load_time is not None:
            if at <= self.load_time:
                return
            if at - self.load_time > .100:
                self.balance_windows.clear()
                self.balance_impulse.fill(0.)
                self.load_estimate.fill(0.)
                self.load_time = None
        arm = self.arm
        _,_,oj = arm.fk(oq)
        drive_load = arm.gravity(oq) + mass*9.80665*oj[2] + local*self.sensed_preload
        net = eff-drive_load-arm.motion_feedforward(ov,ov,0.)[0]-self.damping*ov
        if self.load_time is None:
            self.block_start = at
            self.block_v = ov.copy()
            self.previous_net = net
        elif at>self.load_time:
            elapsed = at-self.load_time
            self.balance_impulse += .5*elapsed*(net+self.previous_net)
            duration = at-self.block_start
            if duration>=self.window_s:
                impulse = (self.empty+mass*oj[:3].T@oj[:3])@(ov-self.block_v)
                residual=(self.balance_impulse-impulse)/duration
                self.balance_windows.append(residual)
                self.block_v = ov.copy()
                self.block_start=at
                self.balance_impulse.fill(0.)
            self.previous_net=net
        self.load_time=at
        if len(self.balance_windows)==self.balance_windows.maxlen:
            low=np.min(self.balance_windows,axis=0)
            high=np.max(self.balance_windows,axis=0)
            self.load_estimate = np.maximum(0.,low)+np.minimum(0.,high)

    def step(self, t, q, v, ref_q, ref_v, ref_at, k, d, mass, obs, *, applied=None):
        """Return seven signed joint torques. Only planned motion provides active feedforward."""
        arm = self.arm
        _, _, j = arm.fk(q)
        support = arm.gravity(q) + mass * 9.80665 * j[2]
        if self.takeover_t is None:
            self.takeover_t = t
            self.takeover_q = obs[2].copy()
            _, _, initial_j = arm.fk(self.takeover_q)
            self.initial_support = arm.gravity(self.takeover_q) + mass * 9.80665 * initial_j[2]
            self.initial_effort = np.array(applied if applied is not None else obs[1], copy=True)
            self.sensed_preload = obs[1].copy()-self.initial_support
            self.model_q, self.model_v = q.copy(), np.zeros(7)
            self.model_motor = support.copy()
            self.model_cmd = support.copy()
            self.model_time = t
            self.history.append((t,q.copy(),self.model_v.copy()))
        if ref_at != self.last_ref_t:
            if self.last_ref_t is not None and ref_at > self.last_ref_t and np.any(ref_v):
                self.acc = np.clip((ref_v-self.last_ref_v)/(ref_at-self.last_ref_t), -4., 4.)
            else:
                self.acc.fill(0.)
            self.last_ref_v = ref_v.copy()
            self.last_ref_t = ref_at

        # Referencing the held drive effort prevents an erroneous absolute gravity fit
        # from unloading the arm at entry. Retire the bias away from its measured pose.
        delta = q - self.takeover_q
        delta[6] = np.arctan2(np.sin(delta[6]), np.cos(delta[6]))
        local = np.clip(2. - np.max(np.abs(delta)/self.travel_band), 0., 1.)
        gravity = support + local * (self.initial_effort - self.initial_support)
        err = ref_q - q
        err[6] = np.arctan2(np.sin(err[6]), np.cos(err[6]))
        qm,vm,feedforward = self.reference_model(t,ref_q,ref_v,mass)
        model_error = qm-q
        model_error[6] = np.arctan2(np.sin(model_error[6]),np.cos(model_error[6]))
        speed_error = vm - v
        interval = 0. if self.stamp is None else t-self.stamp
        self.stamp = t
        self.motion_activity = max(np.max(abs(vm)),np.max(abs(ref_v)),self.motion_activity*np.exp(-interval/.50))
        still = 1./(1.+(self.motion_activity/.04)**4)
        # Backtracking is motion that changes direction relative to the moving
        # reference. Monotonic motion and the first push contribute zero. Evaluate
        # it on the joint clock rather than differentiating measured drive speed.
        path = self.relative_path
        path.append((t,model_error.copy()))
        while len(path)>1 and path[1][0]<t-.24:
            path.popleft()
        samples=np.array([point[1] for point in path])
        backtrack=np.sum(np.abs(np.diff(samples,axis=0)),axis=0)-abs(samples[-1]-samples[0])
        authority=1./(1.+(np.maximum(backtrack,0.)/.006)**2)
        recover = -np.expm1(-interval/.8)
        self.feedback_gain=np.minimum(authority,self.feedback_gain+recover*(1.-self.feedback_gain))
        ahead = model_error+0.4*still*self.horizon*speed_error
        model_error = np.sign(model_error)*np.clip(np.sign(model_error)*ahead,0.,abs(model_error))
        null = np.linalg.svd(j, full_matrices=True)[2][-1]
        stiffness = j.T @ (k[:, None]*j) + 4.*np.outer(null, null)
        viscous = j.T @ (d[:, None]*j) + 1.4*np.outer(null, null)
        # Put the task spring and damper in series with their joint-side bounds.
        # K (I + C K)^-1 is symmetric positive semidefinite, including at singularities.
        elastic = stiffness @ np.linalg.solve(np.eye(7) + stiffness/self.spring_cap[:,None], model_error)
        drag = viscous @ np.linalg.solve(np.eye(7) + viscous/self.damper_cap[:,None], speed_error)
        self.observe_load(obs, mass, local)
        extra = stiffness @ np.linalg.solve(np.eye(7)+stiffness/self.spring_cap[:,None],self.load_estimate/self.spring_cap)
        desired = stiffness@model_error-elastic
        # Limit assistance in spring energy coordinates. A Cartesian force couples
        # joints, so clipping each joint to the sign of its own error distorts it.
        norm_extra = np.linalg.norm(extra/np.sqrt(self.spring_cap))
        norm_spring = np.linalg.norm(desired/np.sqrt(self.spring_cap))
        assistance = extra*min(1.,norm_spring/max(norm_extra,1.e-12))
        # If the measured pressure varies between consecutive impulse windows, it
        # cannot justify fast load correction while the arm is in unplanned motion.
        relative_speed=np.max(abs(v-vm))
        coherent = 0.
        if len(self.balance_windows)==self.balance_windows.maxlen:
            scaled = np.array(self.balance_windows)/self.rise
            spread = np.linalg.norm(np.ptp(scaled,axis=0))
            signal = np.linalg.norm(self.load_estimate/self.rise)
            coherent = 1./(1.+(spread/(.0001+signal))**4)
        quiet = 1./(1.+(relative_speed/.055)**4)
        command = gravity + elastic + drag + feedforward + still*max(quiet,coherent)*assistance
        remaining = np.minimum(q-arm.low, arm.high-q)
        edge = np.clip((self.travel_band-remaining)/(.5*self.travel_band), 0., 1.)
        edge *= edge*(3.-2.*edge)
        edge_support = gravity + .5*local*(self.initial_support-support)
        edge_effort = (edge_support + self.travel_k*np.clip(err,-self.travel_band,self.travel_band)
            + self.travel_d*np.clip(ref_v-v,-self.max_speed,self.max_speed)
            + (.80*self.empty+mass*j[:3].T@j[:3])@self.acc + self.damping*ref_v)
        # Limit delayed corrections during repeated reversals. Near a travel
        # boundary, independently retain the calibrated low-gain restoring law.
        support_hold = gravity + still*coherent*self.load_estimate
        gain = .15+.85*self.feedback_gain
        command = support_hold + gain*(command-support_hold)
        # Only displacement from the feasible reference toward a hard stop
        # can request this additional inward torque. Entry at the reference is bumpless.
        inward = np.where(q-arm.low < arm.high-q,1.,-1.)
        inward_error = np.maximum(0.,inward*err)
        margin_ratio = np.clip(1.-remaining/self.inward_band,0.,1.)
        edge_effort += inward*margin_ratio*self.travel_k*np.minimum(inward_error,self.inward_band)
        command += edge*(edge_effort-command)
        gravity += edge*(edge_support-gravity)
        engage = np.clip((t-self.takeover_t)/.100, 0., 1.)
        command = self.initial_effort + engage**2*(3.-2.*engage)*(command-self.initial_effort)
        self.requested = command.copy()
        self.headroom = np.maximum(0., self.cap-np.where(command>=gravity,gravity,-gravity))
        # H7 brakes with its current velocity. A host sample in transit can
        # suppress accelerating effort; reversing torque on that sample pumps
        # energy into a light joint after it has already changed direction.
        over = (abs(v)>self.max_speed)&(v*(command-gravity)>0.)
        command = np.where(over,gravity,command)
        edge_limit = ((q<=arm.low+.01)&(command<gravity)) | ((q>=arm.high-.01)&(command>gravity))
        command = np.where(edge_limit,gravity,command)
        self.limited = over.astype(int) + 2*edge_limit
        self.peak_limited = abs(command)>self.cap
        return np.clip(command,-self.cap,self.cap)
