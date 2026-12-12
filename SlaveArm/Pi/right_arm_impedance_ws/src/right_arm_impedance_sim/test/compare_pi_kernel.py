"""Check torque and limiter decisions against the original controller, in joint units."""
import json
import numpy as np
from pi_controller import PiController
from predicted_impedance import PredictiveImpedance
from statics import Arm

arm = Arm()
settings = arm.config['combined_impedance']
k,d = (np.r_[settings['linear_'+key],settings['angular_'+key]] for key in ('stiffness','damping'))
err = 0.
count = 0
for mass in (0., .4):
    for q0 in arm.config['poses_rad']+[[0.]*7]:
        init=(arm,arm.empty_joint_inertia(),arm.config['cartesian_simulation']['joint_damping_Nms_per_rad'],'blend',.04)
        python, native = PredictiveImpedance(*init), PiController(*init)
        for i in range(140):
            t=i*.01
            q=np.array(q0)+.01*np.sin(4*t+np.arange(7))
            v=.04*np.cos(4*t+np.arange(7))
            if i%3==0:
                measured = arm.gravity(q)+np.sin(i*.1+np.arange(7))*.04
                obs=(t,measured,q,v)
            if 50<=i<53: v=v.copy();v[6]=2.1
            args=(t,q,v,q+.025,v*.7,t,k,d,mass,obs)
            a,b=python.step(*args),native.step(*args)
            err=max(err,float(np.max(np.abs(a-b))))
            np.testing.assert_allclose(b,a,rtol=1e-5,atol=2e-5)
            np.testing.assert_array_equal(python.limited,native.limited)
            np.testing.assert_array_equal(python.peak_limited,native.peak_limited)
            count+=1
print(json.dumps(dict(samples=count,max_abs_nm=err)))
