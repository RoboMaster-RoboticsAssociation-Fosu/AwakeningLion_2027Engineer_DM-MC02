"""ROS simulation bindings for the same C++ algorithms built for Pi."""
import numpy as np
import pi_load_control


def native_tuning(arm, config, peak, sustained):
    """Load ROS/YAML configuration into the fixed native controller contract."""
    tuning = pi_load_control.Tuning()
    tuning.peak, tuning.continuous = peak, sustained
    tuning.low, tuning.high = arm.low, arm.high
    tuning.integral_gain = np.asarray(config['bias_rate'])
    tuning.return_damping = config['bias_direction_damping_Ns_m']
    tuning.search_period = config['posture_search_period_s']
    tuning.smoothing = config['posture_smoothing_s']
    tuning.posture_speed = config['posture_speed_rad_s']
    tuning.demand_scale = config['posture_speed_scale_N']
    tuning.search_step = config['posture_search_step_rad']
    tuning.distance_cost = config['posture_distance_cost']
    return tuning


class LoadControl:
    """Adapt delayed simulator feedback to the native controller interface."""

    def __init__(self, arm, config, peak, sustained):
        self.native = pi_load_control.LoadControl(native_tuning(arm, config, peak, sustained))
        self.last_stamp = None

    @property
    def bias(self):
        return self.native.bias

    @property
    def wrench(self):
        return self.native.wrench

    def reset(self):
        """Rebase persistent compensation on ownership changes."""
        self.native.reset()
        self.last_stamp = None

    def step(self, sample, reference, reference_velocity, k, d):
        """Apply a sample with a device-clock-correlated simulation receipt."""
        fields = list(sample)
        if fields[5] is not None:
            fields[5] = round(fields[5] * 1000) & 0xffffffff
        effort = self.native.step(*fields, reference, reference_velocity, k, d)
        self.last_stamp = sample[0]
        return effort


class RedundantPosture:
    """Route native posture requests through the simulator's collision scene."""

    def __init__(self, arm, sustained, config):
        self.native = pi_load_control.RedundantPosture(native_tuning(arm, config, sustained, sustained))
        self.reset()

    def reset(self):
        self.native.reset()
        self.offset = np.zeros(7)
        self.capacity = 0.
        self.nominal_capacity = 0.

    def update(self, t, dt, reference, direction, *, payload, com_tool, fingers, contacts=None):
        clear = None if contacts is None else lambda a, b: contacts.clear_fraction(a, b) == 1.
        q, v, self.nominal_capacity, self.capacity = self.native.step(
            t, dt, reference, direction, payload, com_tool, fingers, clear)
        self.offset = q - reference
        return q, v
