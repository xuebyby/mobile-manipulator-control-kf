import math

class RobotPlant:
    """Discrete actuator model: exact velocity response, trapezoidal position step.

    States between ticks are defined by linear interpolation for certification.
    """
    def __init__(self, base, joints, gain=1.):
        self.base, self.joints = list(base), list(joints)
        self.velocity = [0.]*4
        self.gain = gain

    def step(self, base_cmd, arm_cmd, dt):
        state = self.base + self.joints
        for i, cmd in enumerate(list(base_cmd)+list(arm_cmd)):
            tau = .08 if i < 2 else .06
            old = self.velocity[i]
            new = self.gain*cmd+(old-self.gain*cmd)*math.exp(-dt/tau)
            state[i] += .5*(old+new)*dt
            self.velocity[i] = new
        self.base, self.joints = state[:2], state[2:]
