import math

class OmniBasePI:
    def __init__(self, kp=1.5, ki=0.1, max_speed=0.85, vector=True):
        self.kp, self.ki, self.limit, self.vector = kp, ki, max_speed, vector
        self.integral = [0., 0.]

    def compute(self, actual, target, feedforward, dt):
        if dt <= 0:
            raise ValueError("dt must be positive")
        error = [b-a for a,b in zip(actual,target)]
        trial = [i+e*dt for i,e in zip(self.integral,error)]
        raw = [f+self.kp*e+self.ki*i for f,e,i in zip(feedforward,error,trial)]
        scale = min(1., self.limit/max(math.hypot(*raw),1e-12))
        cmd = [v*scale for v in raw] if self.vector else [max(-self.limit,min(self.limit,v)) for v in raw]
        # Conditional integration prevents windup while allowing unwinding.
        for j in range(2):
            if abs(raw[j]-cmd[j]) < 1e-12 or error[j]*(raw[j]-cmd[j]) <= 0:
                self.integral[j] = trial[j]
        return cmd, error
