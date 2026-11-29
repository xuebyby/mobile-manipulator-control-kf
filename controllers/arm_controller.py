from .base_controller import OmniBasePI

class JointPI(OmniBasePI):
    def __init__(self, kp=3., ki=0.15, max_speed=1.65):
        super().__init__(kp, ki, max_speed, vector=False)
