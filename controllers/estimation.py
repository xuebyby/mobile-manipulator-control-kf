import math
import random

class SensorEstimator:
    """Independent linear Kalman filters for position/velocity; Gaussian sensors."""
    def __init__(self,seed,mode):
        self.rng=random.Random(seed);self.mode=mode;self.sigmas=[.005,.005,math.radians(.2),math.radians(.2)]
        self.states=None;self.command=[0.]*4;self.last=None
    def observe(self,plant,dt):
        z=[v+self.rng.gauss(0,s) for v,s in zip(plant.base+plant.joints,self.sigmas)]
        if self.states is None:
            self.states=[[v,0.,s*s,0.,.01] for v,s in zip(z,self.sigmas)]
        else:
            for i,(state,u,s,tau) in enumerate(zip(self.states,self.command,self.sigmas,(.08,.08,.06,.06))):
                x,v,p,c,d=state;a=math.exp(-dt/tau);h=dt*(1+a)/2;b=dt*(1-a)/2
                x,v=x+h*v+b*u,a*v+(1-a)*u
                noise=.02**2
                p,c,d=p+2*h*c+h*h*d+noise*dt**4/4,a*(c+h*d)+noise*dt**3/2,a*a*d+noise*dt**2
                den=p+s*s;err=z[i]-x
                self.states[i]=[x+p/den*err,v+c/den*err,p*s*s/den,c*s*s/den,max(0.,d-c*c/den)]
        observed=[s[0] for s in self.states] if self.mode=='kf' else z
        velocity=[s[1] for s in self.states] if self.mode=='kf' else ([0.]*4 if self.last is None else [(a-b)/dt for a,b in zip(z,self.last)])
        self.last=z
        return observed,velocity,z
