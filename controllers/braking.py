"""Zero-command coast certification for the discrete first-order plant."""
import copy
import math
import mobile_manipulator as m

def stopping_bound(plant, dt):
    distances=[abs(v)*dt*.5*(1+math.exp(-dt/tau))/(1-math.exp(-dt/tau))
               for v,tau in zip(plant.velocity,(.08,.08,.06,.06))]
    return math.hypot(*distances[:2])+sum(m.LINK_LENGTHS)*distances[2]+m.LINK_LENGTHS[1]*distances[3]

def certify_braking(plant, clearance, dt):
    probe=copy.deepcopy(plant)
    lower=clearance(probe.base,probe.joints,probe.base,probe.joints)
    if lower-stopping_bound(probe,dt) > .06:
        return lower-stopping_bound(probe,dt)
    for _ in range(40):
        b,q=probe.base[:],probe.joints[:]
        probe.step((0.,0.),(0.,0.),dt)
        lower=min(lower,clearance(b,q,probe.base,probe.joints))
        if lower <= .06: return lower
    tail=clearance(probe.base,probe.joints,probe.base,probe.joints)-stopping_bound(probe,dt)
    return min(lower,tail)

def approach_scale(reference_time, event_times, window=.8, minimum=.12):
    remaining=min((t-reference_time for t in event_times if t>=reference_time),default=window)
    u=max(0.,min(1.,remaining/window))
    return minimum+(1-minimum)*u*u*(3-2*u)
