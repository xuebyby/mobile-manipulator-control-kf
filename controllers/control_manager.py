import math
import time
from bisect import bisect_right
from .base_controller import OmniBasePI
from .arm_controller import JointPI
from .robot_plant import RobotPlant
from .metrics import summary
from .braking import approach_scale, certify_braking
import mobile_manipulator as m


def execute(scene, frames, mode, robust=False, dt=.02, adaptive=True, smooth_approach=False, braking_check=False, sensor=None):
    if mode not in ('feedforward','full_pi'):
        raise ValueError('mode must be feedforward or full_pi')
    if not frames or dt <= 0:
        raise ValueError("nonempty frames and positive dt required")
    times = tuple(f['t'] for f in frames)
    bt = m.MotionTrack(times, tuple(tuple(f['base']) for f in frames))
    qt = m.MotionTrack(times, tuple(tuple(f['joints']) for f in frames))
    plant = RobotPlant(bt.at(0), qt.at(0), .9 if robust and sensor is None else 1.)
    if sensor is None:
        plant.base[0] += .05 if robust else .01
        plant.joints[0] += math.radians(3) if robust else .01
    bc, ac = OmniBasePI(), JointPI()
    records=[]; clock=0.; ref=0.; costs=[]; minimum=1e9; events={}
    status='timeout'; settled=0.; slowdown=0.; diagnostic=None
    event_times=[f['t'] for i,f in enumerate(frames) if f['phase'] in ('grasp','release') and (i==0 or frames[i-1]['phase']!=f['phase'])]
    brake_min=math.inf
    def clearance(b,q,b1,q1):
        return m.overlap_clearance(scene,m.MotionTrack((0.,1.),(tuple(b),tuple(b1))),m.MotionTrack((0.,1.),(tuple(q),tuple(q1))),0.,1.)
    initial=clearance(plant.base,plant.joints,plant.base,plant.joints)
    if initial <= m.MIN_CLEARANCE:
        return dict(status='unsafe_initial_state', success=False, records=[], min_clearance_m=initial)
    minimum=initial
    while clock < times[-1]*3+10:
        b,q=bt.at(ref),qt.at(ref)
        if sensor is None:
            observed=plant.base+plant.joints; observed_velocity=plant.velocity; measured=observed
        else: observed,observed_velocity,measured=sensor.observe(plant,dt)
        ob,oq=observed[:2],observed[2:]
        eb=math.dist(b,plant.base); eq=math.dist(q,plant.joints)
        ee=math.dist(m.forward(b,q)[-1],m.forward(plant.base,plant.joints)[-1])
        records.append(dict(t=clock,reference_t=ref,base=plant.base[:],joints=plant.joints[:],base_ref=b,joints_ref=q,base_error=eb,joint_error=eq,ee_error=ee,observed=observed,measured=measured,estimation_error=math.dist(ob,plant.base)))
        if ref >= times[-1]:
            settled = settled+dt if math.dist(b,ob)<.02 and math.dist(q,oq)<.01 and max(map(abs,observed_velocity))<.02 else 0.
            if settled >= .3:
                status='completed'; break
        speed = .5 if adaptive and (math.dist(b,ob)>.05 or math.dist(q,oq)>.05) else 1.
        if smooth_approach: speed=min(speed,approach_scale(ref,event_times))
        if speed < 1: slowdown += dt
        nextref=min(times[-1],ref+dt*speed)
        # Align to recorded knots so feedforward never skips a trajectory corner.
        k=bisect_right(times,ref+1e-9)
        if k<len(times): nextref=min(nextref,times[k])
        phase=frames[min(bisect_right(times,nextref)-1,len(frames)-1)]['phase']
        if phase in ('grasp','release') and phase not in events:
            goal=scene.pickup if phase=='grasp' else scene.dropoff
            event_error=math.dist(m.forward(ob,oq)[-1],goal)
            if event_error>.03 or max(map(abs,observed_velocity))>.05:
                nextref=ref
            else: events[phase]=dict(t=clock,error_m=event_error,true_error_m=math.dist(m.forward(plant.base,plant.joints)[-1],goal))
        ff=[(v-u)/dt for u,v in zip(b,bt.at(nextref))]
        fq=[(v-u)/dt for u,v in zip(q,qt.at(nextref))]
        start=time.perf_counter()
        vb=bc.compute(ob,b,ff,dt)[0] if mode=='full_pi' else ff
        vq=ac.compute(oq,q,fq,dt)[0] if mode=='full_pi' else fq
        costs.append((time.perf_counter()-start)*1000)
        oldb,oldq=plant.base[:],plant.joints[:]
        oldvelocity=plant.velocity[:]
        if sensor is not None:
            import copy
            prediction=copy.deepcopy(plant)
            prediction.base=ob[:];prediction.joints=oq[:];prediction.velocity=list(observed_velocity)
            prediction.step(vb,vq,dt)
            if clearance(ob,oq,prediction.base,prediction.joints) <= .06:
                status='estimated_safety_stop';break
            sensor.command=list(vb)+list(vq)
        plant.step(vb,vq,dt)
        lower=clearance(oldb,oldq,plant.base,plant.joints)
        brake_lower=certify_braking(plant,clearance,dt) if braking_check else lower
        if lower <= m.MIN_CLEARANCE or brake_lower <= m.MIN_CLEARANCE:
            pivot,elbow,tip=m.forward(plant.base,plant.joints)
            components=dict(base=scene.point_clearance(pivot,m.BASE_RADIUS),
                link1=scene.segment_clearance(pivot,elbow,m.LINK_RADIUS),
                link2=scene.segment_clearance(elbow,tip,m.LINK_RADIUS),
                tip=scene.point_clearance(tip,m.CARGO_RADIUS))
            diagnostic=dict(t=clock,reference_t=ref,phase=phase,base_error=eb,joint_error=eq,
                base_command=vb,arm_command=vq,actual_velocity=oldvelocity,
                proposed_base=plant.base[:],proposed_joints=plant.joints[:],
                rejected_clearance_lower_bound_m=lower,braking_lower_bound_m=brake_lower,endpoint_clearances=components,
                closest_endpoint_component=min(components,key=components.get),
                reference_speed_scale=speed,slowdown_s=slowdown)
            plant.base,plant.joints=oldb,oldq
            plant.velocity=oldvelocity
            status='safety_stop' if lower <= m.MIN_CLEARANCE else 'braking_guard_stop'; break
        minimum=min(minimum,lower)
        brake_min=min(brake_min,brake_lower)
        clock+=dt; ref=nextref
    success=status=='completed' and 'grasp' in events and 'release' in events and all(e.get('true_error_m',e['error_m']) <= .03 for e in events.values())
    return dict(status=status,success=success,records=records,events=events,smooth_approach=smooth_approach,braking_check=braking_check,braking_min_m=brake_min if math.isfinite(brake_min) else None,diagnostic=diagnostic,slowdown_s=slowdown,adaptive=adaptive,
                base=summary([r['base_error'] for r in records]),joint=summary([r['joint_error'] for r in records]),
                ee=summary([r['ee_error'] for r in records]), min_clearance_m=minimum,
                elapsed_s=clock, completion_s=clock if success else None,
                settling_hold_s=settled,controller_max_ms=max(costs,default=0), controller_mean_ms=sum(costs)/max(1,len(costs)))
