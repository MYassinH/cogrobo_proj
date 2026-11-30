"""Bounded normal-pose IK proposals; MoveIt must approve every proposed path.

This module has no ROS publishers or robot commands. It runs in a worker so the
existing controller's heartbeat, cancellation and transform handling continue.
"""
from dataclasses import dataclass
import math
import time
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from flower_geometry import Transform,compose,inverse,rotate

_worker_generation=None


def initialize_preparation_worker(generation):
    """Receive the shared cancellation generation when a spawned worker starts."""
    global _worker_generation
    _worker_generation=generation


class _CancelledGeneration:
    def __init__(self,generation):self.generation=generation
    def is_set(self):return _worker_generation is not None and _worker_generation.value!=self.generation


def search_in_process(generation,model,positions,offset,world_from_root,center,normal,
                      requested,preferred,margin,previous=(),budget=20.):
    return normal_candidates(model,positions,offset,world_from_root,center,normal,
        requested,preferred,margin,previous,_CancelledGeneration(generation),budget)


@dataclass(frozen=True)
class NormalCandidate:
    joints: tuple
    marker: tuple
    wrist: Transform
    distance: float
    margin: float
    condition: float
    score: float


def standoff_options(requested, preferred, margin):
    """Try the requested marker first, then safe positions on the SAME normal."""
    if not all(math.isfinite(v) for v in (requested,preferred,margin)):
        raise ValueError('Non-finite preparation distance')
    minimum=max(.05,margin+.03)
    values=[]
    for value in (requested,preferred,min(.35,max(.20,preferred+.05)),.125,.10,.075,minimum,min(.35,max(.25,preferred+.10))):
        if minimum<=value<=.35 and all(abs(value-v)>.004 for v in values):values.append(float(value))
    return tuple(values)


def normal_candidates(model,positions,offset,world_from_root,center,normal,
                      requested,preferred,margin,previous=(),stop=None,budget=20.):
    """Return joint-bounded IK endpoints, retaining pointing-axis roll freedom.

    A candidate is only a mathematical proposal, never a collision approval.
    The original controller validates the approach and connector with MoveIt.
    """
    began=time.monotonic();deadline=began+budget
    q0=np.asarray([positions[n] for n in model.names]);lower=model.lower+.02;upper=model.upper-.02
    if not np.all(np.isfinite(q0)) or np.any(lower>=upper):raise ValueError('Invalid arm joint state or reserve')
    offset=np.asarray(offset,dtype=float);normal=np.asarray(normal,dtype=float);normal/=np.linalg.norm(normal)
    center=np.asarray(center,dtype=float);root_from_world=inverse(world_from_root)
    inward=-np.asarray(rotate(root_from_world.rotation,normal));rng=np.random.default_rng(316)
    seeds=[q0,*[np.asarray(q,dtype=float) for q in previous],(lower+upper)/2]
    seeds.extend(rng.uniform(lower,upper) for _ in range(12))
    candidates=[];attempts=0;options=standoff_options(requested,preferred,margin)

    class OutOfTime(Exception):pass

    for priority,distance in enumerate(options):
        if time.monotonic()>=deadline:break
        point_budget=max(.25,min(4.,budget/max(1,len(options))))
        point_deadline=min(deadline,time.monotonic()+point_budget)
        marker=center+distance*normal
        goal=np.asarray(compose(root_from_world,Transform(tuple(marker),(0.,0.,0.,1.))).translation)
        at_distance=[]
        for seed in seeds:
            if time.monotonic()>=point_deadline:break
            if stop is not None and stop.is_set():raise ValueError('Preparation cancelled')
            cache={}
            def evaluate(q):
                if stop is not None and stop.is_set():raise ValueError('Preparation cancelled')
                if time.monotonic()>=point_deadline:raise OutOfTime()
                if 'q' in cache and np.array_equal(q,cache['q']):return cache['value']
                state=dict(positions);state.update(zip(model.names,q));T,J=model.pose(state)
                arm_offset=T[:3,:3]@offset;tip=T[:3,3]+arm_offset;axis=T[:3,0]
                tip_jac=J[:3]+np.cross(J[3:].T,arm_offset).T
                axis_jac=np.cross(J[3:].T,axis).T
                value=(np.r_[10.*(tip-goal),axis-inward],np.vstack((10.*tip_jac,axis_jac)),T,J)
                cache.update(q=q.copy(),value=value);return value
            try:
                attempts+=1
                result=least_squares(lambda q:evaluate(q)[0],np.clip(seed,lower+1e-7,upper-1e-7),
                    jac=lambda q:evaluate(q)[1],bounds=(lower,upper),max_nfev=110,
                    ftol=1e-8,xtol=1e-8,gtol=1e-8)
                residual,jac,T,J=evaluate(result.x)
            except OutOfTime:break
            if np.linalg.norm(residual[:3])>.003 or np.linalg.norm(residual[3:])>.005:continue
            if any(np.max(np.abs(result.x-np.asarray(c.joints)))<.12 for c in at_distance):continue
            joint_margin=float(np.min(model.margins(result.x)))
            # The pointing task has five independent dimensions; ignore the
            # redundant axis residual when measuring task conditioning.
            singular=np.linalg.svd(jac,compute_uv=False);condition=float(singular[0]/max(singular[4],1e-9))
            score=priority*100.+float(np.linalg.norm(result.x-q0))+.001*float(np.sum(1./(model.margins(result.x)+.05)**2))+.01*max(0.,condition-30.)
            wrist=compose(world_from_root,Transform(tuple(T[:3,3]),tuple(Rotation.from_matrix(T[:3,:3]).as_quat())))
            candidate=NormalCandidate(tuple(float(v) for v in result.x),tuple(float(v) for v in marker),wrist,
                                      distance,joint_margin,condition,score)
            at_distance.append(candidate)
            if len(at_distance)>=3:break
        candidates.extend(sorted(at_distance,key=lambda c:c.score))
    return {'candidates':candidates,'attempts':attempts,'seconds':time.monotonic()-began,
            'requested_distance':requested,'options':options}
