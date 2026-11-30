"""Five-dimensional task-priority joint control with a two-dimensional null space."""
from dataclasses import dataclass
from functools import lru_cache
from itertools import combinations
import math
import numpy as np
from flower_posture import rotation


def skew(v):
    x,y,z=v
    return np.array([[0.,-z,y],[z,0.,-x],[-y,x,0.]])


def pointing_basis(axis):
    reference=np.array([0.,0.,1.]) if abs(axis[2])<.9 else np.array([0.,1.,0.])
    first=np.cross(axis,reference);first/=np.linalg.norm(first)
    return np.vstack((first,np.cross(axis,first)))


def task_geometry(model,positions,offset):
    T,J=model.pose(positions);r=T[:3,:3]@np.asarray(offset)
    B=pointing_basis(T[:3,0])
    return T[:3,3]+r,T[:3,0],np.vstack((J[:3]-skew(r)@J[3:],B@J[3:])),B


def project_polygon(A,b,desired):
    """Exact Euclidean projection onto a 2-D polytope by clipping its edges."""
    polygon=[np.array([-4.,-4.]),np.array([4.,-4.]),np.array([4.,4.]),np.array([-4.,4.])]
    for row,bound in zip(A,b):
        if not polygon:return None
        result=[];previous=polygon[-1];prev_value=float(row@previous-bound)
        for current in polygon:
            value=float(row@current-bound)
            if (value<=1e-10)!=(prev_value<=1e-10):
                fraction=prev_value/(prev_value-value)
                result.append(previous+fraction*(current-previous))
            if value<=1e-10:result.append(current)
            previous=current;prev_value=value
        polygon=result
    if not polygon:return None
    if np.all(A@desired<=b+1e-10):return desired
    closest=None;distance=float('inf')
    for a,c in zip(polygon,polygon[1:]+polygon[:1]):
        edge=c-a;fraction=np.clip(np.dot(desired-a,edge)/max(np.dot(edge,edge),1e-20),0.,1.)
        point=a+fraction*edge;d=float(np.sum((point-desired)**2))
        if d<distance:closest=point;distance=d
    return closest


@lru_cache(maxsize=4)
def vertex_triples(rows):
    return np.asarray(list(combinations(range(rows),3)))


def maximal_task_scale(N,primary,lower,upper,desired):
    """Maximise task scale over the complete feasible interval, then choose posture.

    Acceleration bounds can exclude scale zero while allowing intermediate
    scales. A bisection starting at zero incorrectly rejects these commands.
    This bounded three-variable LP enumerates vertices in one batched solve.
    """
    A=np.vstack((N,-N));b=np.r_[upper-primary,-lower+primary]
    z=project_polygon(A,b,desired)
    if z is not None:return 1.,z
    C=np.vstack((np.column_stack((N,primary)),np.column_stack((-N,-primary)),[0.,0.,1.],[0.,0.,-1.]))
    d=np.r_[upper,-lower,1.,0.];indices=vertex_triples(len(d));matrices=C[indices]
    selected=np.abs(np.linalg.det(matrices))>1e-12
    if not np.any(selected):return None
    vertices=np.linalg.solve(matrices[selected],d[indices[selected]][...,None])[...,0]
    valid=np.all(vertices@C.T<=d+1e-10,axis=1)
    if not np.any(valid):return None
    candidates=vertices[valid];best=candidates[np.argmax(candidates[:,2])]
    scale=float(np.clip(best[2],0.,1.))
    z=project_polygon(A,np.r_[upper-primary*scale,-lower+primary*scale],desired)
    return scale,best[:2] if z is None else z


def cylinder_ray_scale(model, positions, offset, dq, normal, center, radius, horizon=.15):
    """Only shorten an approved joint ray; verify actual nonlinear fingertip FK."""
    p,_,_,_=task_geometry(model,positions,offset)
    n=np.asarray(normal,dtype=float);n/=np.linalg.norm(n);center=np.asarray(center)
    radial=p-center-n*float((p-center)@n)
    bound=max(float(np.linalg.norm(radial)),radius-min(.0001,.004*radius))
    q=np.asarray([positions[name] for name in model.names]);factor=1.
    for _ in range(13):
        safe=True
        for t in (horizon/3.,2*horizon/3.,horizon):
            state=dict(positions);state.update(zip(model.names,q+t*factor*dq))
            pp,_,_,_=task_geometry(model,state,offset)
            d=pp-center;radial=d-n*float(d@n)
            if np.linalg.norm(radial)>bound+1e-9:safe=False;break
        if safe:return factor
        factor*=.5
    return 0.


def limit_approved_velocity(model,positions,offset,dq,requested_velocity,requested_omega,
                            normal,center,tolerance,margin,cylinder_radius=None,hemisphere_radius=None):
    """Scale a still-valid collision-approved ray against the latest request.

    Only slowing along an approved joint-space ray is allowed. New directions
    require a new collision approval. This keeps ordinary cursor updates moving
    while applying current outward/approach limits on every output cycle.
    """
    p,axis,J,_=task_geometry(model,positions,offset);_,wrist_J=model.pose(positions)
    dq=np.asarray(dq).copy()
    if cylinder_radius is not None or hemisphere_radius is not None:dq[np.abs(dq)<1e-10]=0.
    v=J[:3]@dq;wanted=np.asarray(requested_velocity);factor=1.
    speed=np.linalg.norm(v);target_speed=np.linalg.norm(wanted);epsilon=.0001
    if speed>.001 and target_speed>.001 and np.dot(v,wanted)<.5*speed*target_speed:
        return np.zeros(7),0.
    if speed>target_speed+epsilon:factor=min(factor,(target_speed+epsilon)/speed)
    normal=np.asarray(normal);distance=float((p-np.asarray(center))@normal)
    radial=p-np.asarray(center)-distance*normal;radius=np.linalg.norm(radial)
    if radius>tolerance:
        away=radial/radius;outward=float(v@away)
        if outward>epsilon:factor=min(factor,(max(0.,float(wanted@away))+epsilon)/outward)
    axial=float(v@normal)
    if axial < -epsilon or (distance<=margin and axial < -1e-9):
        allowed=min(max(0.,-float(wanted@normal))+epsilon,2.*max(0.,distance-margin))
        factor=min(factor,allowed/max(-axial,1e-12))
    omega=wrist_J[3:]@dq;pointing=omega-axis*float(omega@axis)
    wanted_w=np.asarray(requested_omega);w_norm=np.linalg.norm(pointing);limit=np.linalg.norm(wanted_w)
    if w_norm>.003 and limit>.003 and pointing@wanted_w<0.:return np.zeros(7),0.
    if w_norm>limit+.003:factor=min(factor,(limit+.003)/w_norm)
    q=np.asarray([positions[n] for n in model.names])
    for i,value in enumerate(dq):
        if value>0.:factor=min(factor,max(0.,(model.upper[i]-q[i])/(.1*value)))
        elif value<0.:factor=min(factor,max(0.,(model.lower[i]-q[i])/(.1*value)))
    factor=max(0.,min(1.,factor))
    if cylinder_radius is not None and factor>0.:
        factor*=cylinder_ray_scale(model,positions,offset,dq*factor,normal,center,cylinder_radius)
    if hemisphere_radius is not None and factor>0.:
        factor*=hemisphere_ray_scale(model,positions,offset,dq*factor,normal,center,hemisphere_radius,margin)
    return dq*factor,factor


def hemisphere_ray_scale(model,positions,offset,dq,normal,center,radius,margin,horizon=.15):
    """Check the curved cap and flower plane at actual nonlinear FK samples."""
    p,_,_,_=task_geometry(model,positions,offset)
    n=np.asarray(normal,dtype=float);n/=np.linalg.norm(n);center=np.asarray(center)
    bound=max(float(np.linalg.norm(p-center)),radius-min(.0001,.004*radius))
    floor=min(margin,float((p-center)@n))
    q=np.asarray([positions[name] for name in model.names]);factor=1.
    for _ in range(13):
        safe=True
        for t in (horizon/3.,2*horizon/3.,horizon):
            state=dict(positions);state.update(zip(model.names,q+t*factor*dq))
            pp,_,_,_=task_geometry(model,state,offset);d=pp-center
            if np.linalg.norm(d)>bound+1e-9 or d@n<floor-1e-9:safe=False;break
        if safe:return factor
        factor*=.5
    return 0.


@dataclass
class JointSolution:
    velocities: np.ndarray
    joints: np.ndarray
    path: tuple
    scale: float
    null_speed: float
    task_error: float
    condition: float
    tip_error: float
    pointing_error: float
    margin: float


def posture_cost(model,state,offset,directions):
    q=np.asarray([state[n] for n in model.names])
    _,_,J,_=task_geometry(model,state,offset)
    sv=np.linalg.svd(J,compute_uv=False)
    condition=float(sv[0]/max(sv[-1],1e-9))
    margin=np.maximum(model.margins(q),0.)
    cost=float(np.sum((.1/(margin+.1))**2))+.02*math.log1p(condition)**2
    if directions:
        inverse=np.linalg.pinv(J,rcond=1e-6)
        for direction in directions:
            d=np.asarray(direction);length=np.linalg.norm(d)
            if length>1e-8:cost+=.01*float(np.sum((inverse@np.r_[d/length,0.,0.])**2))/len(directions)
    return cost


def solve_posture(model,positions,offset,tip_velocity,pointing_omega,directions=(),previous=None,
                  dt=.05,horizon=.15,max_joint_speed=.35,singularity_lower=17.,singularity_hard=30.,plane=None,cylinder=None,hemisphere=None,joint_speed_scale=.3,max_angular_speed=.2):
    """Preserve tip XYZ and two pointing rates; optimise the remaining motion.

    The primary task is scaled uniformly only when joint/acceleration limits or
    task singularities require it. Null-space motion cannot alter that task.
    Collision validity is checked asynchronously by the ROS controller.
    """
    q=np.asarray([positions[n] for n in model.names]);p,axis,J,B=task_geometry(model,positions,offset)
    U,sv,Vh=np.linalg.svd(J,full_matrices=True)
    if sv[-1]<1e-5:return None
    inverse=Vh[:5].T@np.diag(1./sv)@U.T;N=Vh[5:].T
    task=np.r_[tip_velocity,B@np.asarray(pointing_omega)]
    primary=inverse@task
    gradient=[];epsilon=.001
    for column in N.T:
        costs=[]
        for sign in (-1.,1.):
            state=dict(positions);state.update(zip(model.names,q+sign*epsilon*column))
            costs.append(posture_cost(model,state,offset,directions))
        gradient.append((costs[1]-costs[0])/(2.*epsilon))
    desired=-.12*np.asarray(gradient)
    length=np.linalg.norm(desired)
    desired*=min(1.,.15/max(length,1e-12))
    if length<.002:desired[:]=0.
    previous=np.zeros(7) if previous is None else np.asarray(previous)
    desired=.7*(N.T@previous)+.3*desired
    if not 0.<joint_speed_scale<=1. or not (np.isfinite(max_joint_speed) and max_joint_speed>0.):
        raise ValueError('Invalid joint speed scaling')
    limit=np.minimum(model.velocity*joint_speed_scale,max_joint_speed)
    lower_distance=model.lower-q;upper_distance=model.upper-q
    if cylinder is not None or hemisphere is not None:
        # A valid planner endpoint can lie beyond the posture controller's
        # additional margin. Permit only inward recovery there; requiring the
        # entire reserve in one horizon can make every motion infeasible.
        lower_distance=np.minimum(lower_distance,0.)
        upper_distance=np.maximum(upper_distance,0.)
    lower=np.maximum(-limit,np.clip(lower_distance/horizon,-limit,limit))
    upper=np.minimum(limit,np.clip(upper_distance/horizon,-limit,limit))
    # Acceleration limits are subordinate to the one-sided position limits.
    acceleration=.8*min(.1,max(.02,dt))
    lower=np.maximum(lower,np.minimum(previous-acceleration,upper))
    upper=np.minimum(upper,np.maximum(previous+acceleration,lower))
    optimum=maximal_task_scale(N,primary,lower,upper,desired)
    if optimum is None:return None
    scale,z=optimum
    velocity=scale*primary+N@z
    condition=float(sv[0]/sv[-1])
    # JointJog retains Servo collision/position/velocity guards, but has no
    # Cartesian singularity scaling. Check the actual five-dimensional task here.
    future=dict(positions);future.update(zip(model.names,q+.05*velocity))
    _,_,future_J,_=task_geometry(model,future,offset)
    next_sv=np.linalg.svd(future_J,compute_uv=False)
    next_condition=float(next_sv[0]/max(next_sv[-1],1e-12))
    if condition>singularity_lower and next_condition>condition+1e-5:
        factor=max(0.,min(1.,(singularity_hard-condition)/(singularity_hard-singularity_lower)))
        velocity*=factor;scale*=factor
    _,wrist_J=model.pose(positions)
    factor=min(1.,max_angular_speed/max(np.linalg.norm(wrist_J[3:]@velocity),1e-12))
    velocity*=factor;scale*=factor
    max_tip_error=max_pointing_error=0.;path=[]
    for t in (horizon/3.,2.*horizon/3.,horizon):
        step=q+t*velocity;state=dict(positions);state.update(zip(model.names,step))
        pp,aa,_,_=task_geometry(model,state,offset)
        expected=p+np.asarray(tip_velocity)*scale*t
        w=np.asarray(pointing_omega);angle=np.linalg.norm(w)*scale*t
        expected_axis=rotation(w,angle)@axis if angle>1e-12 else axis
        max_tip_error=max(max_tip_error,float(np.linalg.norm(pp-expected)))
        max_pointing_error=max(max_pointing_error,float(np.arccos(np.clip(aa@expected_axis,-1.,1.))))
        path.append(step)
    if max_tip_error>.0005 or max_pointing_error>.005:
        factor=min(1.,math.sqrt(.0005/max(max_tip_error,1e-12)),math.sqrt(.005/max(max_pointing_error,1e-12)))*.9
        velocity*=factor;scale*=factor
        path=[q+t*velocity for t in (horizon/3.,2.*horizon/3.,horizon)]
        max_tip_error*=factor*factor;max_pointing_error*=factor*factor
    if plane is not None:
        normal,center,margin=plane;normal=np.asarray(normal);center=np.asarray(center)
        floor=min(margin,float((p-center)@normal))
        for _ in range(12):
            safe=True
            for step in path:
                state=dict(positions);state.update(zip(model.names,step))
                pp,_,_,_=task_geometry(model,state,offset)
                if (pp-center)@normal<floor-1e-9:safe=False;break
            if safe:break
            velocity*=.5;scale*=.5
            path=[q+t*velocity for t in (horizon/3.,2.*horizon/3.,horizon)]
        if not safe:velocity[:]=0.;scale=0.;path=[q.copy() for _ in range(3)]
    if cylinder is not None:
        normal,center,radius=cylinder
        factor=cylinder_ray_scale(model,positions,offset,velocity,normal,center,radius,horizon)
        velocity*=factor;scale*=factor
        path=[q+t*velocity for t in (horizon/3.,2*horizon/3.,horizon)]
    if hemisphere is not None:
        normal,center,radius,margin=hemisphere
        factor=hemisphere_ray_scale(model,positions,offset,velocity,normal,center,radius,margin,horizon)
        velocity*=factor;scale*=factor
        path=[q+t*velocity for t in (horizon/3.,2*horizon/3.,horizon)]
    return JointSolution(velocity,q,tuple(path),float(scale),float(np.linalg.norm(N@(N.T@velocity))),
                         float(np.linalg.norm(J@velocity-scale*task)),condition,max_tip_error,max_pointing_error,
                         float(np.min(model.margins(path[-1]))))
