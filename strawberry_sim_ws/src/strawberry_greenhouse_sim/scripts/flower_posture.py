"""Bounded local roll choices for normal alignment, before MoveIt Servo.

Roll about the pointing axis preserves normal alignment. Its coupled shoulder,
elbow and wrist motion can improve clearance without changing the tip command.
These local linear previews do not replace Servo or global motion planning.
"""
from dataclasses import dataclass
import math
import xml.etree.ElementTree as ET
import numpy as np


def rotation(axis, angle):
    axis=np.asarray(axis,dtype=float);axis=axis/np.linalg.norm(axis)
    x,y,z=axis;K=np.array([[0.,-z,y],[z,0.,-x],[-y,x,0.]])
    return np.eye(3)+math.sin(angle)*K+(1.-math.cos(angle))*(K@K)


def joint_origin(element):
    T=np.eye(4)
    if element is not None:
        T[:3,3]=np.fromstring(element.get('xyz','0 0 0'),sep=' ')
        r,p,y=np.fromstring(element.get('rpy','0 0 0'),sep=' ')
        T[:3,:3]=rotation((0,0,1),y)@rotation((0,1,0),p)@rotation((1,0,0),r)
    return T


@dataclass
class RollChoice:
    rate: float
    scale: float
    joints: np.ndarray
    path: tuple
    margin_before: float
    margin_after: float
    score: float
    tip_error: float


class ArmPosture:
    names=tuple(f'arm_{i}_joint' for i in range(1,8))

    def __init__(self, urdf, margin=.1):
        root=ET.fromstring(urdf)
        parents={j.find('child').get('link'):j for j in root.findall('joint')}
        chain=[];link='arm_tool_link'
        while link!='base_link':
            j=parents[link];chain.append(j);link=j.find('parent').get('link')
        self.chain=[];lower=[];upper=[];velocities=[]
        for j in reversed(chain):
            axis=j.find('axis');axis=np.fromstring(axis.get('xyz','1 0 0'),sep=' ') if axis is not None else np.array([1.,0.,0.])
            self.chain.append((j.get('name'),j.get('type'),joint_origin(j.find('origin')),axis))
        for name in self.names:
            j=root.find(f"joint[@name='{name}']");limits=j.find('limit');soft=j.find('safety_controller')
            lo=float(limits.get('lower'));hi=float(limits.get('upper'))
            if soft is not None:
                lo=max(lo,float(soft.get('soft_lower_limit',lo)));hi=min(hi,float(soft.get('soft_upper_limit',hi)))
            lower.append(lo+margin);upper.append(hi-margin);velocities.append(float(limits.get('velocity')))
        self.lower=np.asarray(lower);self.upper=np.asarray(upper);self.velocity=np.asarray(velocities)
        if np.any(self.upper<=self.lower):raise ValueError('Joint margins leave no arm range')

    def pose(self, positions):
        T=np.eye(4);origins=[];axes=[]
        for name,kind,origin,axis in self.chain:
            T=T@origin
            if kind=='fixed':continue
            value=float(positions[name])
            if name in self.names:origins.append(T[:3,3].copy());axes.append(T[:3,:3]@axis)
            A=np.eye(4)
            if kind=='prismatic':A[:3,3]=axis*value
            else:A[:3,:3]=rotation(axis,value)
            T=T@A
        J=np.vstack((np.asarray([np.cross(a,T[:3,3]-o) for a,o in zip(axes,origins)]).T,np.asarray(axes).T))
        return T,J

    def margins(self,q):
        return np.minimum(q-self.lower,self.upper-q)

    def choices(self,positions,tip_offset,tip_velocity,pointing_omega,horizon=.25):
        """Rank short, continuous roll/pointing previews at the present tip.

        Prefer full pointing correction, then limited correction if necessary.
        Every preview must preserve the requested tip path to within 1 mm and
        stay inside the unchanged Servo margin. Collision checks are external.
        """
        q=np.asarray([positions[n] for n in self.names]);T,J=self.pose(positions)
        offset=T[:3,:3]@np.asarray(tip_offset);tip=T[:3,3]+offset
        v=np.asarray(tip_velocity);omega=np.asarray(pointing_omega);axis=T[:3,0]
        inverse=np.linalg.pinv(J,rcond=1e-5)
        before=self.margins(q);rates=(0.,-.04,.04,-.08,.08,-.12,.12)
        # Avoid continuous wrist rolling in an already comfortable posture.
        if np.min(before)>.25:rates=(0.,)
        candidates=[]
        for scale in (1.,.5,.25,0.):
            for rate in rates:
                w=scale*omega+rate*axis
                factor=min(1.,.20/max(np.linalg.norm(w),1e-12))
                w*=factor
                twist=np.r_[v-np.cross(w,offset),w]
                qdot=inverse@twist
                if np.any(np.abs(qdot)>.5*self.velocity):continue
                path=tuple(q+dt*qdot for dt in (horizon/3.,2.*horizon/3.,horizon))
                after=self.margins(path[-1])
                # If already outside the cutoff, only motion back inward is allowed.
                if np.any(after<np.minimum(before,0.)-1e-6):continue
                max_error=0.
                for dt,step in zip((horizon/3.,2.*horizon/3.,horizon),path):
                    state=dict(positions);state.update(zip(self.names,step))
                    next_T,next_J=self.pose(state)
                    next_tip=next_T[:3,3]+next_T[:3,:3]@np.asarray(tip_offset)
                    max_error=max(max_error,float(np.linalg.norm(next_tip-(tip+dt*v))))
                if max_error>.001:continue
                cost=float(np.sum(1./(np.maximum(after,0.)+.08)**2))
                condition=float(np.linalg.cond(next_J))
                if not math.isfinite(condition):continue
                cost+=.5*max(0.,condition-12.)**2
                # A small rate cost prevents needless spin for insignificant gains.
                score=cost+2.*rate*rate+1000.*(1.-scale)
                candidates.append(RollChoice(rate*factor,scale*factor,q,path,float(np.min(before)),
                                             float(np.min(after)),score,max_error))
            if candidates:break
        return sorted(candidates,key=lambda c:c.score)
