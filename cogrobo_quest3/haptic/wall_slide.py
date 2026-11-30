"""Cylinder contact can request a guarded inward slide; no robot commands here."""
import math
from policy import vector,dot,cylinder_control_radius,flower_axes
from workspace import control_radius,flower_radius


class CylinderWallSlide:
    def __init__(self,enabled=False,speed=.01,hemisphere=False):
        if not .001<=speed<=.02:raise ValueError('Invalid wall slide speed')
        self.enabled=enabled;self.speed=speed;self.hemisphere=hemisphere;self.reset()

    def reset(self):
        self.active=False;self.must_release=False;self.just_stopped=False
        self.minimum_z=None;self.radius=None;self.reason=''
        self.last_distance=None;self.axial_progress=0.;self.stop_kind=''

    def apply(self,command,sample,tip,target,limits,alignment_error,retreat_axis=(0.,0.,1.)):
        self.just_stopped=False
        self.axial_progress=0.;self.stop_kind=''
        if not self.enabled:return command
        n=flower_axes(target['normal'])[2];center=vector(target['position']);tip=vector(tip)
        goal=vector(command['planeTarget']);position=vector(sample['position_m'],bound=2.)
        retreat_axis=flower_axes(retreat_axis)[2]
        depth=dot(position,retreat_axis)
        delta=tuple(p-c for p,c in zip(goal,center));axial=dot(delta,n)
        self.radius=math.hypot(*(d-axial*a for d,a in zip(delta,n)))
        distance=dot(tuple(p-c for p,c in zip(tip,center)),n)
        radius=cylinder_control_radius(limits['line_tolerance']);margin=limits['contact_margin']
        if self.hemisphere:
            sphere=control_radius(flower_radius(target))
            radius=math.sqrt(max(0.,sphere*sphere-distance*distance))
        released=self.radius<max(0.,radius-.002)
        if released:self.must_release=False
        if self.active:
            self.axial_progress=distance-self.last_distance;self.last_distance=distance
            self.minimum_z=min(self.minimum_z,depth)
            retreat=depth-self.minimum_z
            velocity=vector(sample.get('velocity_m_s',[0.,0.,0.]),bound=10.)
            pulled_back=retreat>=.002 or (retreat>.0003 and dot(velocity,retreat_axis)>.015)
            reached=distance<=margin+.0005
            if released or pulled_back or reached or alignment_error>.06:
                self.active=False;self.just_stopped=True;self.must_release=not released
                self.stop_kind='retreat' if pulled_back else 'reached' if reached else 'alignment' if alignment_error>.06 else 'release'
                self.reason=('Near the existing contact margin' if reached else
                             'Pull-back cancelled wall slide' if pulled_back else 'Cylinder wall released')
                return command
        elif (not self.must_release and self.radius>=radius+.0005 and
              distance>margin+.0005 and alignment_error<=.06 and command['advance']>=-.05):
            self.active=True;self.minimum_z=depth
            self.last_distance=distance
        if not self.active:return command
        # Keep the original approach gain and near-flower caps downstream.
        # Away from the flower request at most 10 mm/s, allowing the existing
        # conservative near-plane envelope to become the tighter bound.
        t=max(0.,min(1.,(distance-margin)/limits['resistance_distance']))
        gain=t*t*(3.-2.*t)
        advance=min(1.,self.speed/max(float(command['speed'])*gain,1e-9))
        self.reason=('Hemisphere' if self.hemisphere else 'Cylinder')+' wall slide toward flower; pull back or leave wall to stop'
        return dict(command,planeTarget=[c+distance*a for c,a in zip(center,n)],
                    advance=max(advance,max(0.,command['advance'])))
