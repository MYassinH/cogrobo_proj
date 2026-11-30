"""Touch X clutch mapping into the simulation's existing Assisted input API."""
import math
from workspace import control_radius


def dot(a, b):
    return sum(x*y for x, y in zip(a, b))


def flower_axes(normal, up=(0.,0.,1.)):
    """Device X/Y span the flower plane; pushing -device Z goes inward."""
    n=vector(normal,bound=1.001)
    length=math.sqrt(dot(n,n))
    if length<.9:raise ValueError('Invalid flower normal')
    n=tuple(v/length for v in n)
    vertical=tuple(a-dot(up,n)*b for a,b in zip(up,n))
    if math.sqrt(dot(vertical,vertical))<.1:
        fallback=(0.,1.,0.) if abs(n[1])<.9 else (1.,0.,0.)
        vertical=tuple(a-dot(fallback,n)*b for a,b in zip(fallback,n))
    length=math.sqrt(dot(vertical,vertical));vertical=tuple(v/length for v in vertical)
    right=(vertical[1]*n[2]-vertical[2]*n[1],vertical[2]*n[0]-vertical[0]*n[2],vertical[0]*n[1]-vertical[1]*n[0])
    return right,vertical,n


def vector(value, size=3, bound=10.):
    if not isinstance(value, (list, tuple)) or len(value) != size:
        raise ValueError('Invalid vector dimensions')
    if any(type(v) not in (int, float) or not math.isfinite(v) or abs(v) > bound for v in value):
        raise ValueError('Invalid vector values')
    return tuple(float(v) for v in value)


def cylinder_control_radius(radius):
    """Keep a tracking reserve inside the authoritative outer cylinder."""
    if not math.isfinite(radius) or radius <= 0.:
        raise ValueError('Invalid cylinder radius')
    return radius-min(.0015,.06*radius)


def cylinder_command(command, target, radius):
    """Project a free-control goal inside the flower-normal cylinder."""
    radius=cylinder_control_radius(radius)
    normal = flower_axes(target['normal'])[2]
    center, goal = vector(target['position']), vector(command['planeTarget'])
    delta = tuple(p-c for p,c in zip(goal,center))
    axial = dot(delta,normal)
    radial = tuple(v-axial*n for v,n in zip(delta,normal))
    scale = min(1.,radius/max(math.hypot(*radial),1e-12))
    return dict(command, planeTarget=[c+axial*n+scale*r for c,n,r in zip(center,normal,radial)],
                cylinderConstraint=True)


class Clutch:
    def __init__(self, scale=1., speed=.06):
        if not .1 <= scale <= 1.5 or not .005 <= speed <= 3.0:
            raise ValueError('Invalid motion scale/speed')
        self.scale, self.speed = scale, speed
        self.reset()

    def reset(self):
        self.must_release = True
        self.anchor = None
        self.target_key = None

    def step(self, sample, ready, target, tip, axes):
        """Axes are device right/up/toward-user in the fixed ROS world frame."""
        position = vector(sample['position_m'], bound=2.)
        if type(sample.get('buttons')) is not int or not 0 <= sample['buttons'] <= 15:
            raise ValueError('Invalid buttons')
        if type(sample.get('calibrated')) is not bool:
            raise ValueError('Invalid calibration flag')
        held = sample.get('engaged',bool(sample['buttons'] & 1))
        if type(held) is not bool:raise ValueError('Invalid toggle state')
        key = (target['id'], target['lastSeen']) if target else None
        if key != self.target_key:
            self.reset()
            self.target_key = key
        if not ready or not sample['calibrated']:
            self.reset()
            self.target_key = key
            return None
        if not held:
            self.anchor = None
            self.must_release = False
            return None
        if self.must_release:
            return None
        tip = vector(tip)
        axes = tuple(vector(axis, bound=1.001) for axis in axes)
        if self.anchor is None:
            self.anchor = (position, tip, axes)
        origin, tool, basis = self.anchor
        delta = tuple(self.scale*(a-b) for a, b in zip(position, origin))
        goal = tuple(tool[i]+sum(delta[j]*basis[j][i] for j in range(3)) for i in range(3))
        if math.dist(goal, tip) > .25:
            self.reset()
            self.target_key = key
            return None
        normal = vector(target['normal'], bound=1.001)
        advance = max(-1., min(1., dot(tuple(a-b for a, b in zip(tip, goal)), normal)/.02))
        return {'planeTarget':list(goal), 'advance':advance, 'speed':self.speed,
                'targetId':target['id'], 'targetLastSeen':target['lastSeen']}

    def device_point(self, world):
        origin, tool, basis = self.anchor
        delta = tuple(a-b for a, b in zip(world, tool))
        return [origin[i]+dot(delta, basis[i])/self.scale for i in range(3)]

    def rebase(self, sample, tip, axes):
        """Hand over a held clutch at the measured pose without a goal jump."""
        if self.anchor is not None and not self.must_release:
            self.anchor=(vector(sample['position_m'],bound=2.),vector(tip),tuple(axes))

    def shift_robot_axial(self,distance,normal):
        """Follow measured slide progress without erasing the user's forward stroke."""
        if self.anchor is None or self.must_release:return
        origin,tool,basis=self.anchor
        if not math.isfinite(distance):raise ValueError('Invalid axial progress')
        self.anchor=(origin,tuple(p+distance*n for p,n in zip(tool,normal)),basis)

    def rebase_lateral(self,sample,tip,axes,normal):
        """Release a wall without a sideways jump or loss of forward demand."""
        if self.anchor is None or self.must_release:return
        origin,tool,basis=self.anchor;position=vector(sample['position_m'],bound=2.)
        delta=tuple(self.scale*(p-o) for p,o in zip(position,origin))
        goal=tuple(tool[i]+sum(delta[j]*basis[j][i] for j in range(3)) for i in range(3))
        axial=dot(tuple(g-p for g,p in zip(goal,tip)),normal)
        reference=tuple(p+axial*n for p,n in zip(tip,normal))
        self.anchor=(position,reference,tuple(axes))

    def geometry(self, target, tip, limits):
        """Express the authoritative simulation geometry in device metres."""
        _, _, basis = self.anchor
        normal = vector(target['normal'], bound=1.001)
        geometry={'center':self.device_point(target['position']),
                'normal':[dot(normal, axis) for axis in basis],
                'proxy':self.device_point(tip),
                'line_tolerance':limits['line_tolerance']/self.scale,
                'resistance_scale':limits['resistance_scale']/self.scale,
                'resistance_distance':limits['resistance_distance']/self.scale,
                'contact_margin':limits['contact_margin']/self.scale}
        if limits.get('hemisphere_radius') is not None:
            geometry.update(hemisphere_radius=control_radius(limits['hemisphere_radius'])/self.scale,
                            hard_cylinder=False)
        return geometry


class GuidanceStage:
    """Position on the marker, align using Assisted, then allow translation."""
    def __init__(self):
        self.reset()

    def reset(self):
        self.target_key=None
        self.phase='positioning'
        self.inside_since=None
        self.hold_tip=None

    def interrupt(self):
        # A gap in fresh robot state cannot count toward measured arrival.
        self.inside_since=None
        self.hold_tip=None

    def observe(self, target, tip, tolerance, now, alignment_error=0.):
        key=(target['id'],target['lastSeen'])
        if key!=self.target_key:
            self.reset();self.target_key=key
        if self.phase=='free':return False
        if self.phase=='positioning':
            normal=vector(target['normal'],bound=1.001)
            delta=tuple(a-b for a,b in zip(vector(tip),vector(target['position'])))
            axial=dot(delta,normal)
            radial=tuple(v-axial*n for v,n in zip(delta,normal))
            if math.sqrt(dot(radial,radial))<=tolerance:
                if self.inside_since is None:self.inside_since=now
                elif now-self.inside_since>=.15:
                    self.phase='aligning';self.inside_since=None;self.hold_tip=vector(tip)
            else:self.inside_since=None
            return False
        # Match the existing staged controller's 0.04 rad alignment criterion.
        if math.isfinite(alignment_error) and 0. <= alignment_error<=.04:
            if self.inside_since is None:self.inside_since=now
            elif now-self.inside_since>=.15:
                self.phase='free';return True
        else:self.inside_since=None
        return False

    def acquisition_command(self, command, tip, target):
        if self.phase=='free':return command
        if self.phase=='positioning':
            normal=vector(target['normal'],bound=1.001)
            delta=tuple(a-b for a,b in zip(tip,target['position']))
            axial=dot(delta,normal)
            correction=tuple(axial*n-v for v,n in zip(delta,normal))
            distance=math.sqrt(dot(correction,correction))
            scale=min(1.,.20/max(distance,1e-12))
            return dict(command,planeTarget=[p+scale*v for p,v in zip(tip,correction)],advance=0.)
        if self.hold_tip is None:self.hold_tip=vector(tip)
        # Rotate at the engagement position; do not chase the line marker.
        return dict(command,planeTarget=list(self.hold_tip),advance=0.)
