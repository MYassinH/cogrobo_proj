"""Shared-control geometry. Positions and velocities are in the fixed world frame."""

from dataclasses import dataclass
import math

from flower_geometry import multiply_quaternions, rotate
from flower_motion import norm, pointing_orientation, unit
from flower_workspace import velocity_inside

MODES = ("manual", "assisted", "autonomous")


@dataclass
class AlignmentRecovery:
    """Latch a blocked rotation until alignment is explicitly switched off/on."""
    engaged: bool = False
    paused: bool = False

    def note_status(self, code):
        if self.engaged and code == 5:
            self.paused = True

    def update(self, engaged):
        if not engaged or not self.engaged:
            self.paused = False
        self.engaged = engaged
        return engaged and not self.paused


@dataclass
class ModeSwitch:
    mode: str = "manual"
    pending: str = ""
    requested_at: float = 0.
    start_autonomous: bool = False

    def request(self, mode, now, start=False):
        if mode not in MODES:
            raise ValueError("Expected manual, assisted or autonomous")
        self.pending, self.requested_at = mode, now
        self.start_autonomous = bool(start and mode == "autonomous")

    def advance(self, now, owned, servo_ready):
        if not self.pending or owned or not servo_ready or now-self.requested_at < .25:
            return False
        self.mode, self.pending = self.pending, ""
        return True


def dot(a, b):
    return sum(x*y for x,y in zip(a,b))


def cross(a,b):
    return (a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0])


def limited(v, limit):
    scale = min(1.,limit/max(norm(v),1e-12))
    return tuple(scale*x for x in v)


@dataclass
class CursorPID:
    """Cartesian cursor tracking with derivative on measured motion.

    Integral is disabled by default. Conditional integration prevents windup
    against velocity saturation; resistance-limited axes must also be reset.
    """
    kp: float = 4.
    ki: float = 0.
    kd: float = .1
    integral: tuple = (0., 0., 0.)

    def reset(self):
        self.integral = (0., 0., 0.)

    def velocity(self, error, measured_velocity, dt, speed):
        dt = min(.1, max(0., dt))
        candidate = limited(tuple(i+e*dt for i,e in zip(self.integral,error)), .02)
        raw = tuple(self.kp*e+self.ki*i-self.kd*v
                    for e,i,v in zip(error,candidate,measured_velocity))
        if norm(raw) <= speed:
            self.integral = candidate
        return limited(raw, speed)


def cylinder_velocity(tip, center, normal, velocity, radius, horizon=.25):
    """Bound the predicted fingertip step inside the cylinder, preserving axial motion.

    A 0.5 mm tracking reserve stays inside the nominal wall. If already outside
    that reserve, recover inward while retaining axial approach/retreat.
    """
    n=unit(normal);delta=tuple(p-c for p,c in zip(tip,center));axial=dot(delta,n)
    radial=tuple(v-axial*a for v,a in zip(delta,n))
    axial_speed=dot(velocity,n);planar=tuple(v-axial_speed*a for v,a in zip(velocity,n))
    horizon=max(.05,horizon)
    bound=max(0.,radius-min(.0005,.02*radius))
    predicted=tuple(r+horizon*v for r,v in zip(radial,planar))
    scale=min(1.,bound/max(norm(predicted),1e-12))
    return tuple((scale*p-r)/horizon+axial_speed*a for p,r,a in zip(predicted,radial,n))


def assisted_velocity(tip, wrist, wrist_q, center, normal, cursor, advance, speed,
                      alignment_enabled=False, *, mouse_active=True, pid=None,
                      measured_velocity=(0., 0., 0.), dt=.05, latency=.20,
                      line_tolerance=.025, resistance_scale=.010,
                      resistance_distance=.05, contact_margin=.002, cylinder_constraint=False,
                      hemisphere_radius=None, feed_forward_velocity=None,response_scale=1.):
    """Independent lateral and axial resistance, with a one-sided tip barrier.

    No centring/orientation gate and no automatic translation. The stopping
    reserve accounts conservatively for measured inward speed and latency;
    downstream Servo tracking still needs validation against the physical tip.
    """
    n = unit(normal)
    # The faster lease belongs only to the bounded haptic workspace. Ordinary
    # PC Assisted input retains its original 60 mm/s ceiling.
    speed = min(3.0 if hemisphere_radius is not None else .06,max(.005,float(speed)))
    response_scale=min(20.,max(1.,float(response_scale))) if hemisphere_radius is not None else 1.
    following = feed_forward_velocity is not None and hemisphere_radius is not None
    feed_forward = limited(feed_forward_velocity,speed) if following else (0.,0.,0.)
    feed_axial = dot(feed_forward,n)
    feed_planar = tuple(v-feed_axial*a for v,a in zip(feed_forward,n))
    delta = tuple(a-b for a,b in zip(tip,center))
    axial = dot(delta,n)
    radial = tuple(a-axial*b for a,b in zip(delta,n))
    error = tuple(a-b for a,b in zip(cursor,tip))
    axial_error = dot(error,n)
    error = tuple(a-axial_error*b for a,b in zip(error,n))
    measured_axial = dot(measured_velocity,n)
    measured_planar = tuple(v-measured_axial*a for v,a in zip(measured_velocity,n))
    pid = pid if pid is not None else CursorPID()
    # A larger request must not jump past the current position goal in a
    # single sampled update. The geometric and measured-speed guards follow.
    tracking_response=(min(response_scale,.75/max(pid.kp*max(.02,dt),1e-9))
                       if response_scale>2. else response_scale)
    if mouse_active:
        relative_velocity=tuple(v-f for v,f in zip(measured_planar,feed_planar))
        correction=pid.velocity(tuple(tracking_response*e for e in error),relative_velocity,dt,speed)
        planar=limited(tuple(v+f for v,f in zip(correction,feed_planar)),speed)
    else:
        pid.reset()
        planar = (0.,0.,0.)
    radius = norm(radial)
    if hemisphere_radius is not None:
        line_tolerance=math.sqrt(max(0.,hemisphere_radius*hemisphere_radius-axial*axial))
    damping = 1./(1.+(max(0.,radius-line_tolerance)/resistance_scale)**2)
    if radius > 1e-8:
        away_axis = tuple(v/radius for v in radial)
        away = max(0.,dot(planar,away_axis))
        planar = tuple(v-away*(1.-damping)*a for v,a in zip(planar,away_axis))
        if away > 0. and damping < 1.:
            pid.reset()  # Never accumulate a demand against software resistance.
    inward = tuple(-v for v in n)
    goal_q = pointing_orientation(wrist_q,inward)
    correction = multiply_quaternions(goal_q,(-wrist_q[0],-wrist_q[1],-wrist_q[2],wrist_q[3]))
    if correction[3] < 0:
        correction = tuple(-v for v in correction)
    angle = 2.*math.atan2(norm(correction[:3]),max(0.,correction[3]))
    angular_factor=max(1.,min(10.,response_scale/2.))
    omega = limited(tuple(angular_factor*2.*angle*v/max(norm(correction[:3]),1e-12) for v in correction[:3]),.20*angular_factor)
    if not alignment_enabled:
        omega = (0.,0.,0.)
    clearance = contact_margin
    h = max(0.,axial-clearance)
    t = min(1.,h/resistance_distance)
    approach_gain = t*t*(3.-2.*t)
    closing_speed = max(0.,-measured_axial)
    # 0.10 m/s² is a conservative starting deceleration for live validation.
    reserve = closing_speed*max(0.,latency)+closing_speed**2/(2.*.10)
    available = max(0.,h-reserve)
    axial_speed = 0.
    if following and mouse_active:
        # Keep an absolute 1:1 goal as well as velocity tracking. A stationary
        # stylus therefore holds its request while the robot catches up.
        requested=feed_axial+tracking_response*pid.kp*axial_error-pid.kd*(measured_axial-feed_axial)
        if requested >= 0.:
            axial_speed=min(speed,requested)
        else:
            cap_t=min(1.,max(0.,(h-.02)/.03))
            near_speed=.005*response_scale
            near_cap=near_speed+(speed-near_speed)*cap_t*cap_t*(3.-2.*cap_t)
            axial_speed=-min(-requested*approach_gain,near_cap,2.*available,available/max(dt,.05))
    elif advance < 0:
        axial_speed = speed*min(1.,-advance)
    elif advance > 0:
        inward_speed = speed*approach_gain*min(1.,advance)
        # Blend the near-flower cap into the far speed instead of introducing
        # a velocity jump when crossing the 20 mm region.
        cap_t = min(1.,max(0.,(h-.02)/.03))
        near_speed=.005*response_scale
        near_cap = near_speed+(speed-near_speed)*cap_t*cap_t*(3.-2.*cap_t)
        inward_speed = min(inward_speed,near_cap*min(1.,advance))
        # Continuous barrier plus a sampled-step bound; retreat is never gated.
        axial_speed = -min(inward_speed,2.*available,available/max(dt,.05))
    tip_velocity = limited(tuple(v+axial_speed*a for v,a in zip(planar,n)),speed)
    if cylinder_constraint:
        tip_velocity = limited(cylinder_velocity(tip,center,n,tip_velocity,line_tolerance,
                                         horizon=max(.20,latency+max(.05,dt))),speed)
    if hemisphere_radius is not None:
        tip_velocity=limited(velocity_inside(tip,center,n,tip_velocity,hemisphere_radius,
            contact_margin,horizon=max(.20,latency+max(.05,dt))),speed)
    rotational = cross(omega,tuple(a-b for a,b in zip(tip,wrist)))
    wrist_velocity = tuple(v-r for v,r in zip(tip_velocity,rotational))
    return wrist_velocity,omega,{"distance":axial,"lateralError":radius,
        "alignmentDegrees":math.degrees(angle),"awayGain":damping,
        "tipVelocity":list(tip_velocity),"inwardAllowed":available>0.,
        "approachClearance":clearance,"alignmentPaused":not alignment_enabled,
        "approachGain":approach_gain,"stoppingReserve":reserve,
        "linePoint":[c+axial*a for c,a in zip(center,n)],"lineTolerance":line_tolerance,
        "cylinderConstraint":cylinder_constraint,"hemisphereConstraint":hemisphere_radius is not None,
        "workspaceRadius":hemisphere_radius,"speedFollowing":following,
        "maximumSpeed":speed,"responseScale":response_scale,"appliedTrackingResponse":tracking_response,
        "feedForwardVelocity":list(feed_forward)}
