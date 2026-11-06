"""Shared-control geometry. Positions and velocities are in the fixed world frame."""

from dataclasses import dataclass
import math

from flower_geometry import multiply_quaternions, rotate
from flower_motion import norm, pointing_orientation, unit

MODES = ("manual", "assisted", "autonomous")


@dataclass
class AlignmentRecovery:
    """Do not repeat a blocked automatic rotation throughout an operator gesture."""
    engaged: bool = False
    paused: bool = False

    def note_status(self, code):
        if self.engaged and code == 5:
            self.paused = True

    def update(self, engaged):
        if not engaged or not self.engaged:
            self.paused = False
        self.engaged = engaged
        return not self.paused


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


def assisted_velocity(tip, wrist, wrist_q, center, normal, cursor, advance, speed, alignment_enabled=True):
    """Return wrist twist plus feedback; never autonomously advance toward contact.

    Cursor error drives only tangent-plane translation. Outward radial commands
    are damped; inward commands retain full speed. Coarse Z movement stops 5 cm
    from the flower until centred and aligned; final motion tapers toward 1 mm.
    The wrist translation compensates the tip's rotation-induced velocity.
    """
    n = unit(normal)
    speed = min(.06,max(.005,float(speed)))
    delta = tuple(a-b for a,b in zip(tip,center))
    axial = dot(delta,n)
    radial = tuple(a-axial*b for a,b in zip(delta,n))
    error = tuple(a-b for a,b in zip(cursor,tip))
    axial_error = dot(error,n)
    planar = limited(tuple(3.*(a-axial_error*b) for a,b in zip(error,n)),speed)
    radius = norm(radial)
    damping = 1./(1.+(radius/.025)**2)
    if radius > 1e-8:
        away_axis = tuple(v/radius for v in radial)
        away = max(0.,dot(planar,away_axis))
        planar = tuple(v-away*(1.-damping)*a for v,a in zip(planar,away_axis))
    inward = tuple(-v for v in n)
    goal_q = pointing_orientation(wrist_q,inward)
    correction = multiply_quaternions(goal_q,(-wrist_q[0],-wrist_q[1],-wrist_q[2],wrist_q[3]))
    if correction[3] < 0:
        correction = tuple(-v for v in correction)
    angle = 2.*math.atan2(norm(correction[:3]),max(0.,correction[3]))
    omega = limited(tuple(2.*angle*v/max(norm(correction[:3]),1e-12) for v in correction[:3]),.20)
    # Retreat has priority over automatic pointing. Repositioning after a limit
    # halt must not repeat the same blocked rotation alongside every user input.
    if not alignment_enabled or advance < 0:
        omega = (0.,0.,0.)
    final_ready = radius < .015 and angle < math.radians(5.)
    clearance = .001 if final_ready else .05
    axial_speed = 0.
    if advance < 0:  # X retreat is available even when lateral/angle alignment is poor.
        axial_speed = speed*min(1.,-advance)
    elif advance > 0:
        close_speed = .005*max(0.,min(1.,(axial-.001)/.019))
        far_speed = .005+(speed-.005)*max(0.,min(1.,(axial-.02)/.03))
        axial_speed = -min(close_speed if axial < .02 else far_speed,
                           max(0.,(axial-clearance)/.15))*min(1.,advance)
    tip_velocity = tuple(v+axial_speed*a for v,a in zip(planar,n))
    rotational = cross(omega,tuple(a-b for a,b in zip(tip,wrist)))
    wrist_velocity = tuple(v-r for v,r in zip(tip_velocity,rotational))
    return wrist_velocity,omega,{"distance":axial,"lateralError":radius,
        "alignmentDegrees":math.degrees(angle),"awayGain":damping,
        "tipVelocity":list(tip_velocity),"inwardAllowed":final_ready,
        "approachClearance":clearance,"alignmentPaused":not alignment_enabled or advance < 0}
