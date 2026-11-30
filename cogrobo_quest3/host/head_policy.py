"""Head-only command policy. No ROS or network dependencies."""
import math


class HeadPolicy:
    def __init__(self):
        self.mode = ''
        self.mode_at = self.joints_at = -100.0
        self.actual = [0.0, 0.0]
        self.lower = [-1.0, -0.75]
        self.upper = [1.0, 0.45]
        self.velocity = [2.8, 2.8]
        self.minimum_duration = .04
        self.limits_ready = False
        self.armed = False
        self.must_release = True
        self.sequence = -1
        self.last_input = -100.0
        self.reference = self.target = None
        self.reason = 'Release enable, then hold to control the head'
        self.was_armed = False

    def reset(self):
        self.armed = False
        self.must_release = True
        self.sequence = -1
        self.reference = self.target = None

    def ready(self, now, state_fresh):
        return (self.mode == 'manual' and now-self.mode_at < 0.5
                and now-self.joints_at < 0.5 and state_fresh and self.limits_ready)

    def update(self, now, state_fresh):
        if not self.ready(now, state_fresh) or now-self.last_input > 0.25:
            self.armed = False
            self.must_release = True
            self.reason = 'Manual mode and fresh tracking/state required'

    def receive(self, packet, now, state_fresh, recent_states):
        if type(packet.get('sequence')) is not int or packet['sequence'] <= self.sequence:
            return False
        if type(packet.get('enabled')) is not bool or type(packet.get('tracked')) is not bool:
            return False
        values = [packet.get('yaw'), packet.get('pitch')]
        if any(type(v) not in (float, int) or not math.isfinite(v) or abs(v) > math.pi for v in values):
            return False
        state_id = packet.get('stateSequence')
        if type(state_id) is not int or state_id not in recent_states or now-recent_states[state_id] > .25:
            return False
        self.sequence = packet['sequence']
        self.last_input = now
        if not packet['enabled']:
            self.armed = False
            self.reference = self.target = None
            # A release in a valid Manual session is required before every enable.
            self.must_release = not (self.ready(now, state_fresh) and packet['tracked'])
            self.reason = 'Head control disabled'
            return True
        if not packet['tracked'] or not self.ready(now, state_fresh):
            self.armed = False
            self.must_release = True
            self.reason = 'Head control only available in Manual mode'
            return False
        if self.must_release:
            self.reason = 'Release enable before re-enabling'
            return False
        if not self.armed:
            self.reference = (values[:], self.actual[:])
            self.target = self.actual[:]
            self.armed = True
        initial, origin = self.reference
        # Unity clockwise yaw maps to negative ROS pan. Positive Unity pitch is down.
        desired = [origin[0]-(values[0]-initial[0]), origin[1]-(values[1]-initial[1])]
        self.target = [max(lo, min(hi, v)) for lo, hi, v in zip(self.lower, self.upper, desired)]
        self.reason = 'Manual head control active'
        return True

    def trajectory(self):
        # Follow the full bounded target. Timing is in simulation seconds, so a
        # repeatedly preempted tiny step cannot artificially throttle the head.
        target = [max(lo,min(hi,v)) for lo,hi,v in zip(self.lower,self.upper,self.target)]
        duration = max(self.minimum_duration,*(abs(t-a)/v for t,a,v in zip(target,self.actual,self.velocity)))
        return target,duration
