"""Saved device-space handover position; no ROS or device SDK access."""
import math
from policy import vector


class FixedHandover:
    def __init__(self,config=None):
        self.position=None
        self.tolerance=.003;self.settle_seconds=.3;self.maximum_speed=.01
        if config is not None:
            if config.get('version')!=1:raise ValueError('Invalid fixed handover configuration')
            self.position=vector(config['position_m'],bound=.25)
            self.tolerance=float(config.get('tolerance_m',.003))
            self.settle_seconds=float(config.get('settle_seconds',.3))
            self.maximum_speed=float(config.get('maximum_speed_m_s',.01))
            if not (.001<=self.tolerance<=.005 and .2<=self.settle_seconds<=2. and
                    .001<=self.maximum_speed<=.02):raise ValueError('Invalid handover arrival limits')
        self.reset()

    def reset(self):
        self.complete=self.position is None
        self.started=None;self.inside_since=None;self.error=None;self.just_completed=False

    def observe(self,position,velocity,now):
        self.just_completed=False
        if self.complete:return True
        position=vector(position,bound=2.);velocity=vector(velocity,bound=10.)
        if not math.isfinite(now):raise ValueError('Invalid handover time')
        if self.started is None:self.started=now
        if now-self.started>60.:raise ValueError('Fixed handover position not reached; toggle off and retry')
        self.error=math.dist(position,self.position)
        if self.error<=self.tolerance and math.hypot(*velocity)<=self.maximum_speed:
            if self.inside_since is None:self.inside_since=now
            if now-self.inside_since>=self.settle_seconds:
                self.complete=self.just_completed=True
        else:self.inside_since=None
        return self.complete
