"""Bounded device-velocity feed-forward in simulation-time units."""
from collections import deque
import math
from policy import vector


class OperatorSpeed:
    def __init__(self,enabled=False):
        self.enabled=enabled;self.clock_samples=deque();self.simulation_rate=1.;self.reset()

    def reset(self):
        self.filtered=(0.,0.,0.);self.last=None

    def observe_clock(self,wall,simulated):
        if not all(math.isfinite(v) for v in (wall,simulated)):raise ValueError('Invalid simulation time')
        if self.clock_samples and (wall<=self.clock_samples[-1][0] or simulated<self.clock_samples[-1][1]):
            self.clock_samples.clear();self.simulation_rate=1.;self.reset()
        self.clock_samples.append((wall,simulated))
        while len(self.clock_samples)>2 and wall-self.clock_samples[0][0]>.8:self.clock_samples.popleft()
        first=self.clock_samples[0];duration=wall-first[0]
        if duration>=.2:
            rate=(simulated-first[1])/duration
            self.simulation_rate=0. if rate<.05 else max(.1,min(1.5,rate))

    def velocity(self,sample,axes,scale,now,maximum):
        if not self.enabled:return None
        measured=vector(sample.get('velocity_m_s',[0.,0.,0.]),bound=10.)
        if self.last is None or self.simulation_rate==0.:
            self.last=now;self.filtered=(0.,0.,0.);return [0.,0.,0.]
        dt=max(0.,min(.1,now-self.last));self.last=now
        desired=tuple(scale*sum(measured[j]*axes[j][i] for j in range(3))/self.simulation_rate for i in range(3))
        factor=min(1.,maximum/max(math.hypot(*desired),1e-12));desired=tuple(v*factor for v in desired)
        alpha=1.-math.exp(-dt/.025)
        self.filtered=tuple(v+alpha*(u-v) for v,u in zip(self.filtered,desired))
        return list(self.filtered)
