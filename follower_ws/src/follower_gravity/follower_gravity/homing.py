"""Six-axis minimum-jerk home planner, explicit measured arrival, no I/O."""
import math


class Homing:
    def __init__(self, cfg, axes):
        self.cfg = cfg
        for key in ('max_velocity', 'tolerance', 'velocity_tolerance', 'settle_seconds',
                    'settle_timeout', 'max_tracking_error'):
            if not math.isfinite(cfg[key]) or cfg[key] <= 0:
                raise ValueError('Invalid home ' + key)
        if cfg['max_velocity'] > .703125:
            raise ValueError('Follower home max_velocity must not exceed leader-equivalent 0.703125')
        for axis in axes:
            if cfg['max_velocity'] * axis['ratio'] > axis['v_max']:
                raise ValueError('Home speed exceeds motor-side velocity range')
        for key, cap in (('kp', 500), ('kd', 5)):
            if len(cfg[key]) != 6 or any(not math.isfinite(x) or x < 0 for x in cfg[key]):
                raise ValueError('Six home gains required')
            if any(x/a['ratio']**2 > cap for x,a in zip(cfg[key], axes)):
                raise ValueError('Home motor gain outside range')
        if any(not a['lower'] <= 0 <= a['upper'] for a in axes):
            raise ValueError('Zero outside home limits')
        self.state = 'idle'
        self.reason = ''

    @property
    def active(self):
        return self.state in ('moving', 'settling')

    def start(self, q, dq, now):
        if self.active: raise ValueError('Home already active')
        if len(q)!=6 or len(dq)!=6 or not all(math.isfinite(x) for x in (*q,*dq,now)):
            raise ValueError('Invalid home initial feedback')
        if any(abs(v)>.05 for v in dq): raise ValueError('Hold arm stationary before home')
        self.q0 = tuple(q)
        self.duration = max(1., 1.875*max(map(abs,q))/self.cfg['max_velocity'])
        self.started = self.last = now
        self.settled = 0.
        self.state, self.reason = 'moving', ''

    def cancel(self, reason='operator_cancel'):
        if self.active: self.state, self.reason = 'cancelled', reason

    def step(self, q, dq, now):
        if not self.active: return None
        if now < self.last or not all(math.isfinite(x) for x in (*q,*dq,now)):
            raise ValueError('Invalid home feedback/time')
        elapsed = now-self.started
        s = min(1., elapsed/self.duration)
        blend=s**3*(10+s*(-15+6*s))
        target=[v*(1-blend) for v in self.q0]
        if max(abs(a-b) for a,b in zip(q,target))>self.cfg['max_tracking_error']:
            self.cancel('tracking_error')
            raise ValueError('Home tracking error exceeded')
        if s>=1:
            self.state='settling'
            arrived=max(map(abs,q))<=self.cfg['tolerance'] and max(map(abs,dq))<=self.cfg['velocity_tolerance']
            self.settled=self.settled+min(now-self.last,.02) if arrived else 0.
            if self.settled>=self.cfg['settle_seconds']:
                self.state,self.reason='succeeded','measured_arrival'
                return None
            if elapsed>=self.duration+self.cfg['settle_timeout']:
                self.state,self.reason='not_reached','settle_timeout_returned_to_gravity'
                return None
        self.last=now
        return target
