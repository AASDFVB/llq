"""Display-calibrated closed endpoint homing; no hardware or gravity FF."""
import math


class GripperHome:
    def __init__(self, cfg, gripper):
        for key in ('max_velocity','tolerance','velocity_tolerance','settle_seconds','settle_timeout'):
            if not math.isfinite(cfg[key]) or cfg[key] <= 0:
                raise ValueError('Invalid gripper home '+key)
        if cfg['max_velocity'] > .703125 or cfg['max_velocity'] > gripper['v_max'] or not 0 < cfg['kp'] <= 70 or not 0 <= cfg['kd'] <=70:
            raise ValueError('Gripper home speed exceeds 0.703125 rad/s or configured motor range, or invalid gains')
        if not 0 < cfg['effort_limit'] <= gripper['effort_limit']:
            raise ValueError('Gripper home limit must not exceed normal motor bound')
        self.cfg,self.gripper=cfg,gripper
        self.state,self.reason='idle',''
        self.last_diagnostic = None

    @property
    def active(self): return self.state in ('moving','settling')

    def start(self, pm, xout, velocity, shift, now, goal_xout=None):
        if self.active: raise ValueError('Gripper home already active')
        if not all(math.isfinite(v) for v in (pm,xout,velocity,shift,now)) or abs(velocity)>.05:
            raise ValueError('Gripper must be stationary with finite feedback')
        self.q0=pm
        target_xout=self.gripper['closed_xout'] if goal_xout is None else goal_xout
        if not math.isfinite(target_xout):
            raise ValueError('Nonfinite gripper target')
        low,high=sorted((self.gripper['closed_xout'],self.gripper['open_xout']))
        if not low<=target_xout<=high:
            raise ValueError('Gripper target outside calibrated endpoints')
        self.target_xout=target_xout
        self.goal=target_xout-shift
        if abs(self.goal)>self.gripper['p_max']: raise ValueError('Closed PM target outside range')
        self.duration=max(1.,1.875*abs(self.goal-pm)/self.cfg['max_velocity'])
        self.started=self.last=now;self.settled=0.
        self.state,self.reason='moving',''
        self.last_diagnostic = None

    def cancel(self, reason='operator_cancel'):
        if self.active: self.state,self.reason='cancelled',reason

    def synchronize_to(self, duration):
        """Arm timeline is authoritative: reject rather than slow it down."""
        if not self.active or not math.isfinite(duration) or duration <= 0:
            raise ValueError('Invalid gripper synchronization duration')
        required = 1.875 * abs(self.goal-self.q0) / duration
        if required > self.cfg['max_velocity'] + 1e-12:
            raise ValueError(f'Gripper requires {required:.6f} rad/s to match arm timeline; '
                             f'limit is {self.cfg["max_velocity"]:.6f}; home rejected')
        self.duration = duration

    def step(self, pm, velocity, now):
        if not self.active:return None
        if not all(math.isfinite(x) for x in (pm,velocity,now)) or now<self.last:
            raise ValueError('Invalid gripper homing feedback/time')
        elapsed=now-self.started;s=min(1.,elapsed/self.duration)
        target=self.q0+(self.goal-self.q0)*s**3*(10+s*(-15+6*s))
        self.last_diagnostic = dict(pm=pm, velocity=velocity, target_pm=target,
            closed_target_pm=self.goal, elapsed=elapsed, duration=self.duration,
            error=target-pm, kp=self.cfg['kp'], kd=self.cfg['kd'],
            estimated_pd=self.cfg['kp']*(target-pm)-self.cfg['kd']*velocity,
            effort_limit=self.cfg['effort_limit'], tracking_error_limit=.15)
        if abs(target-pm)>.15:
            self.cancel('tracking_error')
            raise ValueError('Gripper home tracking error: possible obstruction')
        if s>=1:
            self.state='settling'
            arrived=abs(pm-self.goal)<=self.cfg['tolerance'] and abs(velocity)<=self.cfg['velocity_tolerance']
            self.settled=self.settled+min(.02,now-self.last) if arrived else 0.
            if self.settled>=self.cfg['settle_seconds']:
                self.state,self.reason='succeeded','measured_closed_arrival';return None
            if elapsed>=self.duration+self.cfg['settle_timeout']:
                self.state,self.reason='not_reached','settle_timeout_returned_to_free';return None
        self.last=now
        return target
