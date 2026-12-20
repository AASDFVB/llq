"""Single-axis minimum-jerk target planner. No ROS or device I/O."""
import math


class Jog:
    def __init__(self, cfg, axes, gripper):
        self.cfg=cfg
        for key in ('max_velocity', 'max_gripper_velocity', 'max_step',
                    'gripper_max_step', 'tracking_error', 'gripper_tracking_error',
                    'tolerance', 'gripper_tolerance', 'settle_seconds', 'settle_timeout'):
            value=cfg[key]
            if not isinstance(value,(float,int)) or not math.isfinite(value) or value<=0:
                raise ValueError('Invalid jog '+key)
        if cfg['max_velocity']>.15 or cfg['max_gripper_velocity']>.03:
            raise ValueError('Jog speed exceeds conservative admission')
        if cfg['max_step']>math.pi/3+1e-12 or cfg['gripper_max_step']>.01:
            raise ValueError('Jog cumulative distance exceeds admission')
        duration_limit=cfg.get('max_duration',15.)
        if not math.isfinite(duration_limit) or not 0<duration_limit<=30:
            raise ValueError('Invalid jog duration bound')
        for key, cap in (('kp',500),('kd',5)):
            values=cfg[key]
            if len(values)!=6 or any(not math.isfinite(x) or not 0<=x/a['ratio']**2<=cap
                                     for x,a in zip(values,axes)):
                raise ValueError('Invalid six-axis jog '+key)
        # Match the operator-raised GripperHome admission cap (70) so CLI
        # gripper commands and Viser jog use the same configured gain range.
        if not 0<cfg['gripper_kp']<=90 or not 0<=cfg['gripper_kd']<=90:
            raise ValueError('Invalid gripper jog gain')
        if not 0<cfg['gripper_effort_limit']<=gripper['effort_limit']:
            raise ValueError('Invalid gripper jog effort limit')
        self.axes,self.gripper=axes,gripper
        self.state,self.reason='idle',''
        self.axis=None
        self.tracking_fault=None

    @property
    def active(self):return self.state in ('moving','settling')

    def start(self,name,target,now,positions,gripper_opening,initial_target=None):
        if self.active:raise ValueError('Jog already in progress')
        if name not in [a['name'] for a in self.axes]+['J6L']:
            raise ValueError('Unknown jog axis')
        if not math.isfinite(target) or not math.isfinite(now):
            raise ValueError('Nonfinite jog request')
        if name=='J6L':
            lo,hi=-self.gripper['finger_travel'],0.
            measured=gripper_opening
            step=self.cfg['gripper_max_step'];speed=self.cfg['max_gripper_velocity']
            takeover_tolerance=2*self.cfg['gripper_tolerance']
        else:
            i=int(name[1:]);a=self.axes[i];lo,hi=a['lower'],a['upper']
            measured=positions[i];step=self.cfg['max_step'];speed=self.cfg['max_velocity']
            takeover_tolerance=2*self.cfg['tolerance']
        initial=measured if initial_target is None else initial_target
        if (not math.isfinite(initial) or not lo<=initial<=hi
                or abs(initial-measured)>takeover_tolerance):
            raise ValueError('Jog takeover target differs from measured; wait for hold to settle')
        if not lo<=target<=hi or not math.isfinite(measured) or abs(target-measured)>step:
            raise ValueError('Jog target outside configured range/step')
        duration=max(.5,1.875*abs(target-initial)/speed)
        if duration>self.cfg.get('max_duration',15.):
            raise ValueError('Jog duration exceeds configured bound')
        self.axis=name;self.initial=initial;self.measured_start=measured;self.goal=target;self.started=now
        self.duration=duration
        self.last=now;self.settled=0.;self.state,self.reason='moving',''
        self.tracking_fault=None

    def cancel(self,reason='operator_cancel'):
        if self.active:self.state,self.reason='cancelled',reason

    def step(self,current,velocity,now):
        if not self.active:return None
        if not all(math.isfinite(x) for x in (current,velocity,now)) or now<self.last:
            raise ValueError('Invalid jog feedback/time')
        elapsed=now-self.started;s=min(1.,elapsed/self.duration)
        target=self.initial+(self.goal-self.initial)*s**3*(10+s*(-15+6*s))
        err=self.cfg['gripper_tracking_error' if self.axis=='J6L' else 'tracking_error']
        if abs(current-target)>err:
            unit='m' if self.axis=='J6L' else 'rad'
            self.tracking_fault=dict(axis=self.axis, position_unit=unit,
                velocity_unit=unit+'/s', trajectory_target=target, measured_position=current,
                measured_velocity=velocity, target_minus_measured=target-current,
                tracking_limit=err, elapsed_s=elapsed, duration_s=self.duration,
                start_target=self.initial, final_target=self.goal, phase=self.state)
            self.cancel('tracking_error')
            raise ValueError('Jog tracking error exceeded')
        if s>=1:
            self.state='settling'
            tol=self.cfg['gripper_tolerance' if self.axis=='J6L' else 'tolerance']
            if abs(current-self.goal)<=tol and abs(velocity)<=.04:
                self.settled+=min(now-self.last,.02)
            else:self.settled=0.
            if self.settled>=self.cfg['settle_seconds']:
                self.state,self.reason='succeeded','measured_arrival';return None
            if elapsed>=self.duration+self.cfg['settle_timeout']:
                self.state,self.reason='not_reached','settle_timeout';return None
        self.last=now
        return target
