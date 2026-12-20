"""Direct six-axis gravity controller, explicit enable only. No C-board commands."""
import json
import math
import time
from pathlib import Path
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from .model import GravityModel
from .control import validate, command, weighted_gravity, load_control_profile
from .can_transport import CanTransport, pack_mit
from .homing import Homing
from .gripper_home import GripperHome
from .gripper import finger_positions
from .gripper_hold import validate_gripper, hold_command
from .jog import Jog
from follower_interfaces.srv import Jog as JogRequest
from follower_interfaces.srv import ExecutePath
from follower_interfaces.srv import GripperTarget as GripperTargetRequest
from .path_motion import PathMotion
from .motion_contract import load_planning_axes


class Controller(Node):
    def __init__(self):
        super().__init__('follower_gravity_controller')
        profile = self.declare_parameter('profile', '').value
        self.cfg = load_control_profile(profile)
        self.axes = self.cfg['joints']
        self.gripper = self.cfg.get('gripper_hold')
        if self.gripper is not None: validate_gripper(self.gripper)
        self.gripper_on = self.gripper is not None and self.gripper['enabled']
        self.bus_axes = self.axes + ([self.gripper] if self.gripper_on else [])
        self.gripper_shift = 0.
        self.gripper_target = 0.
        self.payload_cfg = self.cfg.get('payload')
        self.payload_transition = 0.5
        if self.payload_cfg is not None:
            if not isinstance(self.payload_cfg, dict):
                raise ValueError('payload must be a mapping')
            transition = self.payload_cfg.get('transition_seconds', 0.5)
            if (isinstance(transition, bool) or not isinstance(transition, (int, float))
                    or not math.isfinite(transition) or not 0 < transition <= 10):
                raise ValueError('Invalid payload transition_seconds')
            self.payload_transition = float(transition)
        self.payload_gravity_gains = None
        if self.payload_cfg is not None:
            gains = self.payload_cfg.get('gravity_gains',
                                         self.cfg['controller']['gravity_gains'])
            if (not isinstance(gains, (list, tuple)) or len(gains) != 6
                    or any(isinstance(v, bool) or not isinstance(v, (int, float))
                           or not math.isfinite(v) or v < 0 for v in gains)):
                raise ValueError('payload gravity_gains must be six nonnegative finite numbers')
            self.payload_gravity_gains = [float(v) for v in gains]
        desc = Path(get_package_share_directory('follower_description'))
        self.model = GravityModel(desc/'urdf/follower.urdf',
                                 self.cfg['gravity_vector'], self.cfg['gripper_position'],
                                 payload=self.payload_cfg)
        self.bus = CanTransport(self.cfg['device'], self.bus_axes, self.cfg['feedback_timeout'])
        self.active = False
        self.fault = ''
        self.first_fault = None
        self.last_gripper_command = None
        self.samples = {}
        self.shift = [0.] * 6
        self.target = [0.] * 6
        self.hold_enabled = self.cfg['operation_mode']=='viser' or any(self.cfg['controller']['kp'])
        self.home_release_pending = False
        self.payload_home_active = False
        home_cfg=dict(self.cfg['home']) if 'home' in self.cfg else None
        if home_cfg is not None and self.cfg['operation_mode']=='viser':
            home_cfg.update(kp=self.cfg['controller']['kp'],kd=self.cfg['controller']['kd'])
        self.home = Homing(home_cfg, self.axes) if home_cfg is not None else None
        self.gripper_home = (GripperHome(self.cfg['gripper_home'], self.gripper)
                             if self.gripper_on and 'gripper_home' in self.cfg else None)
        self.gripper_command = None
        self.gripper_command_cfg = None
        if (self.cfg['operation_mode'] == 'cli' and self.gripper_on
                and 'gripper_home' in self.cfg and 'jog' in self.cfg):
            cfg = dict(self.cfg['gripper_home'])
            cfg.update(kp=self.cfg['jog']['gripper_kp'],
                       kd=self.cfg['jog']['gripper_kd'],
                       effort_limit=self.cfg['jog']['gripper_effort_limit'])
            self.gripper_command_cfg = cfg
            self.gripper_command = GripperHome(cfg, self.gripper)
        self.gripper_cli_hold = False
        self.gripper_cli_command = ''
        self.jog = Jog(dict(self.cfg['jog'],kp=self.cfg['controller']['kp'],
                           kd=self.cfg['controller']['kd']), self.axes, self.gripper) if 'jog' in self.cfg else None
        self.jog_gripper_shift = 0.
        planning_file=Path(profile).parent/'planning_limits.yaml'
        self.planning_axes=load_planning_axes(self.axes,planning_file)
        self.path = PathMotion(self.planning_axes)
        self.path_gripper_start = None
        self.payload_attached = False
        self.payload_scale = 0.0
        self.start = self.last_tick = time.monotonic()
        self.payload_last_tick = self.start
        self.js = self.create_publisher(JointState, '/follower/joint_states', 10)
        self.status = self.create_publisher(String, '/follower_gravity/control_status', 10)
        self.create_service(SetBool, '/follower_gravity/enable', self.enable)
        self.create_service(Trigger, '/follower_gravity/home', self.start_home)
        self.create_service(Trigger, '/follower_gravity/payload_home', self.start_payload_home)
        self.create_service(Trigger, '/follower_gravity/cancel_home', self.cancel_home)
        self.create_service(JogRequest, '/follower_gravity/jog', self.start_jog)
        self.create_service(Trigger, '/follower_gravity/cancel_jog', self.cancel_jog)
        self.create_service(Trigger, '/follower_gravity/release_hold', self.release_hold)
        self.create_service(ExecutePath, '/follower_gravity/execute_path', self.start_path)
        self.create_service(Trigger, '/follower_gravity/cancel_path', self.cancel_path)
        self.create_service(SetBool, '/follower_gravity/payload_attached', self.set_payload_attached)
        self.create_service(Trigger, '/follower_gravity/gripper_open', self.gripper_open)
        self.create_service(GripperTargetRequest, '/follower_gravity/gripper_grip', self.gripper_grip)
        self.create_service(Trigger, '/follower_gravity/gripper_close', self.gripper_close)
        self.create_service(Trigger, '/follower_gravity/cancel_gripper', self.cancel_gripper)
        self.create_timer(.01, self.tick)
        self.get_logger().info('Inactive: explicit on required; arm and gripper position hold' if self.gripper_on
                               else 'Inactive: explicit on required; motor7 untouched')

    def position(self, i, s):
        a = self.axes[i]
        return (s['raw_position']+self.shift[i])/(a['direction']*a['ratio'])+a['offset']

    def start_jog(self, req, resp):
        try:
            if getattr(self,'path',None) is not None and self.path.active:
                raise ValueError('Path active; cancel it before jog')
            if self.cfg['operation_mode']!='viser':raise ValueError('Jog is only available in Viser mode')
            if self.jog is None: raise ValueError('Jog not configured')
            if not self.active or self.fault or not self.healthy(True):
                raise ValueError('Fresh enabled feedback and gravity required')
            if abs(getattr(self,'payload_scale',0.)-float(getattr(self,'payload_attached',False)))>1e-9:
                raise ValueError('Wait for payload compensation transition')
            if req.joint_name=='J6L' and (getattr(self,'payload_attached',False) or getattr(self,'payload_scale',0.)>0):
                raise ValueError('Support and release payload before changing gripper target')
            if time.monotonic()-self.start < self.cfg['controller']['ramp_seconds']:
                raise ValueError('Wait for gravity ramp')
            if ((self.home is not None and self.home.active) or
                    (self.gripper_home is not None and self.gripper_home.active)):
                raise ValueError('Home active; jog rejected')
            if req.joint_name == 'J6L' and not self.gripper_on:
                raise ValueError('Gripper not enabled')
            positions=[self.position(i,self.samples[i]) for i in range(6)]
            gripper_opening=(finger_positions(self.samples[6]['raw_position']+self.gripper_shift,
                self.gripper)[0] if self.gripper_on else 0.)
            if req.joint_name != 'J6L':
                i=int(req.joint_name[1:]) if req.joint_name in [a['name'] for a in self.axes] else -1
                if i<0 or abs(self.samples[i]['velocity']/self.axes[i]['ratio'])>.05:
                    raise ValueError('Jog axis moving; wait until stationary')
            elif abs(self.samples[6]['velocity'])>.05:
                raise ValueError('Gripper moving; wait until stationary')
            # Continuous takeover: start from the currently held target, not a
            # fresh measured snapshot that would release residual hold torque.
            was_holding=getattr(self,'hold_enabled',True)
            if req.joint_name=='J6L':
                takeover=(finger_positions(self.gripper_target+self.gripper_shift,
                    self.gripper)[0] if was_holding else gripper_opening)
            else:
                takeover=self.target[i] if was_holding else positions[i]
            self.jog.start(req.joint_name,req.target,time.monotonic(),positions,
                gripper_opening,initial_target=takeover)
            if not getattr(self,'hold_enabled',True):
                self.target=positions.copy()
                if self.gripper_on:self.gripper_target=self.samples[6]['raw_position']
                self.hold_enabled=True
            if req.joint_name=='J6L':
                self.jog_gripper_shift=self.gripper_shift
            resp.accepted,resp.reason=True,'Single-axis jog queued, not arrived'
        except (ValueError,IndexError) as exc:
            resp.accepted,resp.reason=False,str(exc)
        return resp

    def start_path(self, req, resp):
        try:
            if self.cfg['operation_mode']!='viser':raise ValueError('Path requires Viser mode')
            if not self.active or self.fault or not self.healthy(True):
                raise ValueError('Fresh enabled healthy feedback required')
            if abs(getattr(self,'payload_scale',0.)-float(getattr(self,'payload_attached',False)))>1e-9:
                raise ValueError('Wait for payload compensation transition')
            if time.monotonic()-self.start<self.cfg['controller']['ramp_seconds']:
                raise ValueError('Wait until gravity ramp completed')
            if not self.gripper_on:raise ValueError('Full path requires measured gripper feedback')
            if any(m is not None and m.active for m in (self.jog,self.home,self.gripper_home,self.path)):
                raise ValueError('Motion already active; cancel first')
            if len(req.positions)!=len(req.times)*6:raise ValueError('Path needs N*6 positions')
            if not 2<=len(req.times)<=100:raise ValueError('Path requires 2..100 points')
            q=[self.position(i,self.samples[i]) for i in range(6)]
            dq=[self.samples[i]['velocity']/(a['direction']*a['ratio']) for i,a in enumerate(self.axes)]
            gs=self.samples[6]
            opening=finger_positions(gs['raw_position']+self.gripper_shift,self.gripper)[0]
            if not math.isfinite(req.gripper_position) or abs(opening-req.gripper_position)>.001:
                raise ValueError('Gripper moved since planning; replan')
            if abs(gs['velocity'])>.05:raise ValueError('Gripper must be stationary')
            points=[list(req.positions[i:i+6]) for i in range(0,len(req.positions),6)]
            self.path.start(points,list(req.times),q,dq,time.monotonic(),req.plan_id)
            self.target=q.copy()
            if not getattr(self,'payload_attached',False):self.gripper_target=gs['raw_position']
            self.path_gripper_start=opening
            self.hold_enabled=True
            resp.accepted,resp.reason=True,'Complete path accepted, not arrived; no collision avoidance'
        except (ValueError,TypeError) as exc:
            resp.accepted,resp.reason=False,str(exc)
        return resp

    def cancel_path(self,req,resp):
        if not self.path.active:
            resp.success,resp.message=False,'No path active'
        elif not self.active or not self.healthy(True):
            self.path.cancel('invalid_feedback')
            self.stop()
            resp.success,resp.message=False,'Feedback invalid; attempted disable, support arm'
        else:
            self.path.cancel('operator_cancel')
            self.target=[self.position(i,self.samples[i]) for i in range(6)]
            resp.success,resp.message=True,'Path cancelled; actual joint positions held, not a safety stop'
        return resp

    def set_payload_attached(self, req, resp):
        try:
            if getattr(self,'payload_home_active',False):
                raise ValueError('Payload home active; cancel arm motion first and support load')
            if self.payload_cfg is None:
                raise ValueError('Payload compensation not configured')
            if self.cfg['operation_mode']=='viser':
                if not self.active or self.fault or not self.healthy(True):
                    raise ValueError('Fresh active healthy feedback required')
                if any(m is not None and m.active for m in (self.home,self.gripper_home,self.path,self.jog)):
                    raise ValueError('Motion active; wait before switching payload')
                if req.data and (not self.hold_enabled or not self.gripper_on):
                    raise ValueError('Position hold and gripper required')
                if req.data and (abs(self.samples[6]['velocity'])>.05 or
                        abs(self.samples[6]['raw_position']-self.gripper_target)>.05):
                    raise ValueError('Gripper must be stationary near hold target')
            if req.data:
                mass = self.payload_cfg.get('mass_kg', 0.0)
                if not isinstance(mass, (int, float)) or isinstance(mass, bool) or not mass > 0:
                    raise ValueError('Payload mass_kg must be positive before attaching')
                if not self.active or self.fault or not self.healthy(True):
                    raise ValueError('Fresh active healthy gravity feedback required')
                motions = tuple(getattr(self, name, None)
                                for name in ('home', 'gripper_home', 'path', 'jog'))
                if any(m is not None and m.active for m in motions):
                    raise ValueError('Motion active; wait before attaching payload')
                if getattr(self, 'gripper_command', None) is not None and self.gripper_command.active:
                    raise ValueError('Gripper motion active; wait before attaching payload')
                self.payload_attached = True
                resp.success, resp.message = True, 'Payload ramp-in requested; gravity changes gradually'
            else:
                self.payload_attached = False
                if not self.active:
                    self.payload_scale = 0.0
                resp.success, resp.message = True, 'Payload ramp-out requested; gravity changes gradually'
        except ValueError as exc:
            resp.success, resp.message = False, str(exc)
        return resp

    def gripper_open(self, req, resp):
        return self.start_gripper_command('open', resp)

    def gripper_grip(self, req, resp):
        return self.start_gripper_command('grip', resp, target_xout=req.target_xout_rad)

    def gripper_close(self, req, resp):
        return self.start_gripper_command('close', resp)

    def start_gripper_command(self, kind, resp, target_xout=None):
        try:
            if self.cfg['operation_mode'] != 'cli':
                raise ValueError('Gripper command is only available in CLI mode')
            if self.gripper_command is None:
                raise ValueError('Gripper command not configured')
            if not self.gripper_on:
                raise ValueError('Gripper not enabled')
            if not self.active or self.fault or not self.healthy(True):
                raise ValueError('Fresh active healthy feedback required')
            for name in ('home', 'gripper_home', 'path', 'jog'):
                motion = getattr(self, name, None)
                if motion is not None and motion.active:
                    raise ValueError('Motion active; cancel first')
            if self.gripper_command.active:
                raise ValueError('Gripper command active; cancel first')
            gs = self.samples[6]
            pm = gs['raw_position']
            xout = pm + self.gripper_shift
            if kind not in ('open', 'close'):
                if kind != 'grip':
                    raise ValueError('Unknown gripper command')
            if kind == 'grip':
                goal = target_xout
                if (isinstance(goal, bool) or not isinstance(goal, (int, float))
                        or not math.isfinite(goal)):
                    raise ValueError('Gripper target_xout_rad must be finite')
            else:
                goal = self.gripper['open_xout' if kind == 'open' else 'closed_xout']
            low, high = sorted((self.gripper['closed_xout'], self.gripper['open_xout']))
            if not low <= goal <= high:
                raise ValueError('Gripper target_xout_rad outside calibrated endpoints')
            if kind == 'grip' and abs(goal - xout) <= 1e-4:
                self.gripper_target = pm
                self.gripper_cli_hold = True
                self.gripper_cli_command = 'grip'
                resp.accepted, resp.reason = True, 'Gripper holding current opening at requested target'
                return resp
            self.gripper_command.start(pm, xout, gs['velocity'], self.gripper_shift,
                                       time.monotonic(), goal_xout=goal)
            self.gripper_cli_hold = False
            self.gripper_cli_command = kind
            if kind == 'grip':
                resp.accepted, resp.reason = True, 'Gripper grip target queued; it holds the target after arrival'
            else:
                resp.success, resp.message = True, f'Gripper {kind} started, not arrived'
        except (ValueError, IndexError) as exc:
            if hasattr(resp, 'accepted'):
                resp.accepted, resp.reason = False, str(exc)
            else:
                resp.success, resp.message = False, str(exc)
        return resp

    def cancel_gripper(self, req, resp):
        if getattr(self,'payload_home_active',False):
            resp.success,resp.message=False,'Payload home active; cancel arm motion first'
        elif self.cfg['operation_mode'] != 'cli' or self.gripper_command is None:
            resp.success, resp.message = False, 'Gripper command not configured in CLI mode'
        elif self.gripper_command.active:
            self.gripper_command.cancel('operator_cancel')
            if 6 in self.samples:
                self.gripper_target = self.samples[6]['raw_position']
            self.gripper_cli_hold = True
            self.gripper_cli_command = 'hold'
            resp.success, resp.message = True, 'Gripper motion cancelled; holding current measured opening'
        elif self.gripper_cli_hold:
            self.gripper_cli_hold = False
            self.gripper_cli_command = ''
            resp.success, resp.message = True, 'Gripper hold released; normal free gripper behavior'
        else:
            resp.success, resp.message = False, 'No gripper command or hold active'
        return resp

    def cancel_jog(self,req,resp):
        if self.jog is None or not self.jog.active:
            resp.success,resp.message=False,'No jog active'
        else:
            axis=self.jog.axis
            self.jog.cancel()
            if axis=='J6L':
                self.gripper_target=self.samples[6]['raw_position']
            else:
                i=int(axis[1:]);self.target[i]=self.position(i,self.samples[i])
            resp.success,resp.message=True,'Jog cancelled; current position held, other targets unchanged'
        return resp

    def start_home(self, req, resp):
        if self.cfg['operation_mode']=='cli' and (getattr(self,'payload_attached',False) or getattr(self,'payload_scale',0.)>0):
            resp.success,resp.message=False,'Payload compensation active; use payload_home for arm-only return'
            return resp
        if abs(getattr(self,'payload_scale',0.)-float(getattr(self,'payload_attached',False)))>1e-9:
            resp.success,resp.message=False,'Wait for payload compensation transition'
            return resp
        if getattr(self,'gripper_cli_hold',False) or (
                getattr(self,'gripper_command',None) is not None and self.gripper_command.active):
            resp.success,resp.message=False,'Gripper command/hold active; cancel first'
            return resp
        if getattr(self,'path',None) is not None and self.path.active:
            resp.success,resp.message=False,'Path active; cancel first'
            return resp
        if self.jog is not None and self.jog.active:
            resp.success,resp.message=False,'Jog active; cancel first'
            return resp
        if ((self.home is not None and self.home.active) or
                (self.gripper_home is not None and self.gripper_home.active)):
            resp.success,resp.message=False,'Home already in progress; cancel first'
            return resp
        try:
            if self.home is None: raise ValueError('Home not configured')
            if not self.active or self.fault or not self.healthy(True):
                raise ValueError('Fresh active gravity feedback required')
            if time.monotonic()-self.start < self.cfg['controller']['ramp_seconds']:
                raise ValueError('Wait until gravity ramp completed')
            q=[self.position(i,self.samples[i]) for i in range(6)]
            dq=[self.samples[i]['velocity']/(a['direction']*a['ratio']) for i,a in enumerate(self.axes)]
            common_start=time.monotonic()
            self.home.start(q,dq,common_start)
            if self.gripper_on and self.cfg['operation_mode']=='cli':
                if self.gripper_home is None: raise ValueError('Gripper home not configured')
                gs=self.samples[6]
                self.gripper_home.start(gs['raw_position'],gs['raw_position']+self.gripper_shift,
                    gs['velocity'],self.gripper_shift,common_start)
            self.home_release_pending=self.cfg['operation_mode']=='cli'
            if self.cfg['operation_mode']=='viser':self.hold_enabled=True
            resp.success,resp.message=True,('Home started, not arrived; '+
                ('J0..J5 only, gripper target unchanged' if self.cfg['operation_mode']=='viser'
                 else 'gripper WILL CLOSE if enabled')+'; no obstacle avoidance')
        except ValueError as exc:
            if self.home is not None:self.home.cancel('request_rejected')
            if self.gripper_home is not None:self.gripper_home.cancel('request_rejected')
            resp.success,resp.message=False,str(exc)
        return resp

    def start_payload_home(self, req, resp):
        try:
            if self.cfg['operation_mode']!='cli':
                raise ValueError('Payload home is CLI only')
            if not self.active or self.fault or not self.healthy(True):
                raise ValueError('Fresh active gravity feedback required')
            if time.monotonic()-self.start < self.cfg['controller']['ramp_seconds']:
                raise ValueError('Wait until gravity ramp completed')
            if not getattr(self,'payload_attached',False) or getattr(self,'payload_scale',0.)<1.-1e-9:
                raise ValueError('Confirm actual grasp, enable payload and wait for ramp completion')
            if not self.gripper_on or not getattr(self,'gripper_cli_hold',False) or self.gripper_cli_command!='grip':
                raise ValueError('Gripper grip hold required')
            if any(m is not None and m.active for m in (self.home,self.gripper_home,self.jog,self.path,self.gripper_command)):
                raise ValueError('Motion already active')
            if self.home is None:raise ValueError('Home not configured')
            gs=self.samples[6]
            if abs(gs['velocity'])>.05 or abs(gs['raw_position']-self.gripper_target)>self.gripper_command_cfg['tolerance']:
                raise ValueError('Gripper grip not stationary or not at target')
            q=[self.position(i,self.samples[i]) for i in range(6)]
            dq=[self.samples[i]['velocity']/(a['direction']*a['ratio']) for i,a in enumerate(self.axes)]
            self.home.start(q,dq,time.monotonic())
            self.home_release_pending=False
            self.payload_home_active=True
            resp.success,resp.message=True,'Payload home started; arm only, grip target unchanged; no obstacle avoidance'
        except ValueError as exc:
            resp.success,resp.message=False,str(exc)
        return resp

    def cancel_home(self, req, resp):
        if ((self.home is not None and self.home.active) or
                (self.gripper_home is not None and self.gripper_home.active)):
            if self.home is not None:self.home.cancel()
            if self.gripper_home is not None:self.gripper_home.cancel()
            self.home_release_pending=False
            self.target=[self.position(i,self.samples[i]) for i in range(6)]
            if self.gripper_on and not getattr(self,'payload_home_active',False) and not getattr(self,'payload_attached',False):self.gripper_target=self.samples[6]['raw_position']
            self.payload_home_active=False
            resp.success,resp.message=True,'Home cancelled; current arm/gripper position held, not a physical stop'
        else:
            resp.success,resp.message=False,'No home active'
        return resp

    def healthy(self, enabled):
        now = time.monotonic()
        if any(i not in self.samples for i in range(7 if getattr(self,'gripper_on',False) else 6)): return False
        for i, a in enumerate(self.axes):
            s = self.samples[i]
            if (not 0 <= now-s['stamp'] <= self.cfg['feedback_timeout'] or
                s['error'] not in ((1,) if enabled else (0,)) or
                not a['lower'] <= self.position(i, s) <= a['upper']): return False
        if getattr(self,'gripper_on',False):
            s=self.samples[6]
            if not 0 <= now-s['stamp'] <= self.cfg['feedback_timeout'] or s['error'] != (1 if enabled else 0): return False
            try: finger_positions(s['raw_position']+self.gripper_shift,self.gripper)
            except ValueError: return False
        return True

    def release_hold(self, req, resp):
        if getattr(self,'payload_attached',False) or getattr(self,'payload_scale',0.)>0:
            resp.success,resp.message=False,'Payload compensation active; support load before releasing hold'
        elif not self.active or self.fault or not self.healthy(True):
            resp.success,resp.message=False,'Fresh active gravity feedback required'
        elif any(m is not None and m.active for m in (self.jog,self.home,self.gripper_home,getattr(self,'path',None))):
            resp.success,resp.message=False,'Cancel motion first; support arm before releasing hold'
        else:
            self.target=[self.position(i,self.samples[i]) for i in range(6)]
            if self.gripper_on:self.gripper_target=self.samples[6]['raw_position']
            self.hold_enabled=False
            resp.success,resp.message=True,'Position KP released; gravity and damping remain. Support arm/gripper.'
        return resp

    def feedback_diagnostics(self):
        rows = []
        now = time.monotonic()
        for i, a in enumerate(self.axes):
            s = self.samples.get(i)
            if s is None:
                rows.append(dict(axis=a['name'], received=False))
                continue
            q = self.position(i, s)
            rows.append(dict(axis=a['name'], received=True, age=round(now-s['stamp'], 4),
                             error=s['error'], q=q, lower=a['lower'], upper=a['upper'],
                             in_bounds=a['lower'] <= q <= a['upper']))
        return rows

    def send(self, i, values):
        self.bus.send(i, pack_mit(values['position'], values['velocity'], values['kp'],
                                 values['kd'], values['tau'], self.axes[i]))

    def probe(self):
        # kp=kd=tau=0; actual position reference is irrelevant, never enables.
        for i in range(6):
            p = self.samples.get(i, {}).get('raw_position', 0.)
            self.send(i, dict(position=p, velocity=0., kp=0., kd=0., tau=0.))
        if getattr(self,'gripper_on',False):
            p=self.samples.get(6,{}).get('raw_position',self.gripper_target)
            self.bus.gripper_send(pack_mit(p,0.,0.,0.,0.,self.gripper))

    def wait_feedback(self, enabled):
        end = time.monotonic()+self.cfg['feedback_timeout']
        while time.monotonic() < end:
            self.samples.update(self.bus.poll())
            if self.healthy(enabled): return True
            time.sleep(.001)
        return False

    def stop(self):
        self.active = False
        self.payload_home_active=False
        if hasattr(self, 'payload_attached'):
            self.payload_attached = False
            self.payload_scale = 0.0
        self.home_release_pending=False
        if getattr(self,'path',None) is not None:self.path.cancel('disabled_or_fault')
        if getattr(self,'home',None) is not None: self.home.cancel('disabled_or_fault')
        if getattr(self,'gripper_home',None) is not None: self.gripper_home.cancel('disabled_or_fault')
        if getattr(self,'jog',None) is not None: self.jog.cancel('disabled_or_fault')
        if getattr(self,'gripper_command',None) is not None: self.gripper_command.cancel('disabled_or_fault')
        if hasattr(self,'gripper_cli_hold'):
            self.gripper_cli_hold=False
            self.gripper_cli_command=''
        self.bus.special(0xfd, range(7)) if getattr(self,'gripper_on',False) else self.bus.special(0xfd)

    def enable(self, req, resp):
        if not req.data:
            try:
                self.stop()
                self.samples.clear()
                self.probe()
                resp.success = self.wait_feedback(False)
                resp.message = 'Six motors disabled' if resp.success else 'Disable not confirmed; keep support and use physical stop'
            except Exception as e:
                resp.success, resp.message = False, 'Disable delivery unknown: '+str(e)
            return resp
        if self.active:
            resp.success, resp.message = True, 'Already active; no re-latch'
            return resp
        if self.fault:
            resp.success, resp.message = False, 'Latched fault: restart after diagnosis: '+self.fault
            return resp
        try:
            # Device readback and coordinate bridge before first enable.
            for i, a in enumerate(self.axes):
                if self.bus.read_register(a['motor_id'], 7) != a['feedback_id']:
                    raise ValueError('MST mismatch')
                for reg, key in ((0x15,'p_max'),(0x16,'v_max'),(0x17,'t_max')):
                    if not math.isclose(self.bus.read_float(a['motor_id'],reg),a[key],rel_tol=1e-4):
                        raise ValueError(a['name']+' '+key+' device mismatch')
                pm = self.bus.read_float(a['motor_id'],0x50)
                xo = self.bus.read_float(a['motor_id'],0x51)
                self.shift[i] = xo-pm
            self.samples.clear()
            if self.gripper_on:
                a=self.gripper
                if self.bus.read_register(7,7)!=a['feedback_id']: raise ValueError('Gripper MST mismatch')
                for reg,key in ((0x15,'p_max'),(0x16,'v_max'),(0x17,'t_max')):
                    if not math.isclose(self.bus.read_float(7,reg),a[key],rel_tol=1e-4):
                        raise ValueError('Gripper '+key+' mismatch')
                pm=self.bus.read_float(7,0x50);xo=self.bus.read_float(7,0x51)
                finger_positions(xo,a)
                self.gripper_shift=xo-pm
                self.gripper_target=pm
            self.probe()
            if not self.wait_feedback(False):
                raise ValueError('Require six fresh disabled feedbacks within bounds: ' +
                                 json.dumps(self.feedback_diagnostics()))
            self.target = [self.position(i,self.samples[i]) for i in range(6)]
            self.bus.special(0xfc)
            if self.gripper_on: self.bus.gripper_enable()
            self.samples.clear()
            self.probe()
            if not self.wait_feedback(True): raise ValueError('Enable not confirmed')
            self.start = self.last_tick = time.monotonic()
            self.payload_last_tick = self.start
            self.payload_attached = False
            self.payload_scale = 0.0
            if getattr(self,'gripper_command',None) is not None:
                self.gripper_command.cancel('enable_reset')
            self.gripper_cli_hold = False
            self.gripper_cli_command = ''
            self.hold_enabled = self.cfg['operation_mode']=='viser' or any(self.cfg['controller']['kp'])
            self.active = True
            resp.success, resp.message = True, ('Follower gravity active, ramping; motor7 '+
                ('position hold, no gripper gravity FF' if self.gripper_on else 'untouched')+'. Check fresh status.')
        except Exception as e:
            self.fault = str(e)
            try: self.stop()
            except Exception: pass
            resp.success, resp.message = False, self.fault+'; support arm, disable delivery not guaranteed'
        return resp

    def tick(self):
        try:
            incoming = self.bus.poll()
            if self.active:
                for i, sample in incoming.items():
                    previous = self.samples.get(i)
                    if previous and abs(sample['raw_position']-previous['raw_position']) > .5:
                        raise ValueError(f'motor{i+1} position discontinuity; no automatic turn correction')
            self.samples.update(incoming)
            now = time.monotonic()
            if self.active:
                if now-self.last_tick > .1: raise ValueError('Control scheduling overrun')
                if not self.healthy(True):
                    raise ValueError('Feedback missing/stale/error/bounds: ' +
                                     json.dumps(self.feedback_diagnostics()))
                payload_scale = 0.0
                if getattr(self,'payload_cfg',None) is not None:
                    last = getattr(self,'payload_last_tick',now)
                    elapsed = max(0., min(now-last, .05))
                    self.payload_last_tick = now
                    target = 1.0 if getattr(self,'payload_attached',False) else 0.0
                    step = elapsed / getattr(self,'payload_transition',.5)
                    current = getattr(self,'payload_scale',0.0)
                    payload_scale = min(target, current+step) if target > current else max(target, current-step)
                    self.payload_scale = payload_scale
                q = [self.position(i,self.samples[i]) for i in range(6)]
                dq = [self.samples[i]['velocity']/(a['direction']*a['ratio']) for i,a in enumerate(self.axes)]
                if self.gripper_on:
                    gs=self.samples[6]
                    xout=gs['raw_position']+self.gripper_shift
                    opening=finger_positions(xout,self.gripper)[0]
                c = self.cfg['controller']; ramp=(now-self.start)/c['ramp_seconds']
                if getattr(self,'payload_cfg',None) is not None:
                    if self.gripper_on:
                        base_g,payload_g=self.model.compute_parts(q,gripper_position=opening)
                    else:
                        base_g,payload_g=self.model.compute_parts(q)
                    g=weighted_gravity(base_g,payload_g,c['gravity_gains'],
                                       getattr(self,'payload_gravity_gains',c['gravity_gains']),
                                       payload_scale)
                    command_gains=[1.0]*6
                else:
                    if self.gripper_on:
                        g=self.model.compute(q,gripper_position=opening,payload_scale=0.0)
                    else:
                        g = self.model.compute(q,payload_scale=0.0)
                    command_gains=c['gravity_gains']
                if getattr(self,'home_release_pending',False):
                    done=self.home is not None and not self.home.active
                    grip_done=not self.gripper_on or (self.gripper_home is not None and not self.gripper_home.active)
                    if done and grip_done:
                        if self.home.state=='succeeded' and (not self.gripper_on or self.gripper_home.state=='succeeded'):
                            self.hold_enabled=self.cfg['operation_mode']=='cli' and any(c['kp'])
                        self.home_release_pending=False
                kp,kd=c['kp'],c['kd']
                if not getattr(self,'hold_enabled',True): kp=[0.]*6
                if getattr(self,'path',None) is not None and self.path.active:
                    if abs(opening-self.path_gripper_start)>.001:
                        raise ValueError('Gripper opening changed during planned path')
                    planned=self.path.step(q,dq,now)
                    self.target=(list(self.path.goal) if self.path.state=='succeeded' else q.copy()) if planned is None else list(planned)
                if self.jog is not None and self.jog.active and self.jog.axis!='J6L':
                    i=int(self.jog.axis[1:])
                    planned=self.jog.step(q[i],dq[i],now)
                    if planned is None:
                        self.target[i]=self.jog.goal if self.jog.state=='succeeded' else q[i]
                    else:
                        self.target[i]=planned
                        # Viser motion and holding share controller KP/KD.
                if self.home is not None and self.home.active:
                    if getattr(self,'payload_home_active',False):
                        if (not self.payload_attached or self.payload_scale<1.-1e-9
                                or not self.gripper_cli_hold
                                or abs(gs['raw_position']-self.gripper_target)>self.gripper_command_cfg['tolerance']):
                            raise ValueError('Payload home grip or compensation lost; support load')
                    next_target=self.home.step(q,dq,now)
                    if next_target is None:
                        self.target=[0.]*6 if self.home.state=='succeeded' else q.copy()
                        self.payload_home_active=False
                    else:
                        self.target=next_target
                        if self.cfg['operation_mode']=='viser':
                            kp,kd=c['kp'],c['kd']
                        else:
                            kp,kd=self.cfg['home']['kp'],self.cfg['home']['kd']
                pending=[]
                for i,a in enumerate(self.axes):
                    values=command(a,q[i],dq[i],self.target[i],g[i],kp[i],kd[i],command_gains[i],ramp)
                    # q_motor in command() is XOUT coordinates; MIT uses P_M.
                    values['position']-=self.shift[i]
                    pending.append((i,values))
                if self.gripper_on:
                    gc=(self.gripper if getattr(self,'hold_enabled',True) else dict(self.gripper,kp=0.))
                    target_pm=self.gripper_target
                    if self.gripper_home is not None and self.gripper_home.active:
                        planned=self.gripper_home.step(gs['raw_position'],gs['velocity'],now)
                        if planned is not None:
                            target_pm=planned
                            gc=dict(self.gripper,**{k:self.cfg['gripper_home'][k]
                                    for k in ('kp','kd','effort_limit')})
                        else:
                            self.gripper_target=(self.gripper_home.goal if self.gripper_home.state=='succeeded'
                                                 else gs['raw_position'])
                            target_pm=self.gripper_target
                    if self.jog is not None and self.jog.active and self.jog.axis=='J6L':
                        if abs(self.gripper_shift-self.jog_gripper_shift)>1e-9:
                            raise ValueError('Gripper calibration changed during jog')
                        planned_open=self.jog.step(opening,gs['velocity']*(
                            -self.gripper['finger_travel']/(self.gripper['open_xout']-
                             self.gripper['closed_xout'])),now)
                        if planned_open is not None:
                            target_pm=self.gripper['closed_xout']+planned_open*(
                                self.gripper['open_xout']-self.gripper['closed_xout'])/(
                                    -self.gripper['finger_travel'])-self.gripper_shift
                            gc=dict(self.gripper,kp=self.cfg['jog']['gripper_kp'],
                                kd=self.cfg['jog']['gripper_kd'],
                                effort_limit=self.cfg['jog']['gripper_effort_limit'])
                        else:
                            self.gripper_target=(self.gripper['closed_xout']+self.jog.goal*(
                                self.gripper['open_xout']-self.gripper['closed_xout'])/(
                                -self.gripper['finger_travel'])-self.gripper_shift
                                if self.jog.state=='succeeded' else gs['raw_position'])
                            target_pm=self.gripper_target
                    gripper_command = getattr(self,'gripper_command',None)
                    if gripper_command is not None and (
                            gripper_command.active or getattr(self,'gripper_cli_hold',False)):
                        command_cfg = self.gripper_command_cfg
                        if gripper_command.active:
                            planned = gripper_command.step(
                                gs['raw_position'], gs['velocity'], now)
                            if planned is not None:
                                target_pm = planned
                            else:
                                if gripper_command.state == 'succeeded':
                                    self.gripper_target = gripper_command.goal
                                else:
                                    self.gripper_target = gs['raw_position']
                                self.gripper_cli_hold = True
                                target_pm = self.gripper_target
                        else:
                            target_pm = self.gripper_target
                        gc = dict(self.gripper, kp=command_cfg['kp'], kd=command_cfg['kd'],
                                  effort_limit=command_cfg['effort_limit'])
                    values=hold_command(gc,gs['raw_position'],xout,gs['velocity'],target_pm,min(1.,ramp))
                    gripper_frame=pack_mit(values['position'],values['velocity'],
                        values['kp'],values['kd'],values['tau'],self.gripper)
                    gripper_command=dict(values)
                for i,values in pending: self.send(i,values)
                if self.gripper_on: self.bus.gripper_send(gripper_frame)
                if self.gripper_on:
                    self.last_gripper_command=dict(target_pm=gripper_command['position'],kp=gripper_command['kp'],
                        kd=gripper_command['kd'],tau=gripper_command['tau'],sent_monotonic=now)
                m=JointState();m.header.stamp=self.get_clock().now().to_msg()
                m.name=[a['name'] for a in self.axes];m.position=q;m.velocity=dq
                m.effort=[self.samples[i]['torque']*a['direction']*a['ratio'] for i,a in enumerate(self.axes)]
                if self.gripper_on:
                    m.name.extend(['J6L','J6R']);m.position.extend([opening,-opening])
                    m.velocity.extend([0.,0.]);m.effort.extend([0.,0.])
                self.js.publish(m)
            self.last_tick = now
        except Exception as e:
            self.fault = str(e)
            if self.first_fault is None:
                s=self.samples.get(6)
                jog_diagnostic=None
                if self.fault=='Jog tracking error exceeded' and self.jog is not None:
                    jog_diagnostic=dict(self.jog.tracking_fault or {})
                    axis=jog_diagnostic.get('axis')
                    if axis=='J6L':
                        sample=s
                        torque_factor=1.
                        torque_side='motor'
                    else:
                        index=next((i for i,a in enumerate(self.axes) if a['name']==axis),None)
                        sample=self.samples.get(index)
                        torque_factor=(self.axes[index]['direction']*self.axes[index]['ratio']
                                       if index is not None else 1.)
                        torque_side='joint'
                    if sample is not None:
                        jog_diagnostic.update(feedback_torque_nm=sample['torque']*torque_factor,
                            feedback_torque_side=torque_side,
                            feedback_stamp_monotonic=sample['stamp'])
                    jog_diagnostic['payload_scale']=getattr(self,'payload_scale',0.)
                self.first_fault=dict(reason=self.fault,monotonic=time.monotonic(),
                    gripper_feedback=dict(s) if s else None,
                    gripper_shift=self.gripper_shift,
                    gripper_home=dict(self.gripper_home.last_diagnostic)
                        if self.gripper_home and self.gripper_home.last_diagnostic else None,
                    path_diagnostic=self.path.last_diagnostic if getattr(self,'path',None) else None,
                    jog_diagnostic=jog_diagnostic,
                    last_gripper_command=self.last_gripper_command)
                self.get_logger().error('First fault snapshot: '+json.dumps(self.first_fault))
            if self.active:
                try: self.stop()
                except Exception: pass
        self.status.publish(String(data=json.dumps(dict(active=self.active,fault=self.fault,
            operation_mode=self.cfg['operation_mode'],
            controller_parameters=dict(kp=list(self.cfg['controller']['kp']),
                kd=list(self.cfg['controller']['kd']),
                gravity_gains=list(self.cfg['controller']['gravity_gains']),
                ramp_seconds=self.cfg['controller']['ramp_seconds']),
            first_fault=getattr(self,'first_fault',None),
            mode='gravity',controlled_motors=list(range(1,8 if self.gripper_on else 7)),
            motor7='position_hold_with_closed_home' if self.gripper_on else 'untouched',
            arm_hold_targets=list(self.target),
            gripper_hold_target_pm=self.gripper_target if self.gripper_on else None,
            position_hold_enabled=getattr(self,'hold_enabled',True),
            payload_configured=getattr(self,'payload_cfg',None) is not None,
            payload_attached=bool(getattr(self,'payload_attached',False)),
            payload_scale=round(getattr(self,'payload_scale',0.0),6),
            payload_home_active=getattr(self,'payload_home_active',False),
            payload_mass_kg=(self.payload_cfg.get('mass_kg') if getattr(self,'payload_cfg',None) else None),
            payload_gravity_gains=(list(getattr(self,'payload_gravity_gains'))
                                   if getattr(self,'payload_cfg',None) and getattr(self,'payload_gravity_gains',None)
                                   is not None else None),
            gripper_cli_hold=bool(getattr(self,'gripper_cli_hold',False)),
            gripper_cli_command=getattr(self,'gripper_cli_command',''),
            gripper_command_state=(self.gripper_command.state
                                   if getattr(self,'gripper_command',None) is not None else 'disabled'),
            gripper_command_reason=(self.gripper_command.reason
                                    if getattr(self,'gripper_command',None) is not None else ''),
            feedback_valid=self.healthy(True) if self.active else False,
            home_state=self.home.state if self.home else 'disabled',
            home_reason=self.home.reason if self.home else '',
            home_trajectory_duration=getattr(self.home,'duration',None),
            gripper_home_trajectory_duration=getattr(self.gripper_home,'duration',None),
            gripper_home_state=self.gripper_home.state if self.gripper_home else 'disabled',
            gripper_home_reason=self.gripper_home.reason if self.gripper_home else '',
            jog_state=self.jog.state if self.jog else 'disabled',
            jog_axis=self.jog.axis if self.jog else None,
            jog_reason=self.jog.reason if self.jog else '',
            path_state=self.path.state if getattr(self,'path',None) else 'disabled',
            path_plan_id=self.path.plan_id if getattr(self,'path',None) else '',
            path_reason=self.path.reason if getattr(self,'path',None) else '',
            path_duration=getattr(getattr(self,'path',None),'duration',None)))))


def main():
    rclpy.init(); node=None
    try:
        node=Controller();rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        if node is not None:
            try:
                if node.active: node.stop()
            finally:
                node.bus.close();node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
