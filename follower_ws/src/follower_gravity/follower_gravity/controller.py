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
from .control import validate, command
from .can_transport import CanTransport, pack_mit
from .homing import Homing
from .gripper_home import GripperHome
from .gripper import finger_positions
from .gripper_hold import validate_gripper, hold_command
from .jog import Jog
from follower_interfaces.srv import Jog as JogRequest


class Controller(Node):
    def __init__(self):
        super().__init__('follower_gravity_controller')
        profile = self.declare_parameter('profile', '').value
        self.cfg = validate(yaml.safe_load(Path(profile).read_text()))
        self.axes = self.cfg['joints']
        self.gripper = self.cfg.get('gripper_hold')
        if self.gripper is not None: validate_gripper(self.gripper)
        self.gripper_on = self.gripper is not None and self.gripper['enabled']
        self.bus_axes = self.axes + ([self.gripper] if self.gripper_on else [])
        self.gripper_shift = 0.
        self.gripper_target = 0.
        desc = Path(get_package_share_directory('follower_description'))
        self.model = GravityModel(desc/'urdf/follower.urdf',
                                 self.cfg['gravity_vector'], self.cfg['gripper_position'])
        self.bus = CanTransport(self.cfg['device'], self.bus_axes, self.cfg['feedback_timeout'])
        self.active = False
        self.fault = ''
        self.first_fault = None
        self.last_gripper_command = None
        self.samples = {}
        self.shift = [0.] * 6
        self.target = [0.] * 6
        self.hold_enabled = self.cfg['operation_mode']=='viser'
        self.home_release_pending = False
        self.home = Homing(self.cfg['home'], self.axes) if 'home' in self.cfg else None
        self.gripper_home = (GripperHome(self.cfg['gripper_home'], self.gripper)
                             if self.gripper_on and 'gripper_home' in self.cfg else None)
        self.jog = Jog(self.cfg['jog'], self.axes, self.gripper) if 'jog' in self.cfg else None
        self.jog_gripper_shift = 0.
        self.start = self.last_tick = time.monotonic()
        self.js = self.create_publisher(JointState, '/follower/joint_states', 10)
        self.status = self.create_publisher(String, '/follower_gravity/control_status', 10)
        self.create_service(SetBool, '/follower_gravity/enable', self.enable)
        self.create_service(Trigger, '/follower_gravity/home', self.start_home)
        self.create_service(Trigger, '/follower_gravity/cancel_home', self.cancel_home)
        self.create_service(JogRequest, '/follower_gravity/jog', self.start_jog)
        self.create_service(Trigger, '/follower_gravity/cancel_jog', self.cancel_jog)
        self.create_service(Trigger, '/follower_gravity/release_hold', self.release_hold)
        self.create_timer(.01, self.tick)
        self.get_logger().info('Inactive: explicit on required; arm and gripper position hold' if self.gripper_on
                               else 'Inactive: explicit on required; motor7 untouched')

    def position(self, i, s):
        a = self.axes[i]
        return (s['raw_position']+self.shift[i])/(a['direction']*a['ratio'])+a['offset']

    def start_jog(self, req, resp):
        try:
            if self.cfg['operation_mode']!='viser':raise ValueError('Jog is only available in Viser mode')
            if self.jog is None: raise ValueError('Jog not configured')
            if not self.active or self.fault or not self.healthy(True):
                raise ValueError('Fresh enabled feedback and gravity required')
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
            self.jog.start(req.joint_name,req.target,time.monotonic(),positions,gripper_opening)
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
        if self.cfg['operation_mode']!='cli':
            resp.success,resp.message=False,'Home is only available in CLI mode'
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
            if self.gripper_on:
                if self.gripper_home is None: raise ValueError('Gripper home not configured')
                gs=self.samples[6]
                self.gripper_home.start(gs['raw_position'],gs['raw_position']+self.gripper_shift,
                    gs['velocity'],self.gripper_shift,common_start)
            self.home_release_pending=True
            resp.success,resp.message=True,'Home started, not arrived; gripper WILL CLOSE if enabled; no obstacle avoidance'
        except ValueError as exc:
            if self.home is not None:self.home.cancel('request_rejected')
            if self.gripper_home is not None:self.gripper_home.cancel('request_rejected')
            resp.success,resp.message=False,str(exc)
        return resp

    def cancel_home(self, req, resp):
        if ((self.home is not None and self.home.active) or
                (self.gripper_home is not None and self.gripper_home.active)):
            if self.home is not None:self.home.cancel()
            if self.gripper_home is not None:self.gripper_home.cancel()
            self.home_release_pending=False
            self.target=[self.position(i,self.samples[i]) for i in range(6)]
            if self.gripper_on:self.gripper_target=self.samples[6]['raw_position']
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
        if not self.active or self.fault or not self.healthy(True):
            resp.success,resp.message=False,'Fresh active gravity feedback required'
        elif any(m is not None and m.active for m in (self.jog,self.home,self.gripper_home)):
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
        self.home_release_pending=False
        if getattr(self,'home',None) is not None: self.home.cancel('disabled_or_fault')
        if getattr(self,'gripper_home',None) is not None: self.gripper_home.cancel('disabled_or_fault')
        if getattr(self,'jog',None) is not None: self.jog.cancel('disabled_or_fault')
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
            self.hold_enabled = self.cfg['operation_mode']=='viser'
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
                q = [self.position(i,self.samples[i]) for i in range(6)]
                dq = [self.samples[i]['velocity']/(a['direction']*a['ratio']) for i,a in enumerate(self.axes)]
                if self.gripper_on:
                    gs=self.samples[6]
                    xout=gs['raw_position']+self.gripper_shift
                    opening=finger_positions(xout,self.gripper)[0]
                    g=self.model.compute(q,gripper_position=opening)
                else:
                    g = self.model.compute(q)
                c = self.cfg['controller']; ramp=(now-self.start)/c['ramp_seconds']
                if getattr(self,'home_release_pending',False):
                    done=self.home is not None and not self.home.active
                    grip_done=not self.gripper_on or (self.gripper_home is not None and not self.gripper_home.active)
                    if done and grip_done:
                        if self.home.state=='succeeded' and (not self.gripper_on or self.gripper_home.state=='succeeded'):
                            self.hold_enabled=False
                        self.home_release_pending=False
                kp,kd=c['kp'],c['kd']
                if not getattr(self,'hold_enabled',True): kp=[0.]*6
                if self.jog is not None and self.jog.active and self.jog.axis!='J6L':
                    i=int(self.jog.axis[1:])
                    planned=self.jog.step(q[i],dq[i],now)
                    if planned is None:
                        self.target[i]=self.jog.goal if self.jog.state=='succeeded' else q[i]
                    else:
                        self.target[i]=planned
                        kp=list(kp);kd=list(kd)
                        kp[i]=self.cfg['jog']['kp'][i];kd[i]=self.cfg['jog']['kd'][i]
                if self.home is not None and self.home.active:
                    next_target=self.home.step(q,dq,now)
                    if next_target is None:
                        self.target=[0.]*6 if self.home.state=='succeeded' else q.copy()
                    else:
                        self.target=next_target
                        kp,kd=self.cfg['home']['kp'],self.cfg['home']['kd']
                pending=[]
                for i,a in enumerate(self.axes):
                    values=command(a,q[i],dq[i],self.target[i],g[i],kp[i],kd[i],c['gravity_gains'][i],ramp)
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
                self.first_fault=dict(reason=self.fault,monotonic=time.monotonic(),
                    gripper_feedback=dict(s) if s else None,
                    gripper_shift=self.gripper_shift,
                    gripper_home=dict(self.gripper_home.last_diagnostic)
                        if self.gripper_home and self.gripper_home.last_diagnostic else None,
                    last_gripper_command=self.last_gripper_command)
                self.get_logger().error('First fault snapshot: '+json.dumps(self.first_fault))
            if self.active:
                try: self.stop()
                except Exception: pass
        self.status.publish(String(data=json.dumps(dict(active=self.active,fault=self.fault,
            operation_mode=self.cfg['operation_mode'],
            first_fault=getattr(self,'first_fault',None),
            mode='gravity',controlled_motors=list(range(1,8 if self.gripper_on else 7)),
            motor7='position_hold_with_closed_home' if self.gripper_on else 'untouched',
            arm_hold_targets=list(self.target),
            gripper_hold_target_pm=self.gripper_target if self.gripper_on else None,
            position_hold_enabled=getattr(self,'hold_enabled',True),
            feedback_valid=self.healthy(True) if self.active else False,
            home_state=self.home.state if self.home else 'disabled',
            home_reason=self.home.reason if self.home else '',
            home_trajectory_duration=getattr(self.home,'duration',None),
            gripper_home_trajectory_duration=getattr(self.gripper_home,'duration',None),
            gripper_home_state=self.gripper_home.state if self.gripper_home else 'disabled',
            gripper_home_reason=self.gripper_home.reason if self.gripper_home else '',
            jog_state=self.jog.state if self.jog else 'disabled',
            jog_axis=self.jog.axis if self.jog else None,
            jog_reason=self.jog.reason if self.jog else ''))))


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
