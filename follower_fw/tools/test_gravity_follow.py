"""Offline tests only: no ROS initialization or serial device access."""
import struct
import unittest
from types import SimpleNamespace as NS

from gravity_follow import FollowSession, JOINT_NAMES, LeaderInput
from gravity_console import CommandRejected, Link, frame


class Clock:
    def __init__(self):
        self.now = 10.

    def __call__(self):
        return self.now

    def ns(self):
        return round(self.now * 1e9)


def messages(clock, q=(.1, .2, .3, .4, .5, .6), stamp=None):
    stamp = clock.ns() if stamp is None else stamp
    header = NS(stamp=NS(sec=stamp // 10**9, nanosec=stamp % 10**9))
    names = (*JOINT_NAMES, 'j6_joint')
    return (NS(header=header, name=names, position=(*q, 2.), velocity=(0.,) * 7),
            NS(header=header, joint_names=names, valid=[True] * 7, feedback_age=[0.] * 7,
               error_code=[0, 1, 0, 1, 0, 1, 0], temperature=[25.] * 7,
               fault=False, mode='gravity'))


class FakeLink:
    def __init__(self):
        self.calls = []
        self.state = 0
        self.g = (1, 1, 0, 1., 0.)
        self.home = (0, 1, 0)
        self.grip = (0, 0, 0)
        self.seen = 0x7f  # calibrated + all seven axes fresh
        self.fail = None
        self.on_request = lambda cmd: None
        self.operator_calls = []

    def request(self, cmd, response=None, payload=b''):
        self.calls.append((cmd, response, payload))
        self.on_request(cmd)
        if cmd == self.fail:
            raise TimeoutError('mock timeout')
        if cmd == 0x0d:
            assert response == 0x86
            return struct.pack('<BBBff', *self.g)
        if cmd == 0x10:
            assert response == 0x88
            return bytes(self.home)
        if cmd == 0x12:
            assert response == 0x89
            return bytes(self.grip)
        if cmd == 0x16:
            assert response == 0x8a
            return bytes([self.state])
        if cmd == 0x0e:
            assert response == 0x87
            return struct.pack('<BB7f', 1, self.seen, 0., 0., 0., 0., 0., 0., 0.)
        if cmd in (0x11, 0x0c):
            self.operator_calls.append((cmd, payload))
            return b''
        if cmd == 0x14:
            assert self.state in (0, 2) and len(payload) == 24
            self.state = 2
        elif cmd == 0x15:
            assert not payload
            self.state = 0
        else:
            raise AssertionError(f'unexpected cmd: {cmd:#x}')

    def write_only(self, cmd, payload=b''):
        self.calls.append((cmd, None, payload))
        if cmd == 0x14:
            self.state = 2
        elif cmd == 0x15:
            self.state = 0
        return 1

    def pump(self):
        pass

    def count(self, cmd):
        return sum(c == cmd for c, _, _ in self.calls)

    def targets(self):
        return [p for c, _, p in self.calls if c == 0x14]


class FollowTests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.leader = LeaderInput(self.clock.ns, clock=self.clock)
        self.link = FakeLink()
        self.session = FollowSession(
            self.link, self.leader, report=lambda _: None, clock=self.clock)

    def push(self, q=(.1, .2, .3, .4, .5, .6)):
        pos, status = messages(self.clock, q)
        self.leader.push('position', pos)
        self.leader.push('status', status)

    def start(self):
        self.push()
        self.session.tick()
        self.assertTrue(self.session.following)
        self.assertEqual(self.link.count(0x14), 1)
        self.assertEqual(self.link.count(0x13), 0)
        self.assertEqual(self.link.count(0x17), 0)

    def test_auto_follow_without_confirmation_and_exact_six_axis_payload(self):
        self.push()
        self.session.tick()
        self.assertEqual(self.link.targets(),
                         [struct.pack('<6f', .1, .2, .3, .4, .5, .6)])
        self.clock.now += .05
        self.push((.2, .3, .4, .5, .6, .7))
        self.session.tick()
        self.assertEqual(len(self.link.targets()), 2)
        self.assertFalse(self.session.closed)

    def test_target_rate_and_status_cadence_are_independent(self):
        self.start()
        status_queries = self.link.count(0x0d)
        self.clock.now += .05
        self.push((.2, .3, .4, .5, .6, .7))
        self.session.tick()
        self.assertEqual(self.link.count(0x0d), status_queries)
        self.assertEqual(len(self.link.targets()), 2)
        self.clock.now += 1.0
        self.push((.3, .4, .5, .6, .7, .8))
        self.session.tick()
        self.assertGreater(self.link.count(0x0d), status_queries)

    def test_unchanged_target_is_refreshed_for_keepalive(self):
        self.start()
        self.clock.now += .05
        self.session.tick()
        self.assertEqual(len(self.link.targets()), 1)
        self.clock.now += .04
        self.session.tick()
        self.assertEqual(len(self.link.targets()), 1)
        self.clock.now += .02
        self.session.tick()
        self.assertEqual(len(self.link.targets()), 2)
        self.assertFalse(self.session.closed)

    def test_cboard_feedback_loss_blocks_targets(self):
        # C board reports no fresh motor feedback: the host must not send targets.
        self.link.seen = 0x00
        self.push()
        self.session.tick()
        self.assertEqual(len(self.link.targets()), 0)
        self.assertFalse(self.session.closed)
        # Arm axes fresh again (gripper may stay stale): targets resume.
        self.link.seen = 0x3f
        self.clock.now += 1.0
        self.push()
        self.session.tick()
        self.assertEqual(len(self.link.targets()), 1)

    def test_follower_not_ready_then_ready_does_not_stop(self):
        self.push()
        self.link.g = (1, 1, 0, .5, 0.)
        self.session.tick()
        self.assertEqual(len(self.link.targets()), 1)
        self.setUp()
        self.push()
        self.link.g = (1, 0, 0, 1., 0.)
        self.session.tick()
        self.assertEqual(len(self.link.targets()), 0)
        self.assertFalse(self.session.closed)
        self.clock.now += 1.0
        self.push()
        self.link.g = (1, 1, 0, .5, 0.)
        self.session.tick()
        self.assertEqual(len(self.link.targets()), 1)

    def test_follow_allowed_when_only_six_arm_axes_are_enabled(self):
        self.push()
        self.link.g = (1, 1, 0, 1., 0.)
        self.link.home = (0, 0, 0)  # J6 gripper not enabled; arm axes still follow
        self.session.tick()
        self.assertEqual(len(self.link.targets()), 1)
        self.assertFalse(self.session.closed)

    def test_leader_loss_pauses_without_stop_and_new_target_resumes(self):
        self.start()
        self.clock.now += .05
        self.push()
        self.leader.fail('lost')
        self.session.tick()
        self.assertFalse(self.session.closed)
        self.assertFalse(self.session.following)
        self.assertEqual(self.link.count(0x15), 0)
        self.clock.now += .05
        self.push((.2, .3, .4, .5, .6, .7))
        self.session.tick()
        self.assertEqual(len(self.link.targets()), 2)
        self.assertTrue(self.session.following)

    def test_bad_leader_status_pauses_and_can_recover(self):
        self.start()
        self.clock.now += .05
        _, status = messages(self.clock)
        status.fault = True
        self.leader.push('status', status)
        self.session.tick()
        self.assertFalse(self.session.closed)
        self.assertEqual(self.link.count(0x15), 0)
        self.clock.now += .05
        self.push((.2, .3, .4, .5, .6, .7))
        self.session.tick()
        self.assertEqual(len(self.link.targets()), 2)

    def test_target_outside_reference_range_not_sent(self):
        self.push((3.2, .2, .3, .4, .5, .6))
        self.session.tick()
        self.assertEqual(len(self.link.targets()), 0)
        self.assertFalse(self.session.closed)

    def test_target_write_does_not_wait_for_ack(self):
        self.start()
        self.clock.now += .05
        self.push((.2, .3, .4, .5, .6, .7))
        self.session.tick()
        self.assertEqual(len(self.link.targets()), 2)
        self.assertFalse(self.session.closed)

    def test_status_timeout_is_tolerated_within_grace(self):
        self.start()
        self.clock.now += 1.0
        self.link.fail = 0x0d
        self.session.tick()
        self.assertFalse(self.session.closed)
        self.assertEqual(self.link.count(0x15), 0)
        self.link.fail = None
        self.clock.now += 1.0
        self.push()
        self.session.tick()
        self.assertFalse(self.session.closed)

    def test_unexpected_firmware_state_pauses_without_stop(self):
        self.push()
        self.link.state = 3
        self.session.tick()
        self.assertFalse(self.session.closed)
        self.assertEqual(self.link.count(0x14), 0)

    def test_quit_sends_stop_after_target(self):
        self.start()
        self.session.tick('quit')
        self.assertTrue(self.session.closed)
        self.assertEqual(self.link.count(0x15), 1)

    def test_gripper_and_payload_commands_work_during_follow(self):
        self.start()
        self.clock.now += .05
        self.push((.2, .3, .4, .5, .6, .7))
        self.session.tick('open-confirm')
        self.assertEqual(self.link.operator_calls[-1], (0x11, b'\x01'))
        self.assertFalse(self.session.closed)
        self.clock.now += .05
        self.push((.3, .4, .5, .6, .7, .8))
        self.session.tick('grip-confirm -0.317103')
        self.assertEqual(self.link.operator_calls[-1],
                         (0x11, b'\x03' + struct.pack('<f', -.317103)))
        self.assertFalse(self.session.closed)

    def test_payload_command_and_attached_follow_are_allowed(self):
        self.start()
        self.clock.now += .05
        self.link.g = (1, 1, 1, 1., .5)
        self.link.grip = (3, 3, 0)
        self.push((.2, .3, .4, .5, .6, .7))
        self.session.tick('payload-on-confirm')
        self.assertEqual(self.link.operator_calls[-1], (0x0c, b'\x01'))
        self.assertFalse(self.session.closed)
        self.clock.now += .2
        self.push((.3, .4, .5, .6, .7, .8))
        self.session.tick()
        self.assertEqual(len(self.link.targets()), 3)

    def test_operator_command_rejected_does_not_stop_arm_follow(self):
        self.start()
        self.clock.now += .05
        self.push((.2, .3, .4, .5, .6, .7))

        def reject(cmd):
            if cmd == 0x11:
                raise CommandRejected(cmd, 2)

        self.link.on_request = reject
        self.session.tick('close-confirm')
        self.assertFalse(self.session.closed)
        self.assertEqual(self.link.count(0x15), 0)

    def test_link_exposes_matched_nack(self):
        responses = iter((frame(0x83, 0, b'\x17\x04'), frame(0x83, 1, b'\x17\x02')))
        link = Link(NS(write=lambda _: None, read=lambda _: next(responses)))
        with self.assertRaises(CommandRejected) as ctx:
            link.request(0x17)
        self.assertEqual((ctx.exception.command, ctx.exception.code), (0x17, 2))


if __name__ == '__main__':
    unittest.main()
