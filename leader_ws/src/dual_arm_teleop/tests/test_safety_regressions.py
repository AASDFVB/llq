from dataclasses import replace
import pytest
from test_core import ready, leader, Clock
from test_link import Transport
from dual_arm_teleop.link import SerialFollowerLink, LinkError
from dual_arm_teleop.protocol import CMD_ENABLE, RSP_ACK, build_frame


def test_dm_enabled_error_code_one_is_healthy():
    core, clock = ready()
    clock.advance()
    assert core.accept_leader(replace(leader(clock, stamp=2), error=(1,) * 7))
    assert core.healthy()


def test_ack_at_deadline_is_not_accepted_as_success():
    clock, io = Clock(), Transport()
    link = SerialFollowerLink(clock=clock, transport=io)
    seq, cmd = link.command(CMD_ENABLE, b'\x7f')
    clock.advance(.5)
    io.rx.extend(build_frame(RSP_ACK, seq, bytes((cmd, 0))))
    with pytest.raises(LinkError, match='timeout'):
        link.poll()
    assert not link.completed
