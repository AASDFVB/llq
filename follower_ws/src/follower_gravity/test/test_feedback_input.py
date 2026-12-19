from types import SimpleNamespace as NS
import pytest
from follower_gravity.observer import extract
from follower_gravity.observer import Observer
from unittest.mock import Mock


def sample():
    return NS(name=[f'J{i}' for i in range(7)], position=[0.] * 7,
              header=NS(stamp=NS(sec=10, nanosec=0)))


def test_reorders_and_ignores_unmodeled_j6():
    m = sample()
    m.name.reverse()
    m.position = list(range(7))
    q, stamp = extract(m, 10_100_000_000, .5)
    assert q == [6, 5, 4, 3, 2, 1]
    assert stamp == 10_000_000_000


@pytest.mark.parametrize('now', [9_999_999_999, 10_600_000_000])
def test_stale_or_future(now):
    with pytest.raises(ValueError):
        extract(sample(), now, .5)


@pytest.mark.parametrize('change', ['missing', 'duplicate', 'nan', 'length', 'zero_stamp'])
def test_invalid_feedback(change):
    m = sample()
    if change == 'missing': m.name[0] = 'unknown'
    if change == 'duplicate': m.name[0] = m.name[1]
    if change == 'nan': m.position[0] = float('nan')
    if change == 'length': m.position.pop()
    if change == 'zero_stamp': m.header.stamp.sec = 0
    with pytest.raises((ValueError, IndexError)):
        extract(m, 10_100_000_000, .5)


def test_invalid_sample_publishes_no_torque():
    fake = NS(timeout=.5, latest=sample(), status=Mock(),
              get_clock=lambda: NS(now=lambda: NS(nanoseconds=11_000_000_000)),
              joint_pub=Mock(), motor_pub=Mock())
    Observer.receive(fake, sample())
    assert fake.latest is None
    assert fake.status.call_args.args[0] is False
    fake.joint_pub.publish.assert_not_called()
    fake.motor_pub.publish.assert_not_called()


def test_watchdog_clears_stale_authority():
    fake = NS(latest=sample(), last_receive=0., timeout=.5,
              last_stamp=10_000_000_000, status=Mock())
    Observer.watchdog(fake)
    assert fake.latest is None
    assert fake.status.call_args.args[0] is False
