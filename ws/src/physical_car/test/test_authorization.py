import math
import pytest
from physical_car.authorization import Authorization


def joy(g, buttons=(5,), t=1, axes=(0, -1, 0, 1)):
    b = [0]*8
    for i in buttons:
        b[i] = 1
    g.joystick(axes, b, t)


def test_startup_shutdown_and_repeated_watchdog():
    g = Authorization()
    assert g.output(1) == (0, 0)
    joy(g)
    g.autonomous(1, 1, 1)
    assert g.output(1) == (0.5, 0.21)
    assert g.output(1.21) == g.output(2) == (0, 0)
    g.stop()
    assert g.output(1) == (0, 0)


@pytest.mark.parametrize('buttons', [(), (0,), (5, 0), (4, 5), (4, 1)])
def test_release_unrelated_simultaneous_stop(buttons):
    g = Authorization()
    g.autonomous(0.4, 0.1, 1)
    joy(g)
    assert g.output(1)[0] > 0
    joy(g, buttons)
    assert g.output(1) == (0, 0)


def test_manual_overrides_autonomy_reverse_and_loss():
    g = Authorization()
    g.autonomous(0.5, 0.21, 1)
    joy(g, (4,), axes=(0, 1, 0, -1))
    assert g.output(1) == (-0.5, -0.21)
    assert g.output(1.21) == (0, 0)


def test_stale_autonomy_with_fresh_joystick():
    g = Authorization()
    g.autonomous(0.5, 0.1, 1)
    joy(g, t=1.3)
    assert g.output(1.3) == (0, 0)


@pytest.mark.parametrize('speed,steer', [(math.nan, 0), (0, math.inf), (-0.1, 0)])
def test_invalid_autonomy(speed, steer):
    g = Authorization()
    joy(g)
    g.autonomous(speed, steer, 1)
    assert g.output(1) == (0, 0)


@pytest.mark.parametrize('axes,buttons', [([], [0]*6), ([math.nan]*4, [0]*6), ([0]*4, [2]*6), ([2]*4, [0]*6)])
def test_invalid_joystick(axes, buttons):
    g = Authorization()
    joy(g, (4,))
    g.joystick(axes, buttons, 1)
    assert g.output(1) == (0, 0)
