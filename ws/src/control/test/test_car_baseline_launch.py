"""car_baseline.launch.py: frozen values name real race.launch.py arguments and the open ones keep their defaults."""
import importlib.util
import os

import pytest

try:
    from launch.actions import DeclareLaunchArgument
except ImportError:   # the host has no ROS launch (control/launch is not a package): the image runs this
    pytest.skip('launch not available', allow_module_level=True)

LAUNCH = os.path.join(os.path.dirname(__file__), '..', 'launch')


def load(name):
    spec = importlib.util.spec_from_file_location(name.replace('.', '_'), os.path.join(LAUNCH, name))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture(scope='module')
def baseline():
    return load('car_baseline.launch.py')


def declared(module):
    return {a.name: a for a in module.generate_launch_description().entities
            if isinstance(a, DeclareLaunchArgument)}


def test_every_argument_exists_in_race_launch(baseline):
    race = declared(load('race.launch.py'))
    for name in [*baseline.FROZEN, *baseline.OPEN]:
        assert name in race, name


def test_the_baseline_is_mcl_pure_pursuit_without_avoidance(baseline):
    assert baseline.FROZEN['localizer'] == 'mcl'
    assert baseline.FROZEN['controller'] == 'pure_pursuit'
    assert baseline.FROZEN['avoid'] == 'false' and baseline.FROZEN['segments'] == 'false'
    assert baseline.FROZEN['slip_monitor'] == 'false'


def test_only_the_track_speed_and_clock_are_open(baseline):
    assert set(baseline.OPEN) == {'track', 'speed_scale', 'max_speed', 'particles', 'use_sim_time'}
    assert not set(baseline.OPEN) & set(baseline.FROZEN)
    args = declared(baseline)
    assert set(args) == set(baseline.OPEN)
    assert args['use_sim_time'].default_value[0].text == 'false'   # the car: wall clock; the sim passes true
    assert args['speed_scale'].default_value[0].text == '0.5'
