"""Launch construction only: never starts hardware executables."""
import importlib.util
import json
from pathlib import Path
from launch import LaunchContext
from physical_car.plan import digest

ROOT = Path(__file__).resolve().parents[1]


def construct(monkeypatch, tmp_path, mode, localizer='cartographer', avoid=False):
    spec = importlib.util.spec_from_file_location('physical_launch', ROOT/'launch/physical.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    profile = str(ROOT/'config/reference.yaml')
    monkeypatch.setenv('TRACKS_DIR', str(tmp_path))
    d = tmp_path/'test'
    if mode == 'race':
        d.mkdir(exist_ok=True)
        for file in ('raceline.csv', 'map.yaml'):
            (d/file).write_text('fixture')
        if localizer == 'cartographer':
            (d/'map.pbstream').write_bytes(b'fixture')
        (d/'physical_plan.json').write_text(json.dumps({
            'raceline_sha256': digest(d/'raceline.csv'), 'profile_sha256': digest(profile)}))
    context = LaunchContext()
    context.launch_configurations.update(mode=mode, localizer=localizer, profile=profile,
                                          avoid=str(avoid).lower(), track='test')
    calls = []
    original = module.Node
    def record(**kwargs):
        calls.append(kwargs)
        return original(**kwargs)
    monkeypatch.setattr(module, 'Node', record)
    module.nodes(context)
    return calls


def test_mapping_has_no_simulator_controller_or_origin(monkeypatch, tmp_path):
    calls = construct(monkeypatch, tmp_path, 'mapping')
    assert not any(c['package'] == 'autodrive_bridge' for c in calls)
    assert not any(c['executable'] in ('pure_pursuit_node', 'map_origin', 'localization_gate') for c in calls)
    assert sum(c['executable'] == 'vesc_to_odom_node' for c in calls) == 1
    assert sum(c['executable'] == 'command_gate' for c in calls) == 1
    assert all(c['parameters'][-1] == {'use_sim_time': False} for c in calls)


def test_mcl_needs_no_pbstream_and_avoidance_uses_gated_pose(monkeypatch, tmp_path):
    calls = construct(monkeypatch, tmp_path, 'race', 'mcl', True)
    assert not (tmp_path/'test/map.pbstream').exists()
    assert sum(c['executable'] == 'mcl_node' for c in calls) == 1
    assert not any(c['package'] == 'cartographer_ros' for c in calls)
    for c in calls:
        if c['executable'] in ('pure_pursuit_node', 'obstacle_spliner_node'):
            assert c['parameters'][1]['pose_topic'] == '/localized_pose'
    assert sum(c['executable'] == 'pure_pursuit_node' for c in calls) == 1


def test_vesc_wiring_uses_only_authorized_ackermann_input(monkeypatch, tmp_path):
    calls = construct(monkeypatch, tmp_path, 'bringup')
    converter = next(c for c in calls if c['executable'] == 'ackermann_to_vesc_node')
    driver = next(c for c in calls if c['executable'] == 'vesc_driver_node')
    assert ('ackermann_cmd', '/ackermann_cmd') in converter['remappings']
    for topic in ('commands/motor/speed', 'commands/servo/position'):
        assert (topic, '/'+topic) in converter['remappings']
        assert (topic, '/'+topic) in driver['remappings']
