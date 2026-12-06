"""Physical planner entry: explicit measured dynamics, optimized mapping poses, unchanged exit codes."""
import argparse
import configparser
import hashlib
import json
import os
import sys
import yaml
from ament_index_python.packages import get_package_share_directory
from perception.tracks import track_dir


def digest(path):
    with open(path, 'rb') as f:
        return hashlib.sha256(f.read()).hexdigest()


def validate_config(config, profile):
    cfg = configparser.ConfigParser()
    if not cfg.read(config) or not cfg.getboolean('PHYSICAL', 'measurement_reviewed', fallback=False):
        raise ValueError('Dynamics INI needs [PHYSICAL] measurement_reviewed=true; measure mass, tires, grip, braking and dimensions first')
    body = json.loads(cfg['GENERAL_OPTIONS']['veh_params'])
    if abs(body['width'] - 2*profile['vehicle_half_width']) > 1e-6:
        raise ValueError('planner body width must match avoidance envelope')
    vehicle = json.loads(cfg['OPTIMIZATION_OPTIONS']['vehicle_params_mintime'])
    if abs(vehicle['wheelbase_front'] + vehicle['wheelbase_rear'] - profile['wheelbase']) > 1e-6:
        raise ValueError('planner wheelbase must match hardware profile')
    if abs(vehicle['delta_max'] - profile['max_steering_angle']) > 1e-6:
        raise ValueError('planner steering limit must match hardware profile')


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('track')
    ap.add_argument('--config', required=True, help='Explicit physically reviewed TUM dynamics INI')
    ap.add_argument('--profile', default=os.path.join(get_package_share_directory('physical_car'), 'config', 'reference.yaml'))
    args = ap.parse_args()
    with open(args.profile) as f:
        profile = yaml.safe_load(f)['/**']['ros__parameters']
    try:
        validate_config(args.config, profile)
        d = track_dir(args.track)
        trajectory = os.path.join(d, 'trajectory.csv')
        if not os.path.isfile(trajectory):
            raise ValueError('Missing trajectory.csv: save with our Cartographer /trajectory_query exporter; reference map-only saves are insufficient. Do not convert unverified waypoints.')
        import numpy as np
        data = np.loadtxt(trajectory, delimiter=',')
        if data.ndim != 2 or data.shape[1] != 4 or len(data) < 6 or not np.isfinite(data).all():
            raise ValueError('trajectory.csv must contain finite optimized t,x,y,yaw poses')
        from planning.build_raceline import main as build
        code = 0
        try:
            build([args.track, '--tracks-dir', os.path.dirname(d), '--config', args.config])
        except SystemExit as exc:
            code = exc.code
            if code != 2:
                raise
        receipt = {'raceline_sha256': digest(os.path.join(d, 'raceline.csv')),
                   'profile_sha256': digest(args.profile), 'dynamics_sha256': digest(args.config),
                   'wheelbase': profile['wheelbase'], 'steering': profile['max_steering_angle'],
                   'calibration': 'operator-reviewed; not physically verified by this implementation'}
        with open(os.path.join(d, 'physical_plan.json'), 'w') as f:
            json.dump(receipt, f, indent=2)
        sys.exit(code)
    except (ValueError, OSError) as exc:
        sys.exit(f'physical planner: {exc}')
