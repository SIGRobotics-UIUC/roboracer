"""Validate the complete provisional hardware geometry and converter bounds."""
import math


def validate_profile(config):
    p = config['/**']['ros__parameters']
    driver = config['vesc_driver']['ros__parameters']
    numeric = ('wheelbase', 'max_steering_angle', 'speed_limit', 'joy_timeout',
               'command_timeout', 'vehicle_half_width')
    if p['use_sim_time'] or any(not math.isfinite(p[k]) or p[k] <= 0 for k in numeric):
        raise ValueError('hardware requires wall time and finite positive limits')
    if (driver.get('speed_only') is not True or
            not math.isfinite(driver.get('command_timeout', 0.0)) or driver.get('command_timeout', 0.0) <= 0):
        raise ValueError('hardware requires speed_only and a positive VESC command_timeout')
    for key in ('speed_to_erpm_gain', 'steering_angle_to_servo_gain'):
        if not math.isfinite(p[key]) or p[key] == 0:
            raise ValueError('conversion gains must be finite and nonzero')
    for sign in (-1, 1):
        servo = p['steering_angle_to_servo_offset'] + sign*p['max_steering_angle']*p['steering_angle_to_servo_gain']
        erpm = p['speed_to_erpm_offset'] + sign*p['speed_limit']*p['speed_to_erpm_gain']
        if not driver['servo_min'] <= servo <= driver['servo_max']:
            raise ValueError('steering exceeds calibrated servo range')
        if not driver['speed_min'] <= erpm <= driver['speed_max']:
            raise ValueError('speed exceeds calibrated ERPM range')
    if not all(math.isfinite(p[k]) for k in ('laser_x', 'laser_y', 'laser_z', 'laser_roll', 'laser_pitch', 'laser_yaw')):
        raise ValueError('invalid laser mount')
