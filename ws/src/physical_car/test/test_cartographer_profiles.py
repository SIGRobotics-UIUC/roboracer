"""Config-load smoke tests only: localhost domain 70, no drivers or sensor publishers."""
import os
from pathlib import Path
import signal
import subprocess
import time
import pytest
from ament_index_python.packages import get_package_prefix, PackageNotFoundError


@pytest.mark.parametrize('config', ['mapping.lua', 'localization.lua'])
def test_cartographer_profile_loads(config, tmp_path):
    try:
        binary = Path(get_package_prefix('cartographer_ros'))/'lib/cartographer_ros/cartographer_node'
    except PackageNotFoundError:
        pytest.skip('Cartographer executable not installed')
    directory = Path(__file__).resolve().parents[1]/'config'
    log = tmp_path/'cartographer.log'
    with log.open('w') as output:
        process = subprocess.Popen([str(binary), '-configuration_directory', str(directory),
                                    '-configuration_basename', config], stdout=output, stderr=subprocess.STDOUT,
                                   env=dict(os.environ, ROS_DOMAIN_ID='70', ROS_LOCALHOST_ONLY='1'))
        try:
            time.sleep(2)
            assert process.poll() is None, log.read_text()
            process.send_signal(signal.SIGINT)
            assert process.wait(timeout=10) == 0, log.read_text()
        finally:
            if process.poll() is None:
                process.kill()
                process.wait()
