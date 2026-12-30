import os
import shutil
import sys

import pytest
import yaml

PKG = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
sys.path.insert(0, PKG)

from drone_three_description.urdf_tools import Urdf, xacro_to_urdf  # noqa: E402

XACRO = os.path.join(PKG, 'urdf', 'drone_three.urdf.xacro')
CONFIG = os.environ.get('DRONE_THREE_CONFIG_DIR') or os.path.abspath(os.path.join(PKG, '..', '..', 'config'))


@pytest.fixture(scope='session')
def cfg():
    with open(os.path.join(CONFIG, 'drone_three.yaml')) as f:
        return yaml.safe_load(f)


@pytest.fixture(scope='session')
def ext():
    with open(os.path.join(CONFIG, 'camera_extrinsics.yaml')) as f:
        return yaml.safe_load(f)


@pytest.fixture(scope='session')
def urdf_text():
    return xacro_to_urdf(XACRO, CONFIG)


@pytest.fixture(scope='session')
def urdf(urdf_text):
    return Urdf(urdf_text)


@pytest.fixture
def modified_config(tmp_path):
    """Copy of the config dir that a test may edit; returns its path."""
    dst = tmp_path / 'config'
    shutil.copytree(CONFIG, dst)
    return str(dst)
