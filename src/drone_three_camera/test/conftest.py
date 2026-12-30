import os
import sys

import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.abspath(os.path.join(HERE, '..'))
sys.path.insert(0, PKG)
sys.path.insert(0, os.path.join(PKG, 'launch'))
CONFIG = os.environ.get('DRONE_THREE_CONFIG_DIR') or os.path.abspath(os.path.join(PKG, '..', '..', 'config'))


def load(name):
    with open(os.path.join(CONFIG, name)) as f:
        return yaml.safe_load(f)


@pytest.fixture(scope='session')
def cams():
    return {c: load(c + '.yaml')[c] for c in ('front_camera', 'rear_camera')}


@pytest.fixture(scope='session')
def switches():
    return load('drone_three.yaml')['feature_switches']
