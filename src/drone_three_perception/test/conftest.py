import os, sys
import pytest, yaml
HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.abspath(os.path.join(HERE, '..'))
ROOT = os.path.abspath(os.path.join(PKG, '..', '..'))
sys.path.insert(0, PKG)
CONFIG = os.environ.get('DRONE_THREE_CONFIG_DIR') or os.path.join(ROOT, 'config')

def load(n):
    return yaml.safe_load(open(os.path.join(CONFIG, n)))
