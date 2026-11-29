import sys
import os
from pathlib import Path
import pytest

PACKAGE = Path(__file__).resolve().parents[1]
ROOT = PACKAGE.parents[1]
sys.path.insert(0, str(PACKAGE))
sys.path.insert(0,str(ROOT/'tools/debug_control_plane_baseline'))
sys.path.insert(0,str(PACKAGE/'test'))
os.environ['PYTHONPATH']=str(PACKAGE/'test')+os.pathsep+os.environ.get('PYTHONPATH','')


@pytest.fixture
def root():
    return ROOT


@pytest.fixture
def registry(root):
    from washbot_debug_tests.registry import Registry
    return Registry.load(root)


@pytest.fixture
def planner(registry):
    from washbot_debug_tests.planner import Planner
    return Planner(registry)


def pytest_addoption(parser):
    parser.addoption('--field-integrity', action='store_true',
                     help='Run exact authorized field integrity; cloud freeze is independently reported')


def pytest_configure(config):
    config.addinivalue_line('markers','cloud_freeze: original algorithm bytes without reviewed field deltas')


def pytest_collection_modifyitems(config, items):
    if config.getoption('--field-integrity'):
        for item in items:
            if 'cloud_freeze' in item.keywords:
                item.add_marker(pytest.mark.skip(reason='FIELD_EXACT verifies the unchanged freeze plus exact reviewed field deltas; strict cloud-byte equality is outside this run'))
