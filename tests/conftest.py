import os

import pytest

PARENTS = {'ur': 'tool0', 'lbr': 'lbr_link_ee', 'flexiv': 'flange', 'fr3': 'fr3_link8'}


@pytest.fixture(params=PARENTS)
def robot(request):
    return request.param


@pytest.fixture
def parent(robot):
    return PARENTS[robot]


@pytest.fixture(params=['kwr75b_hand_d405'] + (
    ['plate_kwr75b_robotiq_xense_d405'] if os.getenv('FR3_ASSEMBLY_PACKAGE') == 'rlcl_workcell' else []
))
def wrist_assembly(request):
    return request.param
