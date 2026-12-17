import pytest

PARENTS = {'ur': 'tool0', 'lbr': 'lbr_link_ee', 'flexiv': 'flange', 'fr3': 'fr3_link8'}


@pytest.fixture(params=PARENTS)
def robot(request):
    return request.param


@pytest.fixture
def parent(robot):
    return PARENTS[robot]
