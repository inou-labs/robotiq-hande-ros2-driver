import pytest

from hande_driver import registers as reg


def test_the_ends_of_force_and_speed():
    assert (reg.force_count(20.0), reg.force_count(185.0)) == (0, 255)
    assert (reg.speed_count(20.0), reg.speed_count(150.0)) == (0, 255)


@pytest.mark.parametrize("count_of,value_of,least,most", [
    (reg.force_count, reg.force_of, 20.0, 185.0), (reg.speed_count, reg.speed_of, 20.0, 150.0)])
def test_a_ceiling_is_never_rounded_up(count_of, value_of, least, most):
    for i in range(1001):
        asked = least + (most - least) * i / 1000
        assert value_of(count_of(asked)) <= asked + 1e-6
    for count in range(256):
        assert count_of(value_of(count)) == count
