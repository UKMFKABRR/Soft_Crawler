from xml.etree import ElementTree as ET

import pytest

from hdu_crawler_sim.scene import make_world


def test_robot_topology_and_size():
    root = ET.fromstring(make_world())
    robot = root.find("./world/model[@name='hdu_crawler']")
    assert len(robot.findall("joint[@type='prismatic']")) == 3
    assert len(robot.findall("joint[@type='revolute']")) == 3
    assert len(robot.findall("link/collision[@name='pad']")) == 4
    links = {link.get('name'): link for link in robot.findall('link')}
    for name in ('c3', 'c2', 'c1'):
        for side in ('left', 'right'):
            for i in range(13):
                assert links[name].find(f"visual[@name='{side}_fold_{i}']") is not None
    x = [float(links[name].findtext('pose').split()[0]) for name in ('c3', 'c2', 'c1', 'c0')]
    assert x == pytest.approx([-0.075, -0.025, 0.025, 0.075])
    assert x[-1] - x[0] + 0.123 + 0.0527 == pytest.approx(0.3257)
    assert all(j.findtext(k) in links for j in robot.findall('joint') for k in ('parent', 'child'))
    assert not root.findall('.//uri')


def test_course_and_sensors():
    world = ET.fromstring(make_world(course='rubble', camera=True, overview=True, gait='left'))
    assert len(world.findall(".//sensor[@type='camera']")) == 2
    assert len(world.findall(".//sensor[@type='ray']")) == 1
    assert len(world.findall(".//sensor[@type='imu']")) == 1
    assert world.find(".//collision[@name='block0']") is not None
    assert float(world.findtext(".//plugin[@name='pneumatics']/turn")) > 0
    assert not ET.fromstring(make_world(sensors=False)).findall('.//sensor')


@pytest.mark.parametrize('options', [
    {'period': 0}, {'pressure_kpa': 26}, {'grip_kpa': -1}, {'cycles': -1},
    {'period': float('nan')}, {'camera': True, 'sensors': False}])
def test_invalid_parameters(options):
    with pytest.raises(ValueError):
        make_world(**options)
