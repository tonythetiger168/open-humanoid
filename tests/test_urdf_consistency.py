from pathlib import Path
from xml.etree import ElementTree as ET

import pytest

from scripts.check_urdf_consistency import validate

URDF = Path(__file__).resolve().parents[1] / "design" / "open_humanoid_v1.urdf"


@pytest.fixture
def robot():
    return ET.parse(URDF).getroot()


def test_declared_robot_matches_actuator_contract(robot):
    validate(robot)


def test_fixed_joint_is_not_an_actuator(robot):
    fixed = next(j for j in robot.findall("joint") if j.attrib["type"] == "fixed")
    fixed.attrib["type"] = "revolute"
    with pytest.raises(ValueError, match="30 distinct actuated joints"):
        validate(robot)


def test_actuator_rename_fails_even_when_counts_match(robot):
    revolute = next(j for j in robot.findall("joint") if j.attrib["type"] == "revolute")
    revolute.attrib["name"] = "unexpected_actuator_name"
    with pytest.raises(ValueError, match="names differ"):
        validate(robot)


def test_missing_link_fails(robot):
    robot.remove(robot.findall("link")[0])
    with pytest.raises(ValueError, match="37 links"):
        validate(robot)


def test_absent_fixed_joint_fails_even_when_counts_match(robot):
    fixed = next(j for j in robot.findall("joint") if j.attrib["type"] == "fixed")
    fixed.attrib["type"] = "floating"
    with pytest.raises(ValueError, match="six fixed connections"):
        validate(robot)
