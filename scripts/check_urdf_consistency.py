"""Validate OpenHumanoid v1's actuator contract without loading a simulator."""

from pathlib import Path
from xml.etree import ElementTree as ET

from utils.joint_defs import JOINT_NAMES


def validate(root: ET.Element) -> None:
    joints = root.findall("joint")
    links = root.findall("link")
    actuated = {j.attrib["name"] for j in joints if j.attrib["type"] == "revolute"}
    fixed_count = sum(j.attrib["type"] == "fixed" for j in joints)
    if len(joints) != 36 or len(links) != 37:
        raise ValueError("Expected 36 total joints and 37 links")
    if len(JOINT_NAMES) != 30 or len(actuated) != 30:
        raise ValueError("Expected 30 distinct actuated joints")
    if fixed_count != 6 or len(joints) != len(actuated) + fixed_count:
        raise ValueError("Expected six fixed connections")
    if actuated != set(JOINT_NAMES):
        raise ValueError("URDF actuator names differ from joint definitions")


if __name__ == "__main__":
    urdf = Path(__file__).resolve().parents[1] / "design" / "open_humanoid_v1.urdf"
    validate(ET.parse(urdf).getroot())
    print("URDF consistency passed: 30 actuated joints, 6 fixed joints, 37 links")
