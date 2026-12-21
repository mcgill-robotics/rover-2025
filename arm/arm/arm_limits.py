import os
import xml.etree.ElementTree as ET
from ament_index_python.packages import get_package_share_directory

URDF_JOINTS = [
    "joint_waist",
    "joint_shoulder",
    "joint_elbow",
    "joint_wrist_pitch",
    "joint_wrist_roll",
    "joint_end_effector",
]


def load_joint_limits(urdf_path: str | None = None) -> tuple[list[float], list[float]]:
    """Reads the lower and upper limit (radians) of each joint from the URDF."""
    if urdf_path is None:
        urdf_path = os.path.join(get_package_share_directory("arm"), "model", "MR_arm.urdf")

    root = ET.parse(urdf_path).getroot()
    limits = {}
    for joint in root.iter("joint"):
        limit = joint.find("limit")
        if limit is not None:
            limits[joint.get("name")] = (float(limit.get("lower")), float(limit.get("upper")))

    lower = [limits[name][0] for name in URDF_JOINTS]
    upper = [limits[name][1] for name in URDF_JOINTS]
    return lower, upper


joint_lower_limits, joint_upper_limits = load_joint_limits()
