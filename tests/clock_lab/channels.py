"""Column order at the boundary between source_clock and simulated ROS."""

SIDES = ("left", "right")
ARMS = tuple(f"{side}_arm_joint{j}" for side in SIDES for j in range(1, 7))
JAWS = tuple(f"{side}_arm_gripper" for side in SIDES)
CONTROLLER = ARMS + JAWS
SOURCE = tuple(
    name for side in SIDES for name in CONTROLLER if name.startswith(side + "_")
)
ORDER = tuple(SOURCE.index(name) for name in CONTROLLER)
MOCK_NAMES = ["mock_" + name for name in CONTROLLER]


def controller_columns(row):
    if len(row) != len(SOURCE):
        raise ValueError("Expected 14 feedback values")
    return tuple(row[idx] for idx in ORDER)


MOCK_MASTERS = ["mock_master_" + name for name in ARMS]
