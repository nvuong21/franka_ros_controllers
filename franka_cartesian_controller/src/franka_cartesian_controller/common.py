"""common parameters in both C++ and Python side
NOTE: should be better if this parameters can be accessed from both C++ and Python
"""
import os
import yaml
import rospkg

IDENTITY_QUATERNION = (1.0, 0, 0, 0)
BASE_POSITION = (0.0, 0.0, 0.0)
BASE_QUATERNION = IDENTITY_QUATERNION
ZERO_WRENCH = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)

# ---- robot configuration
CARTESIAN_VELOCITY_LIMIT = (1.7, 1.7, 1.7, 2.5, 2.5, 2.5)

# ---- default motion primitive parameters
TASK_FRAME_POS_DEFAULT = BASE_POSITION
TASK_FRAME_QUAT_DEFAULT = BASE_QUATERNION
# move to pose (as from motion_primitives.h)
POSE_LINEAR_SPEED = 0.1  # m/s
POSE_ROTATION_SPEED = 0.5  # rad/s
POSE_MAX_DURATION = 5.0  # s
# move to contact
CONTACT_MAX_DURATION = 2.0  # s
# insertion
INSERT_MAX_DURATION = 2.0  # s

# ---- controller params
r = rospkg.RosPack()
package_path = r.get_path("franka_cartesian_controller")
config_file = os.path.join(package_path, "config/controller.yaml")
with open(config_file, "r") as f:
    motion_generator_config = yaml.load(f, Loader=yaml.FullLoader)

gain = motion_generator_config["motion_generator"]["gain"]

OSC_CONTROLLER_STIFFNESS = gain["stiffness"]
OSC_CONTROLLER_DAMPING_RATIO = gain["damping_ratio"]
