"""Move the robot to initial position before running the calibration_controller.launch
"""
import rospy
import numpy as np
from std_msgs.msg import Float64MultiArray

INIT_POS = np.array(
    [
        -1.11187006,
        0.27866461,
        -1.51729951,
        -2.01865206,
        -2.44907783,
        3.03067172,
        -0.36656654,
    ]
)


if __name__ == "__main__":
    rospy.init_node("pre_calibrate")
    pub = rospy.Publisher(
        "/joint_position_controller/command", Float64MultiArray, queue_size=1
    )
    rospy.sleep(1)
    cmd = Float64MultiArray()
    cmd.data = INIT_POS
    pub.publish(cmd)
