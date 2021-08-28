import json
import collections
from dataclasses import dataclass
from datetime import date, datetime
import rospy
from franka_joint_position_controller.msg import FrankaSimpleState


class DataCollector:
    def __init__(self) -> None:
        rospy.init_node("collect")
        self.data = dict(t=[], q=[], qd=[], dq=[], dqd=[], tau=[], taud=[])
        self.sub = rospy.Subscriber(
            "/calibration_controller/state",
            FrankaSimpleState,
            self.callback,
        )

    def callback(self, msg):

        self.data["t"].append(msg.stamp)
        self.data["q"].append(msg.q)
        # self.data["dq"].append(msg.dq)
        self.data["qd"].append(msg.qd)
        # self.data["dqd"].append(msg.dqd)
        # self.data["tau"].append(msg.tau)
        self.data["taud"].append(msg.tau_d)

    def save(self):
        now = datetime.now().strftime("-%d-%m-%H-%M")
        file_name = "calibration_data" + now
        with open(file_name, "w") as f:
            json.dump(self.data, f)


if __name__ == "__main__":
    collector = DataCollector()
    input("Press enter to stop")
    collector.save()
