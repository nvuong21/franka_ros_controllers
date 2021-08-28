"""process calibration .bag file
"""

import numpy as np
from datetime import time
import yaml
import json
from rich import print
from rosbag.bag import Bag, ROSBagEncryptException
import matplotlib.pyplot as plt

def process_bag(file_path):
    bag = Bag(file_path, "r")
    info_dict = yaml.load(bag._get_yaml_info())
    print(info_dict)

    msg_list = []
    time_list = []
    q = []
    qd = []
    tau=[]
    for topic, msg, t in bag.read_messages():
        msg_list.append(msg)
        time_list.append(msg.stamp)
        q.append(msg.q)
        qd.append(msg.qd)
        tau.append(msg.tau_d)
    time_list = [i - time_list[0] for i in time_list]
    dt = []
    for i in range(len(time_list) - 1):
        dt.append(time_list[i + 1] - time_list[i])
    print(np.argmax(dt), np.argmin(dt))
    print(np.max(dt), np.min(dt))
    # print(np.array(dt).sort()[-10:])
    largest_ids = np.array(dt).argsort()[-100:]
    print(largest_ids)
    print(np.array(dt)[largest_ids])
    # plt.plot(time_list, q)
    # plt.plot(time_list, qd)
    # plt.plot(time_list, tau)
    # plt.legend(["q", "qd"])
    # plt.show()

def process_json(file_path):
    with open(file_path, "r") as f:
        data = json.load(f)
    t = data["t"]
    t = [i - t[0] for i in t]
    dt = []
    for i in range(len(t) - 1):
        dt.append(t[i + 1] - t[i])
    print(np.argmax(dt), np.argmin(dt))
    print(np.max(dt), np.min(dt))
    print(t[-1] -t[0])
    print(len(t))

if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser()
    parser.add_argument(
        "-p", "--path", required=True, help="path to the bag files"
    )
    args = parser.parse_args()
    process_bag(args.path)
