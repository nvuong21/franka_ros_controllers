import numpy as np

# from rich import print
import rospy
from collections import deque
from franka_cartesian_controller.msg import (
    OSCControllerState,
    EndEffectorStateStamped,
)
from franka_msgs.msg import FrankaState

import matplotlib.pyplot as plt
import matplotlib.animation as animation

# TODO states I want to monitor
#
# - topic: /motion_generator/controller_state/
#   - current/position, desired/position
#   - current/quaternion, desired/quaternion
#   - current/force, desired/force
#
# - topic: /motion_generator/eef_state_task
#   - state/position
#   - state/quaternion
#   - state/force
#
# - topic /franka_control/robot_state
#   - tau_J_d
# error plot

FIG_HEIGHT = 6.4
FIG_WIDTH = 5
DPI = 100

# source: https://stackoverflow.com/questions/17558096/animated-title-in-matplotlib
def _blit_draw(self, artists):
    # Handles blitted drawing, which renders only the artists given instead
    # of the entire figure.
    updated_ax = {a.axes for a in artists}
    # Enumerate artists to cache axes' backgrounds. We do not draw
    # artists yet to not cache foreground from plots with shared axes
    for ax in updated_ax:
        # If we haven't cached the background for the current view of this
        # axes object, do so now. This might not always be reliable, but
        # it's an attempt to automate the process.
        cur_view = ax._get_view()
        view, bg = self._blit_cache.get(ax, (object(), None))
        if cur_view != view:
            self._blit_cache[ax] = (
                # cur_view, ax.figure.canvas.copy_from_bbox(ax.bbox))
                # change here
                cur_view,
                ax.figure.canvas.copy_from_bbox(ax.figure.bbox),
            )
    # Make a separate pass to draw foreground.
    for a in artists:
        a.axes.draw_artist(a)
    # After rendering all the needed artists, blit each axes individually.
    for ax in updated_ax:
        # change here
        # ax.figure.canvas.blit(ax.bbox)
        ax.figure.canvas.blit(ax.figure.bbox)


# dirty patch
animation.Animation._blit_draw = _blit_draw


class Animation:
    # NOTE
    #       ydata is a list of collection.deque
    #       xdata is a collection.deque
    #       legend: for data
    #       lines_format example: ["b-", "r--"]
    def __init__(
        self,
        xdata,
        ydata,
        id=None,
        fig=None,
        nrows=1,
        ncols=1,
        sharex_col=False,
        ax_titles=None,
        legend=None,
        lines_format=None,
    ):
        if fig is not None:
            self.fig = fig
        else:
            assert id is not None
            self.fig = plt.figure(
                num=id,
                figsize=[FIG_HEIGHT, FIG_WIDTH],
                dpi=DPI,
                tight_layout=True,
            )
        if sharex_col:
            self.axes = self.fig.subplots(nrows, ncols, sharex="col")
        else:
            self.axes = self.fig.subplots(nrows, ncols)
        self.axes = self.axes.flatten(order="F")
        # dynamically change xlim and ylim (need above patch)
        if sharex_col:
            # TODO iterate over ncols
            self.axes[nrows - 1].xaxis.set_animated(True)
            self.axes[-1].xaxis.set_animated(True)
        for ax in self.axes:
            ax.yaxis.set_animated(True)
            if not sharex_col:
                ax.xaxis.set_animated(True)
        # title
        if ax_titles is not None:
            for i, ax in enumerate(self.axes):
                ax.set_title(ax_titles[i])
        # data
        self.ydata = ydata
        self.xdata = xdata
        # line
        self.lines = []
        for i, d in enumerate(self.ydata):
            for ax in self.axes:
                if lines_format is not None:
                    self.lines.append(ax.plot([], [], lines_format[i])[0])
                else:
                    self.lines.append(ax.plot([], [])[0])
        if legend is not None:
            self.axes[0].legend(legend)
        self.sharex_col = sharex_col
        self.nrows = nrows
        self.ncols = ncols

    def set_inactive(self):
        plt.close(self.fig)

    def move_fig(self, x, y):
        self.fig.canvas.manager.window.move(x, y)

    def create_animation(self):
        self.animation = animation.FuncAnimation(
            self.fig,
            self.update_animation,
            frames=None,
            interval=10,
            init_func=self.init_animation,
            blit=True,
        )

    # list artists to be updated
    def _get_artists(self):
        if self.sharex_col:
            # TODO iterate over ncols
            xaxis = [
                self.axes[self.nrows - 1].xaxis,
                self.axes[-1].xaxis,
            ]
        else:
            xaxis = [ax.xaxis for ax in self.axes]

        artists = []
        artists.extend(self.lines)
        artists.extend(xaxis)
        artists.extend([ax.yaxis for ax in self.axes])
        return artists

    def init_animation(self):
        self._first_update = True
        artists = []
        artists.extend(self._get_artists())
        return artists

    def update_animation(self, frame):
        self._update_fig()

        if self._first_update:
            self._first_update = False
        artists = []
        artists.extend(self._get_artists())
        return artists

    def _update_fig(self):
        ydata = [np.array(d) for d in self.ydata]
        xdata = np.array(self.xdata)
        length_list = [len(d) for d in ydata]
        length_list.append(len(xdata))
        length = np.min(length_list)
        num_data = ydata[0].shape[1]
        num_axes = len(self.axes)
        for i in range(num_data):
            for j in range(len(ydata)):
                y = ydata[j][:length, i]
                self.lines[i + num_axes * j].set_data(xdata[:length], y)
                # update lims
                ymax = np.max(y)
                ymin = np.min(y)
                if self._first_update:
                    self.axes[i].set_ylim(ymin-0.01, ymax+0.01)
                else:
                    ymin_cur, ymax_cur = self.axes[i].get_ylim()
                    if ymax < ymax_cur:
                        ymax = ymax_cur
                    if ymin > ymin_cur:
                        ymin = ymin_cur
                    self.axes[i].set_ylim(ymin, ymax)
        if self.sharex_col:
            self.axes[self.nrows - 1].set_xlim(xdata[0], xdata[-1])
            self.axes[-1].set_xlim(xdata[0], xdata[-1])
        else:
            for ax in self.axes:
                ax.set_xlim(xdata[0], xdata[-1])


class MotionGeneratorMonitor:
    # plot_window in seconds
    def __init__(self, plot_window=10, init_node=True) -> None:
        if init_node:
            rospy.init_node("monitor", log_level=rospy.DEBUG)
        self.plot_window = plot_window
        # TODO read publish rate from rospy parameters server
        motion_gen_publish_rate = 500
        deque_size = motion_gen_publish_rate * plot_window

        self.controller_state = dict(
            t=deque([], deque_size),
            p=deque([], deque_size),
            # q=deque([], deque_size),
            r=deque([], deque_size),  # r is euler angle (ypr) rep of q
            f=deque([], deque_size),
            pd=deque([], deque_size),
            # qd=deque([], deque_size),
            rd=deque([], deque_size),  # r is euler angle (ypr) rep of q
            pose=deque(
                [], deque_size
            ),  # vector composed of position and euler angles
            posed=deque([], deque_size),
            fd=deque([], deque_size),
            finternal=deque([], deque_size),
            er=deque([], deque_size),
        )

        self.eef_state_task = dict(
            t=deque([], deque_size),
            p=deque([], deque_size),
            # q=deque([], deque_size),
            r=deque([], deque_size),  # r is euler angle (ypr) rep of q
            pose=deque([], deque_size),
            f=deque([], deque_size),
        )
        # robot state
        self.robot_state = dict(
            t=deque([], deque_size),
            tau_J=deque([], deque_size),
            tau_Jd=deque([], deque_size),
        )
        # controller state
        controller_state_topic = "/motion_generator/controller_state"
        rospy.logdebug(
            f"Try to initialize subscriber to {controller_state_topic}"
        )
        self._controller_state_subscriber = rospy.Subscriber(
            controller_state_topic,
            OSCControllerState,
            self._controller_state_callback,
            queue_size=1,
        )

        # wait for state publisher to up
        timeout = 5
        start_time = rospy.get_time()
        while self.controller_state["t"] == []:
            if (rospy.get_time() - start_time) > timeout:
                rospy.logerr("Timed out waiting for joint_states topic")
                return
            rospy.sleep(0.01)
            if rospy.is_shutdown():
                return
        rospy.logdebug(f"Subscribed to {controller_state_topic} topic")

        # eef task state
        eef_state_task_topic = "/motion_generator/eef_state_task"
        rospy.logdebug(
            f"Try to initialize subscriber to {eef_state_task_topic}"
        )
        self._eef_task_subscriber = rospy.Subscriber(
            eef_state_task_topic,
            EndEffectorStateStamped,
            self._eef_state_task_callback,
            queue_size=1,
        )

        # wait for publisher to up
        timeout = 5
        start_time = rospy.get_time()
        while self.eef_state_task["t"] == []:
            if (rospy.get_time() - start_time) > timeout:
                rospy.logerr("Timed out waiting for joint_states topic")
                return
            rospy.sleep(0.01)
            if rospy.is_shutdown():
                return
        rospy.logdebug(f"Subscribed to {eef_state_task_topic} topic")

        robot_state_topic = "/franka_state_controller/franka_states"
        rospy.logdebug(f"Try to initialize subscriber to {robot_state_topic}")
        self._robot_state_subcriber = rospy.Subscriber(
            robot_state_topic,
            FrankaState,
            self._robot_state_callback,
            queue_size=1,
        )

        ### ------ create fig and axes
        # --------- desired and current pose
        labels = [
            "position/x",
            "position/y",
            "position/z",
            "orientation/x",
            "orientation/y",
            "orientation/z",
        ]

        self.animation_pose = Animation(
            self.controller_state["t"],
            [self.controller_state["pose"], self.controller_state["posed"]],
            id=1,
            nrows=3,
            ncols=2,
            sharex_col=True,
            ax_titles=labels,
            legend=["current", "desired"],
            lines_format=["b-","r--"]
        )

        # --------- position control error
        self.animation_pose_error = Animation(
            self.controller_state["t"],
            [self.controller_state["er"]],
            id=2,
            nrows=3,
            ncols=2,
            sharex_col=True,
            ax_titles=labels,
            # legend=["current", "desired"],
            # lines_format=["b-","r--"]
        )
        # --------- force and torque pose
        labels = [
            "force/x",
            "force/y",
            "force/z",
            "torque/x",
            "torque/y",
            "torque/z",
        ]

        self.animation_force = Animation(
            self.controller_state["t"],
            [self.controller_state["f"], self.controller_state["fd"], self.controller_state["finternal"]],
            id=3,
            nrows=3,
            ncols=2,
            sharex_col=True,
            ax_titles=labels,
            legend=["ft-sensor", "desired", "internal"],
            lines_format=["b-","r--", "g-"]
        )

        # --------- torque command
        labels = ["j1", "j2", "j3", "j4", "j5", "j6", "j7", "null"]
        self.animation_torque = Animation(
            self.robot_state["t"],
            [self.robot_state["tau_Jd"]],
            id=4,
            nrows=4,
            ncols=2,
            sharex_col=True,
            ax_titles=labels,
            # legend=["current", "desired"],
            # lines_format=["b-","r--"]
        )
        
        # --------- configure figure position
        # qt5agg
        self.animation_pose.move_fig(0, 0)
        self.animation_pose_error.move_fig(FIG_WIDTH * DPI + 200, 0)
        self.animation_force.move_fig(FIG_WIDTH * DPI * 2 + 400, 0)
        self.animation_torque.move_fig(FIG_WIDTH * DPI * 2 + 400, FIG_HEIGHT*DPI + 100)
        # self.fig_pose.canvas.manager.window.move(0, 0)
        # self.fig_force.canvas.manager.window.move(FIG_WIDTH * DPI + 200, 0)
        # plt.close(self.fig_force)
        # self.fig_jtorque.canvas.manager.window.move(
        #     FIG_WIDTH * DPI * 2 + 400, 0
        # )
        # self.fig_pos_error.canvas.manager.window.move(FIG_WIDTH * DPI + 200, 0)
        # plt.close(self.fig_pos_error)

    # ---- SUBSCRIBER CALLBACKS ----
    def _controller_state_callback(self, msg):
        self.controller_state["t"].append(msg.uptime)
        self.controller_state["p"].append(msg.current.position)
        # self.controller_state["q"].append(msg.current.quaternion)
        self.controller_state["r"].append(msg.current.euler_angles)
        self.controller_state["pose"].append(
            msg.current.position + msg.current.euler_angles
        )
        self.controller_state["f"].append(msg.current.force)
        self.controller_state["pd"].append(msg.desired.position)
        self.controller_state["rd"].append(msg.desired.euler_angles)
        self.controller_state["posed"].append(
            msg.desired.position + msg.desired.euler_angles
        )
        # self.controller_state["qd"].append(msg.desired.quaternion)
        self.controller_state["fd"].append(msg.desired.force)
        self.controller_state["er"].append(msg.position_control_error)
        self.controller_state["finternal"].append(msg.internal_force_data)

    def _eef_state_task_callback(self, msg):
        self.eef_state_task["t"].append(msg.uptime)
        self.eef_state_task["p"].append(msg.state.position)
        # self.eef_state_task["q"].append(msg.state.quaternion)
        self.eef_state_task["r"].append(msg.state.euler_angles)
        self.eef_state_task["pose"].append(
            msg.state.position + msg.state.euler_angles
        )
        self.eef_state_task["f"].append(msg.state.force)

    def _robot_state_callback(self, msg):
        self.robot_state["t"].append(msg.time)
        self.robot_state["tau_J"].append(msg.tau_J)
        self.robot_state["tau_Jd"].append(msg.tau_J_d)

    def live_plot(self):
        self.animation_pose.create_animation()
        self.animation_pose_error.create_animation()
        self.animation_force.create_animation()
        self.animation_torque.create_animation()

        plt.show()
