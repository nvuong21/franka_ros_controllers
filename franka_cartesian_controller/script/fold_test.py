#folding
import movementUtilsV2 as m

robot = m.motion_generator.MotionGenerator(verbose="debug")

#random point
m.goToPoint(robot,[0.4575,-0.02,0.348],quat=[0.01458799,0.86369705,0.50336303,0.02082799],linearSpeed=0.03)

#grasp corner
m.goToPoint(robot,[0.28752009,0.14379675,0.24098414],quat=[0.01458799,0.86369705,0.50336303,0.02082799],linearSpeed=0.03)
m.closeGripper(robot)

#go to midpoint
m.goToPoint(robot,[0.4575,-0.02,0.348],quat=[0.01458799,0.86369705,0.50336303,0.02082799],linearSpeed=0.03)

#next point
m.goToPoint(robot,[0.3725,-0.10,0.398],quat=[0.01458799,0.86369705,0.50336303,0.02082799],linearSpeed=0.03)

#just above destination corner
m.goToPoint(robot,[0.28752009,-0.18,0.29898414],quat=[0.01458799,0.86369705,0.50336303,0.02082799],linearSpeed=0.03)

m.openGripper(robot)
