import rospy
import actionlib

from franka_gripper.msg import GraspAction, GraspGoal

def grasp_client(width, speed=0.03):

    client = actionlib.SimpleActionClient('/franka_gripper/grasp',GraspAction)
    rospy.loginfo('waiting for the action server to start')
    # print('waiting for the action server to start')
    client.wait_for_server()
    rospy.loginfo('i found a server.')
    goal = GraspGoal()
    #goal.width = 0.058 #closing width
    goal.width = width
    goal.speed = speed
    goal.force = 2
    goal.epsilon.inner = 0.005
    goal.epsilon.outer = 0.005

    client.send_goal(goal)

    wait = client.wait_for_result()

    if not wait:
        rospy.logerr("Action server not available!")
        rospy.signal_shutdown("Action server not available!")
    else:
        return client.get_result()

if __name__ == '__main__':
    try:
        rospy.init_node('grasp_client')
        result = grasp_client(width=0.2)
        if result:
            rospy.loginfo("Goal execution Done!")

    except rospy.ROSInterruptException:
        rospy.loginfo("testing finished")