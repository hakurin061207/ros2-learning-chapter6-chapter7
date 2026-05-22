from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator
import rclpy
'''
多点导航，利用follow_way_point这个动作服务去发布目标点
'''
def main():
    rclpy.init()
    nav = BasicNavigator()
    nav.waitUntilNav2Active()#等待导航可用
    goal_poses = []

    goal_pose_1 = PoseStamped()
    goal_pose_1.header.frame_id= "map"
    goal_pose_1.header.stamp = nav.get_clock().now().to_msg()
    goal_pose_1.pose.position.x=2.0
    goal_pose_1.pose.position.y=0.0
    goal_pose_1.pose.orientation.w = 1.0

    goal_pose_2 = PoseStamped()
    goal_pose_2.header.frame_id= "map"
    goal_pose_2.header.stamp = nav.get_clock().now().to_msg()
    goal_pose_2.pose.position.x=3.0
    goal_pose_2.pose.position.y=1.0
    goal_pose_2.pose.orientation.w = 1.0

    goal_pose_3 = PoseStamped()
    goal_pose_3.header.frame_id= "map"
    goal_pose_3.header.stamp = nav.get_clock().now().to_msg()
    goal_pose_3.pose.position.x=4.0
    goal_pose_3.pose.position.y=0.0
    goal_pose_3.pose.orientation.w = 1.0

    goal_poses.append(goal_pose_1)
    goal_poses.append(goal_pose_2)
    goal_poses.append(goal_pose_3)

    nav.followWaypoints(goal_poses)
    while not nav.isTaskComplete():
        feedback = nav.getFeedback()
        nav.get_logger().info(f'{feedback.current_waypoint}')
    result = nav.getResult()
    nav.get_logger().info(f'导航结果:{result}')
    rclpy.spin(nav)
