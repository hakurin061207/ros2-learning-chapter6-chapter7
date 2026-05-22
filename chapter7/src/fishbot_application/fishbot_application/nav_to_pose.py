from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator
import rclpy
'''
单点导航，利用navigate_to_pose这个动作服务去发布目标点
'''
def main():
    rclpy.init()
    nav = BasicNavigator()
    nav.waitUntilNav2Active()#等待导航可用
    goal_pose = PoseStamped()
    goal_pose.header.frame_id= "map"
    goal_pose.header.stamp = nav.get_clock().now().to_msg()
    goal_pose.pose.position.x=2.0
    goal_pose.pose.position.y=0.0
    goal_pose.pose.orientation.w = 1.0
    nav.goToPose(goal_pose)
    while not nav.isTaskComplete():
        '''
        isTaskcomplete
        作用：检查当前正在执行的导航任务（比如 goToPose）是否结束了。
        在等什么：它也没有死等，而是瞬间返回当前任务的状态。
        所以需要搭配 while not self.isTaskComplete(): 使用，
        意思是“只要机器人还没到达目标点（或者没失败），我就在原地一直循环等待，期间可以顺便打印一下剩余距离 (Feedback)。”

        '''
        feedback = nav.getFeedback()
        nav.get_logger().info(f'{feedback.distance_remaining}')
    result = nav.getResult()
    nav.get_logger().info(f'导航结果:{result}')
    rclpy.spin(nav)
