import rclpy
from geometry_msgs.msg import PoseStamped,Pose
from nav2_simple_commander.robot_navigator import BasicNavigator,TaskResult
from tf2_ros import TransformListener, Buffer
from tf_transformations import euler_from_quaternion,quaternion_from_euler
import math 
from rclpy.node import Node
import rclpy.time
from autopatrol_interfaces.srv import SpeechText
import cv2#保存图像 
from cv_bridge import CvBridge#转换图像
from sensor_msgs.msg import Image#消息接口
import os
class PatrolNode(BasicNavigator):
    def __init__(self, node_name='patrol_node'):
        super().__init__(node_name)
        self.declare_parameter('initial_point',[0.0,0.0,0.0])
        self.declare_parameter('target_points',[0.0,0.0,0.0,1.0,1.0,1.57])
        self.declare_parameter('img_save_path','')

        self.initial_point_ = self.get_parameter('initial_point').value
        self.target_points_ = self.get_parameter('target_points').value
        self.img_save_path = self.get_parameter('img_save_path').value

        self.buffer_ = Buffer()
        self.listener_ = TransformListener(self.buffer_, self)
        self.speech_client_ = self.create_client(SpeechText,'speech_text')
        self.cv_bridge_ = CvBridge()
        self.latest_img = None
        self.img_sub_ = self.create_subscription(Image,'/camera_sensor/image_raw',self.img_callback,10)
    
    def img_callback(self,msg):
        self.latest_img = msg
    def record_img(self):
        if self.latest_img is not None:
            pose = self.get_current_pose()
            cv_image = self.cv_bridge_.imgmsg_to_cv2(self.latest_img)
            cv2.imwrite(
                f'{self.img_save_path}_img_{pose.translation.x:.2f}_{pose.translation.y:.2f}.png',
                cv_image
            )

    def get_pose_by_xyyaw(self,x,y,yaw):
        '''
        return 一个PoseStamped的对象
        '''
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.pose.position.x = x
        pose.pose.position.y = y
        quat = quaternion_from_euler(0,0,yaw)#返回顺序是xyzw
        pose.pose.orientation.x = quat[0]
        pose.pose.orientation.y = quat[1]
        pose.pose.orientation.z = quat[2]
        pose.pose.orientation.w = quat[3]
        return pose

    def init_robot_pose(self):
        '''
        初始化机器人的位置
        '''
        self.initial_point_ = self.get_parameter('initial_point').value#更新一下initial_point里面的值
        init_pose = self.get_pose_by_xyyaw(self.initial_point_[0],self.initial_point_[1],self.initial_point_[2])
        self.setInitialPose(init_pose)
        self.waitUntilNav2Active()
        '''
        等待导航可用,这里不加会怎样？
        作用：阻塞程序运行。
        在等什么：它在等待 Nav2 的生命周期节点状态变为 Active（激活状态）。只有它等到了，代码才会继续往下走。
        '''
        '''
        为什么要把这个等待写在这里？
        这是一个非常好的问题，涉及到了代码逻辑分层和 ROS 2/Nav2 的启动机制。
        简单来说：你在 goToPose 之前写 waitUntilNav2Active() 在技术上是完全可以运行的，但把它放在初始化函数里是更规范、更合理的做法。
        原因主要有以下三点：
        1. 代码逻辑的解耦（初始化阶段 vs 运行阶段）
        你可以把机器人的运行过程想象成“开电脑玩游戏”。
        setInitialPose() = 告诉系统你的初始位置（加载存档）。
        waitUntilNav2Active() = 坐在屏幕前等读条，直到游戏画面出来（系统启动完成）。
        goToPose() = 控制角色往前走（执行任务）。
        如果你把“等读条”的代码放在“控制角色走”的函数里面，这意味着你在写一段巡逻代码（比如循环走 10 个点），机器人每次准备走向下一个点时，代码都要去检查一下“游戏有没有启动好？”
        这在逻辑上是冗余的。“等待系统完全启动”是一个只需要在程序刚运行时做一次的初始化工作，所以通常把它和设定初始位置绑定在一起，放在 init_robot_pose 里面。一旦过了这个函数，我们就可以放心地认为：“系统已经准备就绪，可以随意发送目标点了。”
        2. 让错误尽早暴露（Fail-fast 原则）
        在实际的机器人开发中，如果在启动阶段出了问题（比如：地图文件没找到、雷达 TF 树没连上、代价地图配置错误等），Nav2 就永远无法进入 Active（激活）状态。
        如果放在初始化里：程序一开始运行，就卡在 waitUntilNav2Active()。开发者一看终端，就知道是导航底层的启动出了问题，立刻就能去排查。
        如果放在 goToPose 之前：你的主程序可能会先去执行一些其他的业务逻辑（比如：播放一段语音“巡逻开始”、机械臂复位、摄像头初始化等），然后等要走路了，才发现 Nav2 没启动成功卡住了。这不仅浪费了前面执行任务的时间，也增加了排查 bug 的难度（你不知道到底是业务代码卡住了，还是导航没起来）。
        3. 给代价地图（Costmap）留出生成时间
        Nav2 系统非常庞大。当你调用 setInitialPose 给机器人定下初始坐标后，Nav2 的 AMCL（定位模块） 才会初始化粒子云，随后 代价地图（Costmap 2D） 才会基于雷达数据和当前位置，在地图上生成障碍物膨胀层。
        这一系列运算是需要时间的。
        如果你将 waitUntilNav2Active() 紧跟在 setInitialPose() 之后，它实际上是在强制程序等待上述所有的准备工作全部完成。当 init_robot_pose 结束时，整个系统的状态是非常健康的，代价地图也渲染好了。
        如果你把它推迟到 goToPose 之前，或者两个动作之间穿插了太多其他代码，在极端情况下，可能会因为系统各个节点状态不同步，导致第一个目标点规划失败。
        '''
    def get_target_points(self):
        '''
        通过参数值获取目标点的集合
        '''
        self.target_points_ = self.get_parameter('target_points').value#更新一下target_point里面的值
        '''
        这段代码用列表推导式可以简化
        简化前:
            points_=[]
            for index in range(len(self.target_points_)//3):
                x = self.target_points_[index*3]
                y = self.target_points_[index*3+1]
                yaw = self.target_points_[index*3+2]
                points_.append([x,y,yaw])
        简化后:
            points_=[self.target_points[i:i+3] for i in range(0,len(self.target_points),3)]
        '''
        '''
        如果想加上日志打印
        简化前:
            points_=[]
            for index in range(len(self.target_points_)//3):
                x = self.target_points_[index*3]
                y = self.target_points_[index*3+1]
                yaw = self.target_points_[index*3+2]
                points_.append([x,y,yaw])
                self.get_logger().info(f"获取到目标点{index}->{x},{y},{yaw}")
        简化后:
        '''
        points_=[]
        for index,i in enumerate(range(0,len(self.target_points_),3)):
            target_point=self.target_points_[i:i+3]
            self.get_logger().info(f"获取到目标点{index}->{target_point[0]},{target_point[1]},{target_point[2]}")
            target_point_msg = self.get_pose_by_xyyaw(target_point[0], target_point[1], target_point[2])
            '''
            这句话的意义是如果直接把target_point传出去，go_to_pose不认这个python数组这个数据类型，必须转换为Posestamped的类型
            所以上面定义的那个get_pose_by_xyyaw函数就是这个时候用的
            '''
            points_.append(target_point_msg)
        return points_

    def nav_to_pose(self,target_point):    
        '''
        导航到目标点
        '''
        self.goToPose(target_point)
        while not self.isTaskComplete():
            feedback = self.getFeedback()
            self.get_logger().info(f'{feedback.distance_remaining}')
        result = self.getResult()
        self.get_logger().info(f'导航结果:{result}')

    def get_current_pose(self):
            '''
            获取当前机器人位置
            '''
            while rclpy.ok():
                try:
                    result = self.buffer_.lookup_transform('map', 'base_footprint',rclpy.time.Time(seconds=0), rclpy.time.Duration(seconds=1))
                    transform = result.transform
                    self.get_logger().info(f'平移{transform.translation}')
                    return transform
                except Exception as e:
                    self.get_logger().warn(f' 不能够获取坐标变换，原因 : {str(e)}')
    def speech_text(self,text):
        '''
        调用语音合成服务
        '''
        while not self.speech_client_.wait_for_service(timeout_sec=1.0):
            self.get_logger().info(f'语音服务未上线，等待中')
        request = SpeechText.Request()
        request.text = text
        future = self.speech_client_.call_async(request)
        rclpy.spin_until_future_complete(self,future)
        if future.result() is not None:
            response = future.result()
            if response.result ==True:
                self.get_logger().info(f"{text}")
            else:
                self.get_logger().warn(f"语音合成失败")
        else:
            self.get_logger().warn(f"语音服务响应失败")
def main():
    rclpy.init()
    patrol = PatrolNode()
    patrol.speech_text('正在准备初始化位置')
    patrol.init_robot_pose()
    patrol.speech_text('初始化位置完成')

    while rclpy.ok():
        '''
        while rclpy.ok到底在等什么？
        作用：检查 ROS 2 系统是否还在正常运行。
        在等什么：它没有在等，它只是一个瞬间的判断（返回 True 或 False）。
        只要你没有按下 Ctrl+C 强制关闭程序，\且 ROS 2 节点没被销毁，它就返回 True。
        所以 while rclpy.ok(): 的意思仅仅是“只要程序没被用户关掉，就一直循环执行里面的代码”。
        '''
        points_=patrol.get_target_points()
        for point in points_:
            # 1. 提取位置 x, y
            x = point.pose.position.x
            y = point.pose.position.y
            
            # 2. 提取四元数并转换为列表 [x, y, z, w]
            q = point.pose.orientation
            quat_list = [q.x, q.y, q.z, q.w]
            
            # 3. 转换为欧拉角 (roll, pitch, yaw)
            rpy = euler_from_quaternion(quat_list)
            yaw_rad = rpy[2] # 获取偏航角（弧度）
            
            # 4. 将弧度转为人类易懂的角度，并四舍五入
            yaw_deg = math.degrees(yaw_rad)
            
            # 5. 格式化语音文本（保留小数位，增加单位使得语音更自然）
            # :.2f 表示保留两位小数，:.0f 表示不保留小数
            # 6. 先执行语音播报
            patrol.speech_text(f'正在准备前往，X坐标{x:.2f}，Y坐标{y:.2f}，朝向{yaw_deg:.0f}度')
            
            # 7. 再执行导航 (假设此方法会阻塞直到到达)
            patrol.nav_to_pose(point)       
            patrol.speech_text(f'到达目标点，正在准备记录图像')
            patrol.record_img()
            patrol.speech_text(f'图像记录完成')
    #rclpy.spin(patrol)没写是因为BasicNavigator这个父类里面写了很多
