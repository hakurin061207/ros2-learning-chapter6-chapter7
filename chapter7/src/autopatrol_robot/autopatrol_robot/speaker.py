import rclpy
from autopatrol_interfaces.srv import SpeechText
import espeakng
from rclpy.node import Node

class Speaker(Node):
    def __init__(self,node_name):
        super().__init__(node_name)
        self.speech_speaker = self.create_service(SpeechText,'speech_text',self.speech_text_speaker)
        self.speaker_ = espeakng.Speaker()
        self.speaker_.voice = 'zh'

    def speech_text_speaker(self,request,response):
        self.get_logger().info(f"正在朗读{request.text}")
        self.speaker_.say(request.text)
        self.speaker_.wait()
        response.result = True
        return response
def main():
    rclpy.init()
    node = Speaker('speaker')
    rclpy.spin(node)
    rclpy.shutdown()