import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import time
class Q3(Node):
    def __init__(self):
        super().__init__('q3')
        self.publisher_ = self.create_publisher(JointState,'/actuator/motor/joint/ctrl',5)
        self.subscription_ = self.create_subscription(JointState, '/joint_states', self.on_state, 10)
        self.state = None

    def on_state(self,msg):
        self.state = {}
        for name,pos in zip(msg.name,msg.position):
            self.state[name] = float(pos)
    def wait_state(self,timeout):
        deadline = time.time() + timeout
        while self.state == None and deadline >= time.time():
            rclpy.spin_once(self, timeout_sec=0.1)# ←  第一个参数是 node
        if self.state is None:
            self.get_logger().warn(f'超时')
            return False
        return True

    def send(self,target):
        msg = JointState()
        msg.name = list(target)
        msg.position = [float(v) for v in target.values()]
        msg.header.stamp = self.get_clock().now().to_msg()
        self.publisher_.publish(msg)
def main():
    rclpy.init()
    node = Q3()
    if not node.wait_state(10.0):
        rclpy.shutdown()
        return
    print(node.state)                          # 看 12 个关节
    node.send({'joint1': 0.1})                 # 发一个目标
    end = time.time() + 2
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    print(node.state['joint1'])                # 应该接近 0.1
    rclpy.shutdown()
if __name__ == '__main__':
    main()