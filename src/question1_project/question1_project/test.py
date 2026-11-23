import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import time
import json
class q1(Node):
    def __init__(self):
        super().__init__('q1')
        self.publisher_ = self.create_publisher(
            JointState,
            '/joint_states',
            5
        )
        self.qf = [0.0] * 10
        self.IDX = {
            'lift': [0],
            'head': [1],
            'arm': [2,3,4,5,6,7],
            'gripper_open': [8,9],
            'gripper_close': [8,9]
        }
        self.keyframes = []
        self.Names = ['lift_joint','pitch_joint','joint1','joint2','joint3','joint4','joint5','joint6',
                    'arm_finger_joint1','arm_finger_joint2']
    def run(self):

        lift_val = [0.4]
        pitch_val = [0.29]
        arm_vals = [0.4,-0.86,0.096,-0.26,-0.89,0.05]
        open_val = [0.29,0.29]
        close_val = [0.0,0.0]
        move,pause = 3.0,5.0
        # q1 = [0.2,-0.17,0.4,-0.96,0.096,-0.362640,-0.95472,0.02,0.29,0.28]
        self.phase(self.IDX['lift'],lift_val,move)
        self.hold(pause)
        self.record('lift')
        self.phase(self.IDX['head'],pitch_val,move)
        self.hold(pause)
        self.record('head')
        self.phase(self.IDX['arm'],arm_vals,move)
        self.hold(pause)
        self.record('arm')
        self.phase(self.IDX['gripper_open'],open_val,move)
        self.record('gripper_open')
        self.phase(self.IDX['gripper_close'],close_val,move)
        self.record('gripper_close')
        out = {
            'id': 'q1_all_seed7',
            'step': 'all',
            'keyframes': self.keyframes,
            'final_joint_state': {n: round(float(v), 6) for n, v in zip(self.Names, self.qf)},
        }
        with open('q1_demo_output.jsonl','w') as f:
            f.write(json.dumps(out) + '\n')
        # self.record('lift')
    def move_to(self, move_sec,target):
        msg = JointState()
        
        msg.name = self.Names
        q1 = target
        q0 = list(self.qf)
        Hz = 50
        N = int(move_sec * Hz)
        for k in range(N+1):
            msg.header.stamp = self.get_clock().now().to_msg()
            s = k / N
            q =[a+(b-a)*s for a,b in zip(q0,q1)]
            msg.position = q
            self.publisher_.publish(msg)
            self.qf = list(msg.position)
            time.sleep(1.0/Hz)
    def hold(self,seconds):
        time.sleep(seconds)
    # def record(self,name):
    #     self.keyframes.append({
    #         'name':name,
    #     })
    def phase(self, idxs, values, move_sec):

        target = list(self.qf)
        for i,v in zip(idxs,values):
            target[i] = v
        self.move_to(move_sec,target)
    def record(self,name):
        self.keyframes.append({
            'name':name,
            'joint_state':{n: round(float(v),6) for n,v in zip(self.Names,self.qf)}
        })



def main():
    rclpy.init()
    node = q1()
    time.sleep(1.0)
    node.run()
    time.sleep(0.5)
    node.destroy_node()
    rclpy.shutdown()
if __name__ == '__main__':
    main()
