import rclpy, time, math
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
def wrap(a):
    while a>math.pi: a-=2*math.pi
    while a<-math.pi: a+=2*math.pi
    return a
rclpy.init(); n=Node('wp')
q=QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
pub=n.create_publisher(Twist,'/cmd_vel_raw',10)
js=[None]
n.create_subscription(JointState,'/serial/gimbal_joint_state',lambda m: js.__setitem__(0,dict(zip(m.name,m.position))),50)
time.sleep(2)
for _ in range(30): rclpy.spin_once(n,timeout_sec=0.05)
def chyaw():
    j=js[0]
    return wrap(j['gimbal_yaw_joint']-j['gimbal_yaw_odom_joint']) if j else 0.0
a0=chyaw()
c=Twist(); c.angular.z=0.3
t0=time.time()
while time.time()-t0<1.0:
    pub.publish(c); rclpy.spin_once(n,timeout_sec=0.01); time.sleep(0.02)
for _ in range(30):
    pub.publish(Twist()); rclpy.spin_once(n,timeout_sec=0.01); time.sleep(0.02)
time.sleep(0.8)
for _ in range(40): rclpy.spin_once(n,timeout_sec=0.02)
a1=chyaw()
print(f"  指令 wz=+0.3 rad/s (1s, 期望 +17.2°)  实测底盘yaw变化 {math.degrees(wrap(a1-a0)):+.1f}°")
