import rclpy, time, math, sys
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
def wrap(a):
    while a>math.pi: a-=2*math.pi
    while a<-math.pi: a+=2*math.pi
    return a
AXIS=sys.argv[1] if len(sys.argv)>1 else 'x'
SIG=1.0 if (len(sys.argv)<3 or sys.argv[2]!='neg') else -1.0
rclpy.init(); n=Node('dp')
q=QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
pub=n.create_publisher(Twist,'/cmd_vel_raw',10)
S={}
n.create_subscription(Odometry,'/odometry',lambda m: S.__setitem__('odom',m),q)
n.create_subscription(JointState,'/serial/gimbal_joint_state',lambda m: S.__setitem__('js',dict(zip(m.name,m.position))),50)
time.sleep(2)
for _ in range(30): rclpy.spin_once(n,timeout_sec=0.05)
def odom():
    m=S['odom']; p=m.pose.pose.position
    return float(p.x), float(p.y)
def rel_now():
    j=S.get('js')
    return j['gimbal_yaw_odom_joint'] if j else 0.0
def chyaw():
    j=S.get('js')
    if not j: return 0.0
    return wrap(j['gimbal_yaw_joint']-j['gimbal_yaw_odom_joint'])
x0,y0=odom(); ch=chyaw()
cmd=Twist()
if AXIS=='x': cmd.linear.x=0.2*SIG
else: cmd.linear.y=0.2*SIG
print(f"  底盘yaw {math.degrees(ch):+.1f}°  关节 {math.degrees(rel_now()):+.1f}°  指令 {AXIS}={'+' if SIG>0 else '-'}0.2 m/s")
t0=time.time()
while time.time()-t0<1.2:
    pub.publish(cmd); rclpy.spin_once(n,timeout_sec=0.01); time.sleep(0.02)
for _ in range(20):
    pub.publish(Twist()); rclpy.spin_once(n,timeout_sec=0.01); time.sleep(0.02)
time.sleep(1.0)
for _ in range(40): rclpy.spin_once(n,timeout_sec=0.02)
x1,y1=odom()
dx,dy=x1-x0,y1-y0
dist=math.hypot(dx,dy)
if dist<0.01:
    print(f"  几乎没动（{dist*1000:.0f} mm）"); raise SystemExit(0)
world_ang=math.degrees(math.atan2(dy,dx))
rel=math.degrees(wrap(math.atan2(dy,dx) - ch))
print(f"  位移 {dist*1000:.0f} mm  世界方向 {world_ang:+.1f}°  相对底盘 {rel:+.1f}°")
print(f"  指令方向应为: {'+X(车头)' if AXIS=='x' else '+Y(左侧)'} -> 相对底盘 {'0' if AXIS=='x' else '+90'}°")
