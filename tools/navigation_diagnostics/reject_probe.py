import rclpy, time, math, sys
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
import tf2_ros
DIST=float(sys.argv[1]) if len(sys.argv)>1 else 1.5
rclpy.init(); n=Node('rp')
q = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
               durability=DurabilityPolicy.TRANSIENT_LOCAL)
buf=tf2_ros.Buffer(); tf2_ros.TransformListener(buf,n)
G=[None]; qbe=QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
od=[None]
n.create_subscription(OccupancyGrid,'/global_costmap/costmap',lambda m: G.__setitem__(0,m),q)
n.create_subscription(Odometry,'/odometry',lambda m: od.__setitem__(0,m),qbe)
ac=ActionClient(n, NavigateToPose, 'navigate_to_pose')
while not ac.wait_for_server(timeout_sec=5.0): pass
for _ in range(60):
    rclpy.spin_once(n,timeout_sec=0.05)
    if G[0] is not None and od[0] is not None: break
if G[0] is None:
    print("  仍收不到 global_costmap"); raise SystemExit(1)
g=G[0]; info=g.info; d=g.data; ox,oy=info.origin.position.x, info.origin.position.y; res=info.resolution
print(f"  costmap {info.width}x{info.height} 原点({ox:+.2f},{oy:+.2f}) res {res:.3f}")
def val(x,y):
    ci=int((x-ox)/res); cj=int((y-oy)/res)
    if not (0<=ci<info.width and 0<=cj<info.height): return None
    return d[cj*info.width+ci]
p=od[0].pose.pose.position
gx,gy=p.x, p.y-DIST
print(f"  机器人 ({p.x:+.2f},{p.y:+.2f}) cost={val(p.x,p.y)}")
print(f"  目标   ({gx:+.2f},{gy:+.2f}) cost={val(gx,gy)}")
# 路径上每 0.25m 采样
print("  路径采样 cost:")
line=[]
for i in range(int(DIST/0.25)+1):
    frac=i*0.25/DIST if DIST>0 else 0
    x,y=p.x+(gx-p.x)*frac, p.y+(gy-p.y)*frac
    v=val(x,y)
    line.append(f"({x:+.1f},{y:+.1f})={v}")
print("   " + "  ".join(line))
# 目标周围 5x5
ci=int((gx-ox)/res); cj=int((gy-oy)/res)
ring=[[d[(cj+dj)*info.width+(ci+di)] if (0<=cj+dj<info.height and 0<=ci+di<info.width) else -1
       for di in range(-2,3)] for dj in range(-2,3)]
print("  目标 5x5 邻域:")
for row in ring: print("    " + " ".join(f"{v:4d}" for v in row))
# 发目标看是否被拒绝
goal=NavigateToPose.Goal(); goal.pose.header.frame_id='map'
goal.pose.pose.position.x=gx; goal.pose.pose.position.y=gy; goal.pose.pose.orientation.w=1.0
fut=ac.send_goal_async(goal); rclpy.spin_until_future_complete(n,fut,timeout_sec=10)
gh=fut.result()
if gh is None or not gh.accepted: print("  目标被拒绝 ✗")
else:
    rf=gh.get_result_async(); t0=time.time()
    while time.time()-t0<12 and not rf.done(): rclpy.spin_once(n,timeout_sec=0.05)
    print(f"  结果 status={rf.result().status if rf.done() else 'timeout'}")
    gh.cancel_goal_async()
