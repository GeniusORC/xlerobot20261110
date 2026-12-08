import rclpy, numpy as np
from nav_msgs.msg import OccupancyGrid
rclpy.init(); node = rclpy.create_node("cm_probe")
got = {}
def cb(msg, key):
    got[key] = msg
node.create_subscription(OccupancyGrid, "/global_costmap/costmap", lambda m: cb(m,"global_raw"), 10)
end = time.time()+4 if False else None
import time
t0=time.monotonic()
while time.monotonic()-t0 < 4.0: rclpy.spin_once(node, timeout_sec=0.2)
node.destroy_node(); rclpy.shutdown()
msg = got.get("global_raw")
if not msg: print("no global costmap"); raise SystemExit
res = msg.info.resolution
W,H = msg.info.width, msg.info.height
ox,oy = msg.info.origin.position.x, msg.info.origin.position.y
arr = np.array(msg.data, dtype=np.float32).reshape(H,W)
def cost(x,y):
    cx = int((x-ox)/res); cy = int((y-oy)/res)
    if not (0<=cx<W and 0<=cy<H): return None
    return arr[cy,cx]
print("map origin (%.3f,%.3f) res %.3f size %dx%d"%(ox,oy,res,W,H))
# current pose and along forward ray every 0.1 m up to 1.5m (map frame heading -22.65)
import math
px,py = 0.7147, -0.0575
yaw = math.radians(-22.647)
for d in [0.0,0.2,0.4,0.6,0.8,1.0,1.2,1.4,1.6]:
    x = px + d*math.cos(yaw); y = py + d*math.sin(yaw)
    c = cost(x,y)
    print("fwd %.1fm -> (%.3f,%.3f) cost=%s"%(d,x,y, None if c is None else int(c)))
# also from the pre-motion start along the old heading -10.66
print("--- old heading line (pre-motion start 0.272,0.009) ---")
px2,py2=0.272,0.009; yaw2=math.radians(-10.662)
for d in [0.2,0.4,0.6,0.8,1.0,1.2]:
    x=px2+d*math.cos(yaw2); y=py2+d*math.sin(yaw2)
    c=cost(x,y)
    print("old fwd %.1fm -> (%.3f,%.3f) cost=%s"%(d,x,y,None if c is None else int(c)))
