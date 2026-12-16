# move the arm (rotate at height, then lower), wait still, save left image, depth and camera pose
import sys, time, json, numpy as np, rclpy, cv2
from rclpy.node import Node
from sensor_msgs.msg import Image, JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration
import tf2_ros
J = [f"joint_{i}" for i in range(1, 7)]
class G(Node):
    def __init__(s):
        super().__init__("grab", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)])
        s.img = s.dep = None; s.js = None
        s.create_subscription(Image, "/cam3/left/image_raw", lambda m: setattr(s, "img", m), 1)
        s.create_subscription(Image, "/cam3/depth/image_raw", lambda m: setattr(s, "dep", m), 1)
        s.create_subscription(JointState, "/joint_states", lambda m: setattr(s, "js", m), 1)
        s.pub = s.create_publisher(JointTrajectory, "/arm_controller/joint_trajectory", 1)
        s.tfb = tf2_ros.Buffer(); s.tfl = tf2_ros.TransformListener(s.tfb, s)
def spin(n, sec):
    t = time.time()
    while time.time() - t < sec: rclpy.spin_once(n, timeout_sec=0.05)
rclpy.init(); n = G()
q = [float(v) for v in sys.argv[1].split(",")]; out = sys.argv[2]
mid = list(q); mid[1] = 0.0; mid[2] = 0.0
tr = JointTrajectory(); tr.joint_names = J
tr.points = [JointTrajectoryPoint(positions=mid, time_from_start=Duration(sec=4)), JointTrajectoryPoint(positions=q, time_from_start=Duration(sec=8))]
t1 = time.time()
while n.pub.get_subscription_count() == 0 and time.time() - t1 < 60: spin(n, 0.5)
for k in range(10):   # resend until the arm starts moving
    n.pub.publish(tr); spin(n, 3)
    if n.js and abs(dict(zip(n.js.name, n.js.position)).get("joint_6", 0)) > 0.05: break
print("subs", n.pub.get_subscription_count(), "moving", n.js is not None)
t0 = time.time()
while time.time() - t0 < 180:
    spin(n, 1)
    if n.js and max(abs(dict(zip(n.js.name, n.js.position)).get(j, 9) - v) for j, v in zip(J, q)) < 2e-3: break
spin(n, 6); n.img = n.dep = None
while n.img is None or n.dep is None: spin(n, 0.5)
im = np.frombuffer(n.img.data, np.uint8).reshape(n.img.height, n.img.width, -1)
cv2.imwrite(out + "_left.png", cv2.cvtColor(im[:, :, :3], cv2.COLOR_RGB2BGR) if n.img.encoding.startswith("rgb") else im)
np.save(out + "_depth.npy", np.frombuffer(n.dep.data, np.float32).reshape(n.dep.height, n.dep.width))
tf = n.tfb.lookup_transform("world", n.dep.header.frame_id, rclpy.time.Time())
T = tf.transform; json.dump({"frame": n.dep.header.frame_id, "t": [T.translation.x, T.translation.y, T.translation.z],
    "q": [T.rotation.x, T.rotation.y, T.rotation.z, T.rotation.w], "w": n.dep.width, "h": n.dep.height}, open(out + "_pose.json", "w"))
print("saved", out, n.dep.header.frame_id)
