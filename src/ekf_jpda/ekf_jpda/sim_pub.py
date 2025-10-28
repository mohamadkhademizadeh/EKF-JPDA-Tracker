import rclpy, math, random, time
from rclpy.node import Node
from geometry_msgs.msg import PoseArray, Pose
import numpy as np

class SimPub(Node):
    def __init__(self):
        super().__init__('sim_pub')
        self.pub = self.create_publisher(PoseArray, '/detections2d', 10)
        self.rate = float(self.declare_parameter('rate', 10.0).value)
        self.n_targets = int(self.declare_parameter('targets', 5).value)
        self.n_clutter = int(self.declare_parameter('clutter', 2).value)
        self.noise = float(self.declare_parameter('noise', 0.2).value)
        self.world = [-10, 10, -10, 10]
        self.dt = 1.0 / self.rate
        # random walkers (x,y,vx,vy)
        rng = np.random.default_rng(42)
        self.targets = []
        for i in range(self.n_targets):
            x = rng.uniform(-5, 5); y = rng.uniform(-5, 5)
            vx = rng.uniform(-1, 1); vy = rng.uniform(-1, 1)
            self.targets.append(np.array([x,y,vx,vy], dtype=float))
        self.timer = self.create_timer(self.dt, self.on_timer)
        self.get_logger().info(f"SimPub started: {self.n_targets} targets, clutter={self.n_clutter}, rate={self.rate}Hz")

    def on_timer(self):
        poses = PoseArray()
        poses.header.frame_id = 'map'
        # move targets
        for i in range(len(self.targets)):
            s = self.targets[i]
            s[0] += s[2]*self.dt; s[1] += s[3]*self.dt
            # bounce off borders
            if not (self.world[0] < s[0] < self.world[1]): s[2] *= -1.0
            if not (self.world[2] < s[1] < self.world[3]): s[3] *= -1.0
            # noisy detection
            px = s[0] + np.random.normal(0, self.noise)
            py = s[1] + np.random.normal(0, self.noise)
            p = Pose(); p.position.x = float(px); p.position.y = float(py); p.position.z = 0.0
            poses.poses.append(p)
        # add clutter
        for _ in range(self.n_clutter):
            p = Pose()
            p.position.x = random.uniform(self.world[0], self.world[1])
            p.position.y = random.uniform(self.world[2], self.world[3])
            poses.poses.append(p)
        self.pub.publish(poses)

def main():
    rclpy.init()
    node = SimPub()
    rclpy.spin(node); rclpy.shutdown()

if __name__ == '__main__':
    main()
