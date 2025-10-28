import rclpy, math, time
from rclpy.node import Node
from geometry_msgs.msg import PoseArray
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import String
import numpy as np
import json
from dataclasses import dataclass, field

@dataclass
class Track:
    id: int
    x: np.ndarray          # state [x,y,vx,vy]
    P: np.ndarray          # covariance 4x4
    hits: int = 0          # total hits
    age: int = 0           # total frames
    miss: int = 0          # consecutive misses
    hist: list = field(default_factory=list)

class EKFJPDA(Node):
    def __init__(self):
        super().__init__('ekf_jpda_tracker')
        # Parameters
        self.dt = self.declare_parameter('dt', 0.1).value
        self.q = self.declare_parameter('process_q', 1.0).value
        self.r = self.declare_parameter('meas_r', 0.5).value
        self.gate = self.declare_parameter('gate_sq_mahal', 9.0).value
        self.p_birth = self.declare_parameter('p_birth', 0.05).value
        self.p_survive = self.declare_parameter('p_survive', 0.98).value
        self.m_confirm = int(self.declare_parameter('m_confirm', 3).value)
        self.n_window = int(self.declare_parameter('n_window', 5).value)
        self.max_miss = int(self.declare_parameter('max_miss', 10).value)

        # Subscriptions & publishers
        self.sub = self.create_subscription(PoseArray, '/detections2d', self.on_meas, 10)
        self.pub_mark = self.create_publisher(MarkerArray, '/tracks/markers', 10)
        self.pub_state = self.create_publisher(String, '/tracks/states', 10)

        # Internal
        self.tracks = []
        self.next_id = 1
        self.last_t = time.time()
        self.get_logger().info('EKF-JPDA tracker started.')

    # Constant-velocity model
    def F(self, dt):  # state transition
        return np.array([[1,0,dt,0],
                         [0,1,0,dt],
                         [0,0,1,0],
                         [0,0,0,1]], dtype=float)

    def Q(self, dt):  # process noise
        q = self.q
        dt2, dt3, dt4 = dt*dt, dt*dt*dt, dt*dt*dt*dt
        return q * np.array([[dt4/4, 0,     dt3/2, 0    ],
                             [0,     dt4/4, 0,     dt3/2],
                             [dt3/2, 0,     dt2,   0    ],
                             [0,     dt3/2, 0,     dt2  ]], dtype=float)

    def H(self):  # measurement matrix (x,y only)
        return np.array([[1,0,0,0],
                         [0,1,0,0]], dtype=float)

    def R(self):  # measurement noise
        return (self.r**2) * np.eye(2)

    def predict(self, tr: Track, dt):
        F = self.F(dt); Q = self.Q(dt)
        tr.x = F @ tr.x
        tr.P = F @ tr.P @ F.T + Q
        tr.age += 1
        return tr

    def gating(self, tr: Track, zs):
        # return indices of gated measurements and distances
        if len(zs) == 0:
            return [], []
        H = self.H(); R = self.R()
        S = H @ tr.P @ H.T + R
        S_inv = np.linalg.inv(S)
        mu = H @ tr.x
        dists = []
        idxs = []
        for i, z in enumerate(zs):
            v = z - mu
            d2 = float(v.T @ S_inv @ v)
            if d2 <= self.gate:
                idxs.append(i); dists.append(d2)
        return idxs, dists

    def jpda_update(self, tr: Track, zs, gated_idxs):
        # Compute association probabilities ~ exp(-0.5 d^2)
        if not gated_idxs:
            tr.miss += 1
            return tr
        H = self.H(); R = self.R()
        S = H @ tr.P @ H.T + R
        S_inv = np.linalg.inv(S)
        mu = H @ tr.x

        # likelihoods
        likes = []
        for i in gated_idxs:
            z = zs[i]
            v = z - mu
            d2 = float(v.T @ S_inv @ v)
            likes.append(math.exp(-0.5 * d2))
        # missed-detection likelihood (clutter): simple constant
        p0 = 0.1
        denom = p0 + sum(likes)
        probs = [l/denom for l in likes]  # normalized association probs

        # Combined innovation
        innov = np.zeros(2)
        for p, i in zip(probs, gated_idxs):
            innov += p * (zs[i] - mu)
        # Kalman update
        K = tr.P @ H.T @ S_inv
        tr.x = tr.x + K @ innov
        tr.P = (np.eye(4) - K @ H) @ tr.P
        tr.hits += 1
        tr.miss = 0
        return tr

    def spawn_tracks_from_unassigned(self, zs, assigned_flags):
        for i, z in enumerate(zs):
            if assigned_flags[i]:
                continue
            # birth with probability threshold
            if np.random.rand() < self.p_birth:
                x0 = np.array([z[0], z[1], 0.0, 0.0], dtype=float)
                P0 = np.diag([1.0, 1.0, 2.0, 2.0])
                self.tracks.append(Track(self.next_id, x0, P0))
                self.next_id += 1

    def prune(self):
        out = []
        for t in self.tracks:
            confirmed = (t.hits >= self.m_confirm) or (t.age >= self.n_window and t.hits >= max(1, self.m_confirm-1))
            if t.miss > self.max_miss:
                continue
            out.append(t)
        self.tracks = out

    def on_meas(self, msg: PoseArray):
        # Extract measurements
        zs = []
        for p in msg.poses:
            zs.append(np.array([p.position.x, p.position.y], dtype=float))
        zs = zs if zs else []
        now = time.time()
        dt = max(1e-3, now - self.last_t)
        self.last_t = now

        # 1) Predict all tracks
        for t in self.tracks:
            self.predict(t, dt)

        # 2) Gating per track, compute JPDA updates
        assigned = [False]*len(zs)
        for t in self.tracks:
            idxs, d2s = self.gating(t, zs)
            if idxs:
                # mark as assigned if has any gated measurement
                for i in idxs:
                    assigned[i] = True
                self.jpda_update(t, zs, idxs)
            else:
                t.miss += 1

        # 3) Birth new tracks from unassigned measurements (probabilistic)
        self.spawn_tracks_from_unassigned(zs, assigned)

        # 4) Prune dead tracks
        self.prune()

        # 5) Publish
        self.publish_markers()
        self.publish_states()

    def publish_markers(self):
        ma = MarkerArray()
        tnow = self.get_clock().now().to_msg()
        for t in self.tracks:
            m = Marker()
            m.header.stamp = tnow
            m.header.frame_id = 'map'
            m.ns = 'tracks'
            m.id = t.id
            m.type = Marker.ARROW
            m.action = Marker.ADD
            m.pose.position.x = float(t.x[0])
            m.pose.position.y = float(t.x[1])
            m.pose.position.z = 0.0
            # orientation from velocity
            yaw = math.atan2(float(t.x[3]), float(t.x[2])) if (abs(t.x[2])+abs(t.x[3]))>1e-3 else 0.0
            cy = math.cos(yaw*0.5); sy = math.sin(yaw*0.5)
            m.pose.orientation.z = sy
            m.pose.orientation.w = cy
            m.scale.x = 0.6  # shaft length
            m.scale.y = 0.05 # shaft diameter
            m.scale.z = 0.05 # head diameter
            m.color.r = 0.1; m.color.g = 0.9; m.color.b = 0.1; m.color.a = 1.0
            ma.markers.append(m)
        self.pub_mark.publish(ma)

    def publish_states(self):
        states = []
        for t in self.tracks:
            states.append({
                'id': int(t.id),
                'x': [float(v) for v in t.x.tolist()],
                'P_diag': [float(v) for v in np.diag(t.P).tolist()],
                'age': int(t.age),
                'hits': int(t.hits),
                'miss': int(t.miss),
            })
        self.pub_state.publish(String(data=json.dumps({'tracks': states})))

def main():
    rclpy.init()
    node = EKFJPDA()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
