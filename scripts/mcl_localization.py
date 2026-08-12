#!/usr/bin/env python3
"""极简粒子滤波定位 (MCL) —— 学习用，对照 nav2 的 amcl。
输入: /map /scan /odom
输出: /mcl_particles (MarkerArray, map 系) /mcl_pose /mcl_stats
不广播 TF, 不与 amcl 冲突, 可并行跑对比。
"""
import sys
import math

import numpy as np
import rclpy
from rclpy.node import Node
from scipy.ndimage import distance_transform_edt

from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseWithCovarianceStamped
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import Header, ColorRGBA
from rclpy.qos import QoSProfile, DurabilityPolicy

# map 是 TRANSIENT_LOCAL 持久化发布, 必须用相同 durable 订阅才能收到已发过的地图
MAP_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class MCLNode(Node):
    def __init__(self):
        super().__init__('mcl_learner')
        self.declare_parameter('num_particles', 1500)
        self.declare_parameter('sigma_hit', 0.15)
        self.declare_parameter('beam_stride', 4)
        self.declare_parameter('init_x', 0.0)
        self.declare_parameter('init_y', 0.0)
        self.declare_parameter('init_yaw', 0.0)
        self.declare_parameter('global_init', False)

        self.N = self.get_parameter('num_particles').value
        self.sigma_hit = self.get_parameter('sigma_hit').value
        self.stride = self.get_parameter('beam_stride').value
        self.use_global_init = self.get_parameter('global_init').value

        # 地图 / 距离场缓存
        self.dist = None      # 每格到最近障碍物的距离 (米)
        self.map_info = None

        # 粒子状态 (N,3): x, y, yaw
        self.particles = None
        self.weights = np.ones(self.N) / self.N
        self.initialized = False

        # 里程计运动模型: 记录上一次位姿算增量
        self.prev_odom = None

        # 话题
        self.map_sub = self.create_subscription(OccupancyGrid, '/map', self.map_cb, MAP_QOS)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/mcl_particles', 10)
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/mcl_pose', 10)
        self.stats_pub = self.create_publisher(Odometry, '/mcl_stats', 10)

        self.get_logger().info(f'MCL ready: N={self.N} sigma={self.sigma_hit} stride={self.stride}')

    # ---------- 地图预处理 ----------
    def map_cb(self, msg: OccupancyGrid):
        info = msg.info
        occ = np.asarray(msg.data, dtype=np.int8).reshape(info.height, info.width)
        # 占用(>=65)当障碍, 未知当可通行
        obstacle = occ > 65
        # 距离变换: 每格到最近障碍物的格子数, 再乘分辨率成米
        cells = distance_transform_edt(~obstacle, sampling=1.0)
        self.dist = cells * info.resolution
        self.map_info = info
        self.get_logger().info(
            f'map {info.width}x{info.height} res={info.resolution} origin=({info.origin.position.x:.2f},{info.origin.position.y:.2f})')
        # 地图到了就初始化粒子
        if not self.initialized:
            self._init_particles()

    def _init_particles(self):
        info = self.map_info
        res = info.resolution
        if self.use_global_init:
            # 全图 free space 均匀撒点
            occ = self.dist / res  # 恢复成格子数
            free = self.dist > 0.25  # 离障碍物 >25cm 的可通行格
            ys, xs = np.where(free)
            idx = np.random.choice(len(xs), self.N)
            px = info.origin.position.x + (xs[idx] + 0.5) * res
            py = info.origin.position.y + (ys[idx] + 0.5) * res
            pyaw = np.random.uniform(-np.pi, np.pi, self.N)
        else:
            # 在给定初始位姿附近撒点 (高斯)
            ix = self.get_parameter('init_x').value
            iy = self.get_parameter('init_y').value
            iyaw = self.get_parameter('init_yaw').value
            px = np.random.normal(ix, 0.3, self.N)
            py = np.random.normal(iy, 0.3, self.N)
            pyaw = np.random.normal(iyaw, 0.1, self.N)
        self.particles = np.stack([px, py, pyaw], axis=1)
        self.weights = np.ones(self.N) / self.N
        self.initialized = True
        self.get_logger().info(f'particles initialized ({self.N})')

    # ---------- 运动模型 ----------
    def odom_cb(self, msg: Odometry):
        if not self.initialized or self.prev_odom is None:
            self.prev_odom = msg
            return
        prev, cur = self.prev_odom, msg
        # 里程计增量 (odom 系)
        dx = cur.pose.pose.position.x - prev.pose.pose.position.x
        dy = cur.pose.pose.position.y - prev.pose.pose.position.y
        dyaw = self._yaw(cur.pose.pose.orientation) - self._yaw(prev.pose.pose.orientation)
        self.prev_odom = cur
        if dx == 0 and dy == 0 and dyaw == 0:
            return

        # 噪声与位移成正比
        n1 = 0.2 * abs(dx) + 0.1 * (abs(dy) + abs(dyaw))
        n2 = 0.2 * abs(dy) + 0.1 * (abs(dx) + abs(dyaw))
        n3 = 0.2 * abs(dyaw) + 0.1 * (abs(dx) + abs(dy))
        noise_x = np.random.normal(0, max(n1, 1e-4), self.N)
        noise_y = np.random.normal(0, max(n2, 1e-4), self.N)
        noise_yaw = np.random.normal(0, max(n3, 1e-4), self.N)

        th = self.particles[:, 2]
        # 旋转到每个粒子的自身坐标系
        self.particles[:, 0] += dx * np.cos(th) - dy * np.sin(th) + noise_x
        self.particles[:, 1] += dx * np.sin(th) + dy * np.cos(th) + noise_y
        self.particles[:, 2] += dyaw + noise_yaw

    # ---------- 观测模型 + 滤波 ----------
    def scan_cb(self, msg: LaserScan):
        if not self.initialized or self.dist is None:
            return
        info = self.map_info
        res = info.resolution

        # 抽取部分光束 (stride), 过滤无效距离
        n_beams = len(msg.ranges)
        inds = np.arange(0, n_beams, self.stride)
        r = np.asarray(msg.ranges, dtype=np.float64)[inds]
        a = msg.angle_min + inds * msg.angle_increment
        ok = np.isfinite(r) & (r > msg.range_min) & (r < msg.range_max)
        r, a = r[ok], a[ok]
        if len(r) == 0:
            return
        # 激光点相对车体坐标
        lx = r * np.cos(a)
        ly = r * np.sin(a)

        # 每个粒子把激光点投到地图系, 查距离场
        th = self.particles[:, 2]
        P = self.particles
        wx = P[:, 0][:, None] + lx[None, :] * np.cos(th[:, None]) - ly[None, :] * np.sin(th[:, None])
        wy = P[:, 1][:, None] + lx[None, :] * np.sin(th[:, None]) + ly[None, :] * np.cos(th[:, None])
        col = np.round((wx - info.origin.position.x) / res).astype(int)
        row = np.round((wy - info.origin.position.y) / res).astype(int)
        h, w = self.dist.shape
        valid = (col >= 0) & (col < w) & (row >= 0) & (row < h)
        d = np.full((self.N, len(r)), 2.0, dtype=np.float64)  # 出界罚大距离
        d[valid] = self.dist[row[valid], col[valid]]

        # 似然: 高斯在最近障碍距离上, 越贴墙越高
        ll = -(d ** 2) / (2 * self.sigma_hit ** 2)
        logw = ll.sum(axis=1)
        logw -= logw.max()  # 数值稳定
        self.weights = np.exp(logw)
        s = self.weights.sum()
        if s == 0:
            return
        self.weights /= s

        # 低方差重采样 (Systematic Resampling)
        self._resample()
        self._publish(msg.header.stamp)

    def _resample(self):
        w = self.weights
        cum = np.cumsum(w)
        cum[-1] = 1.0
        u = (np.random.random() + np.arange(self.N)) / self.N
        idx = np.searchsorted(cum, u, side='right')
        self.particles = self.particles[idx].copy()
        self.weights = np.full(self.N, 1.0 / self.N)

    # ---------- 输出: 估计位姿 / 粒子云 / 统计 ----------
    def _publish(self, stamp):
        # 加权均值 (yaw 处理环)
        w = self.weights
        px, py, pyaw = self.particles.T
        sx = w @ px
        sy = w @ py
        syaw = math.atan2(w @ np.sin(pyaw), w @ np.cos(pyaw))
        cov = np.cov(self.particles.T, aweights=w)  # (3,3)

        # 粒子云 (单个 POINTS marker, 按权重大小缩放)
        from geometry_msgs.msg import Point
        ma = MarkerArray()
        m = Marker()
        m.header = Header(frame_id='map', stamp=stamp)
        m.type = Marker.POINTS
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = 0.06
        m.color = ColorRGBA(r=0.2, g=1.0, b=0.2, a=0.8)
        m.points = [Point(x=float(x), y=float(y), z=0.0) for x, y in self.particles[:, :2]]
        ma.markers = [m]
        self.marker_pub.publish(ma)

        # 估计位姿
        pose = PoseWithCovarianceStamped()
        pose.header = Header(frame_id='map', stamp=stamp)
        pose.pose.pose.position.x = sx
        pose.pose.pose.position.y = sy
        pose.pose.pose.orientation.z = math.sin(syaw / 2)
        pose.pose.pose.orientation.w = math.cos(syaw / 2)
        flat = np.zeros(36)
        flat[0] = cov[0, 0]
        flat[7] = cov[1, 1]
        flat[35] = cov[2, 2]
        pose.pose.covariance = flat
        self.pose_pub.publish(pose)

        # 统计
        st = Odometry()
        st.header = Header(frame_id='map', stamp=stamp)
        st.pose.pose.position.x = sx
        st.pose.pose.position.y = sy
        st.pose.pose.orientation.z = math.sin(syaw / 2)
        st.pose.pose.orientation.w = math.cos(syaw / 2)
        st.pose.covariance[0] = float(math.sqrt(cov[0, 0]))
        st.pose.covariance[1] = float(math.sqrt(cov[1, 1]))
        st.pose.covariance[2] = float(math.sqrt(cov[2, 2]))
        st.pose.covariance[3] = float(1.0 / (self.weights @ self.weights))  # N_eff
        self.stats_pub.publish(st)

        self.get_logger().info(
            f'pos=({sx:.3f},{sy:.3f},{math.degrees(syaw):.1f}°) '
            f'std=({math.sqrt(cov[0,0]):.3f},{math.sqrt(cov[1,1]):.3f},{math.sqrt(cov[2,2]):.2f}rad) '
            f'Neff={1.0/(self.weights@self.weights):.0f}/{self.N}')

    @staticmethod
    def _yaw(q):
        return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def main():
    rclpy.init(args=sys.argv)
    node = MCLNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
