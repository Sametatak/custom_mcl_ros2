#!/usr/bin/env python3

import math
from typing import Optional

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Empty


class Emcl2IcpSupervisorNode(Node):
    def __init__(self):
        super().__init__('emcl2_icp_supervisor')

        self.icp_score_topic = self.declare_parameter(
            'icp_score_topic', '/localization/als/icp_score').value
        self.alpha_topic = self.declare_parameter('alpha_topic', '/alpha').value
        self.initialpose_topic = self.declare_parameter(
            'initialpose_topic', '/initialpose').value
        self.mcl_pose_topic = self.declare_parameter(
            'mcl_pose_topic', '/mcl_pose').value
        self.reset_service_name = self.declare_parameter(
            'reset_service_name', '/global_localization').value
        status_topic = self.declare_parameter(
            'status_topic', '/localization/emcl2/status').value
        is_localized_topic = self.declare_parameter(
            'is_localized_topic', '/localization/emcl2/is_localized').value

        self.good_icp_score = float(self.declare_parameter(
            'good_icp_score', 0.62).value)
        self.good_alpha = float(self.declare_parameter(
            'good_alpha', 0.70).value)
        self.rejected_zone_good_icp_score = float(self.declare_parameter(
            'rejected_zone_good_icp_score', 0.58).value)
        self.rejected_zone_good_alpha = float(self.declare_parameter(
            'rejected_zone_good_alpha', 0.82).value)
        self.recovered_stable_sec = float(self.declare_parameter(
            'recovered_stable_sec', 3.0).value)
        self.local_search_timeout_sec = float(self.declare_parameter(
            'local_search_timeout_sec', 15.0).value)
        self.reset_cooldown_sec = float(self.declare_parameter(
            'reset_cooldown_sec', 20.0).value)
        self.retry_reset_timeout_sec = float(self.declare_parameter(
            'retry_reset_timeout_sec', 4.0).value)
        self.rejected_pose_radius_m = float(self.declare_parameter(
            'rejected_pose_radius_m', 0.75).value)
        self.max_rejected_poses = int(self.declare_parameter(
            'max_rejected_poses', 8).value)
        self.max_reset_burst = int(self.declare_parameter(
            'max_reset_burst', 4).value)
        self.startup_grace_sec = float(self.declare_parameter(
            'startup_grace_sec', 3.0).value)
        self.invalid_score_is_bad = bool(self.declare_parameter(
            'invalid_score_is_bad', True).value)
        self.timer_period_sec = float(self.declare_parameter(
            'timer_period_sec', 0.5).value)

        self.status_pub = self.create_publisher(String, status_topic, 10)
        self.is_localized_pub = self.create_publisher(Bool, is_localized_topic, 10)

        self.create_subscription(
            Float32, self.icp_score_topic, self.icp_score_callback, 10)
        self.create_subscription(Float32, self.alpha_topic, self.alpha_callback, 10)
        self.create_subscription(
            PoseWithCovarianceStamped,
            self.mcl_pose_topic,
            self.mcl_pose_callback,
            10)
        self.create_subscription(
            PoseWithCovarianceStamped,
            self.initialpose_topic,
            self.initialpose_callback,
            10)

        self.reset_client = self.create_client(Empty, self.reset_service_name)

        now = self.get_clock().now()
        self.local_search_start = now
        self.good_since: Optional[rclpy.time.Time] = None
        self.last_reset_time: Optional[rclpy.time.Time] = None
        self.rejected_poses = []
        self.current_pose = None
        self.reset_burst_count = 0
        self.last_icp_score = -1.0
        self.last_alpha = -1.0
        self.status = 'LOCAL_SEARCH'
        self.last_status_line = ''

        self.timer = self.create_timer(self.timer_period_sec, self.timer_callback)
        self.get_logger().info('EMCL2 ICP supervisor started')

    def icp_score_callback(self, msg: Float32):
        self.last_icp_score = float(msg.data)

    def alpha_callback(self, msg: Float32):
        self.last_alpha = float(msg.data)

    def mcl_pose_callback(self, msg: PoseWithCovarianceStamped):
        self.current_pose = msg.pose.pose

    def initialpose_callback(self, _msg: PoseWithCovarianceStamped):
        self.local_search_start = self.get_clock().now()
        self.good_since = None
        self.rejected_poses = []
        self.reset_burst_count = 0
        self.status = 'LOCAL_SEARCH'
        self.publish_status('initialpose received')

    def timer_callback(self):
        now = self.get_clock().now()
        was_localized = self.status == 'LOCALIZED'
        score_good = self.score_is_good()

        if score_good:
            if self.good_since is None:
                self.good_since = now
            good_duration = seconds_between(self.good_since, now)
            if good_duration >= self.recovered_stable_sec:
                self.status = 'LOCALIZED'
                self.reset_burst_count = 0
                self.publish_status('score stable')
                return
            self.status = 'VERIFYING'
            self.publish_status('waiting stable score')
            return

        self.good_since = None

        if was_localized:
            self.local_search_start = now
            self.status = 'LOCAL_SEARCH'
            self.publish_status('localized health check failed')
            return

        elapsed = seconds_between(self.local_search_start, now)
        if elapsed < self.startup_grace_sec:
            self.status = 'LOCAL_SEARCH'
            self.publish_status('startup grace')
            return

        if elapsed < self.local_search_timeout_sec:
            self.status = 'LOCAL_SEARCH'
            self.publish_status('trying local search')
            return

        if self.returned_to_rejected_pose():
            if self.reset_burst_count < self.max_reset_burst:
                reset_elapsed = seconds_between(self.last_reset_time, now) \
                    if self.last_reset_time is not None else self.retry_reset_timeout_sec
                if reset_elapsed >= self.retry_reset_timeout_sec:
                    self.call_global_reset(now, 'returned to rejected pose')
                    return
            self.reset_burst_count = 0
            self.local_search_start = now
            self.last_reset_time = now
            self.status = 'RESET_BURST_EXHAUSTED'
            self.publish_status('released rejected pose after max burst')
            return

        if self.in_reset_cooldown(now):
            self.status = 'RESET_COOLDOWN'
            self.publish_status('cooldown')
            return

        self.call_global_reset(now, 'local search timeout')

    def score_is_good(self) -> bool:
        if not math.isfinite(self.last_icp_score) or self.last_icp_score < 0.0:
            return False if self.invalid_score_is_bad else True

        if self.in_rejected_zone():
            return (
                self.last_icp_score >= self.rejected_zone_good_icp_score and
                self.last_alpha >= self.rejected_zone_good_alpha)

        return (
            self.last_icp_score >= self.good_icp_score and
            self.last_alpha >= self.good_alpha)

    def in_reset_cooldown(self, now) -> bool:
        if self.last_reset_time is None:
            return False
        return seconds_between(self.last_reset_time, now) < self.reset_cooldown_sec

    def returned_to_rejected_pose(self) -> bool:
        return self.in_rejected_zone()

    def in_rejected_zone(self) -> bool:
        return self.rejected_zone_match() is not None

    def rejected_zone_match(self):
        if self.current_pose is None:
            return None
        for rejected in self.rejected_poses:
            if pose_distance(self.current_pose, rejected['pose']) <= self.rejected_pose_radius_m:
                return rejected
        return None

    def call_global_reset(self, now, reason: str):
        if not self.reset_client.service_is_ready():
            self.reset_client.wait_for_service(timeout_sec=0.1)

        if not self.reset_client.service_is_ready():
            self.status = 'RESET_SERVICE_MISSING'
            self.publish_status('service unavailable')
            return

        if self.current_pose is not None:
            self.add_rejected_pose(self.current_pose)
        self.reset_client.call_async(Empty.Request())
        self.last_reset_time = now
        self.local_search_start = now
        self.good_since = None
        self.reset_burst_count += 1
        self.status = 'GLOBAL_RESET'
        self.publish_status(reason)

    def add_rejected_pose(self, pose):
        match = self.rejected_zone_match()
        if match is not None:
            match['count'] += 1
            match['pose'] = pose
            return
        self.rejected_poses.append({'pose': pose, 'count': 1})
        if len(self.rejected_poses) > self.max_rejected_poses:
            self.rejected_poses.pop(0)

    def publish_status(self, reason: str):
        localized = self.status == 'LOCALIZED'

        bool_msg = Bool()
        bool_msg.data = localized
        self.is_localized_pub.publish(bool_msg)

        line = (
            f'status={self.status} '
            f'icp={self.last_icp_score:.3f} '
            f'alpha={self.last_alpha:.3f} '
            f'good_icp={self.good_icp_score:.2f} '
            f'good_alpha={self.good_alpha:.2f} '
            f'rejected={len(self.rejected_poses)} '
            f'in_rejected={str(self.in_rejected_zone()).upper()} '
            f'burst={self.reset_burst_count}/{self.max_reset_burst} '
            f'localized={str(localized).upper()} '
            f'reason="{reason}"')
        msg = String()
        msg.data = line
        self.status_pub.publish(msg)

        if line != self.last_status_line:
            self.get_logger().info(line)
            self.last_status_line = line


def seconds_between(start, end) -> float:
    return (end - start).nanoseconds / 1e9


def pose_distance(first, second) -> float:
    return math.hypot(
        first.position.x - second.position.x,
        first.position.y - second.position.y)


def main(args=None):
    rclpy.init(args=args)
    node = Emcl2IcpSupervisorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
