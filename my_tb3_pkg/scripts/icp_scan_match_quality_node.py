#!/usr/bin/env python3

import math
from collections import defaultdict
from typing import Dict, List, Optional, Tuple

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32, Int32, String
from std_srvs.srv import Empty
import tf2_ros


class IcpScanMatchQualityNode(Node):
    def __init__(self):
        super().__init__('icp_scan_match_quality')

        self.map_topic = self.declare_parameter('map_topic', '/map').value
        self.scan_topic = self.declare_parameter('scan_topic', '/scan').value
        self.target_frame = self.declare_parameter('target_frame', 'map').value

        self.score_topic = self.declare_parameter(
            'score_topic', '/localization/als/icp_score').value
        self.raw_score_topic = self.declare_parameter(
            'raw_score_topic', '/localization/als/icp_raw_score').value
        self.rmse_topic = self.declare_parameter(
            'rmse_topic', '/localization/als/icp_rmse').value
        self.inlier_ratio_topic = self.declare_parameter(
            'inlier_ratio_topic', '/localization/als/icp_inlier_ratio').value
        self.correction_translation_topic = self.declare_parameter(
            'correction_translation_topic',
            '/localization/als/icp_correction_translation').value
        self.correction_yaw_topic = self.declare_parameter(
            'correction_yaw_topic', '/localization/als/icp_correction_yaw').value
        self.converged_topic = self.declare_parameter(
            'converged_topic', '/localization/als/icp_converged').value
        self.valid_points_topic = self.declare_parameter(
            'valid_points_topic', '/localization/als/icp_valid_points').value
        self.score_valid_topic = self.declare_parameter(
            'score_valid_topic', '/localization/als/icp_score_valid').value
        self.metrics_topic = self.declare_parameter(
            'metrics_topic', '/localization/als/icp_metrics').value
        self.is_localized_topic = self.declare_parameter(
            'is_localized_topic', '/localization/emcl2/is_localized').value
        self.trigger_service_name = self.declare_parameter(
            'trigger_icp_check_service',
            '/localization/als/run_icp_check').value

        self.occupied_threshold = int(self.declare_parameter(
            'occupied_threshold', 65).value)
        self.min_range = float(self.declare_parameter('min_range', 0.12).value)
        self.max_range = float(self.declare_parameter('max_range', 5.0).value)
        self.max_range_margin = float(self.declare_parameter(
            'max_range_margin', 0.05).value)
        self.scan_stride = max(
            1, int(self.declare_parameter('scan_stride', 2).value))
        self.max_scan_points = max(
            20, int(self.declare_parameter('max_scan_points', 360).value))
        self.max_iterations = max(
            1, int(self.declare_parameter('max_iterations', 12).value))
        self.nearest_search_radius = float(self.declare_parameter(
            'nearest_search_radius', 0.18).value)
        self.inlier_distance = float(self.declare_parameter(
            'inlier_distance', 0.10).value)
        self.min_correspondences = max(
            3, int(self.declare_parameter('min_correspondences', 30).value))
        self.min_valid_scan_points = max(
            3, int(self.declare_parameter('min_valid_scan_points', 60).value))
        self.convergence_translation_epsilon = float(self.declare_parameter(
            'convergence_translation_epsilon', 0.002).value)
        self.convergence_rotation_epsilon = float(self.declare_parameter(
            'convergence_rotation_epsilon', 0.002).value)
        self.rmse_score_scale = float(self.declare_parameter(
            'rmse_score_scale', 0.12).value)
        self.soft_score_sigma = float(self.declare_parameter(
            'soft_score_sigma', 0.12).value)
        self.good_score_threshold = float(self.declare_parameter(
            'good_score_threshold', 0.75).value)
        self.smoothing_alpha = float(self.declare_parameter(
            'smoothing_alpha', 0.25).value)
        self.invalid_hold_sec = float(self.declare_parameter(
            'invalid_hold_sec', 2.0).value)
        self.tf_timeout_sec = float(self.declare_parameter(
            'tf_timeout_sec', 0.1).value)
        self.print_period_sec = float(self.declare_parameter(
            'terminal_print_period_sec', 1.0).value)
        self.active_compute_period_sec = float(self.declare_parameter(
            'active_compute_period_sec', 0.5).value)
        self.localized_compute_period_sec = float(self.declare_parameter(
            'localized_compute_period_sec', 8.0).value)

        self.map_msg: Optional[OccupancyGrid] = None
        self.map_points = np.empty((0, 2), dtype=np.float64)
        self.spatial_index: Dict[Tuple[int, int], List[int]] = {}
        self.index_cell_size = max(self.nearest_search_radius, 1e-3)
        self.origin_x = 0.0
        self.origin_y = 0.0
        self.origin_yaw = 0.0
        self.smoothed_score = -1.0
        self.last_valid_score_time: Optional[Time] = None
        self.last_compute_time: Optional[Time] = None
        self.last_print_time: Optional[Time] = None
        self.last_tf_warn_time: Optional[Time] = None
        self.is_localized = False
        self.force_next_check = True

        map_qos = QoSProfile(depth=1)
        map_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        map_qos.reliability = ReliabilityPolicy.RELIABLE

        scan_qos = QoSProfile(depth=10)
        scan_qos.reliability = ReliabilityPolicy.BEST_EFFORT

        self.score_pub = self.create_publisher(Float32, self.score_topic, 10)
        self.raw_score_pub = self.create_publisher(Float32, self.raw_score_topic, 10)
        self.rmse_pub = self.create_publisher(Float32, self.rmse_topic, 10)
        self.inlier_ratio_pub = self.create_publisher(
            Float32, self.inlier_ratio_topic, 10)
        self.correction_translation_pub = self.create_publisher(
            Float32, self.correction_translation_topic, 10)
        self.correction_yaw_pub = self.create_publisher(
            Float32, self.correction_yaw_topic, 10)
        self.converged_pub = self.create_publisher(
            Bool, self.converged_topic, 10)
        self.valid_points_pub = self.create_publisher(
            Int32, self.valid_points_topic, 10)
        self.score_valid_pub = self.create_publisher(
            Bool, self.score_valid_topic, 10)
        self.metrics_pub = self.create_publisher(String, self.metrics_topic, 10)

        self.create_subscription(
            OccupancyGrid, self.map_topic, self.map_callback, map_qos)
        self.create_subscription(
            LaserScan, self.scan_topic, self.scan_callback, scan_qos)
        self.create_subscription(
            Bool, self.is_localized_topic, self.localized_callback, 10)
        self.create_service(
            Empty, self.trigger_service_name, self.trigger_icp_check_callback)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.get_logger().info('ICP scan-match quality node started')

    def localized_callback(self, msg: Bool):
        localized = bool(msg.data)
        if localized != self.is_localized:
            self.force_next_check = True
        self.is_localized = localized

    def trigger_icp_check_callback(self, _request, response):
        self.force_next_check = True
        self.get_logger().info('Manual ICP health check requested')
        return response

    def map_callback(self, msg: OccupancyGrid):
        self.map_msg = msg
        self.origin_x = msg.info.origin.position.x
        self.origin_y = msg.info.origin.position.y
        self.origin_yaw = yaw_from_quaternion(msg.info.origin.orientation)
        self.map_points = self.occupied_cells_to_points(msg)
        self.spatial_index = self.build_spatial_index(self.map_points)
        self.get_logger().info(
            f'Loaded {len(self.map_points)} occupied map points for ICP')

    def occupied_cells_to_points(self, msg: OccupancyGrid) -> np.ndarray:
        points = []
        cos_yaw = math.cos(self.origin_yaw)
        sin_yaw = math.sin(self.origin_yaw)

        for gy in range(msg.info.height):
            row = gy * msg.info.width
            for gx in range(msg.info.width):
                if msg.data[row + gx] < self.occupied_threshold:
                    continue
                local_x = (gx + 0.5) * msg.info.resolution
                local_y = (gy + 0.5) * msg.info.resolution
                mx = self.origin_x + cos_yaw * local_x - sin_yaw * local_y
                my = self.origin_y + sin_yaw * local_x + cos_yaw * local_y
                points.append((mx, my))

        if not points:
            return np.empty((0, 2), dtype=np.float64)
        return np.asarray(points, dtype=np.float64)

    def build_spatial_index(self, points: np.ndarray):
        index = defaultdict(list)
        for i, point in enumerate(points):
            index[self.index_key(point[0], point[1])].append(i)
        return dict(index)

    def scan_callback(self, msg: LaserScan):
        now = self.get_clock().now()
        if not self.should_compute(now):
            return
        self.last_compute_time = now
        self.force_next_check = False

        if self.map_msg is None or len(self.map_points) == 0:
            self.publish_result(
                -1.0, -1.0, 0.0, 0.0, 0.0, False, 0, 0, False, 'NO_MAP')
            return

        transform = self.lookup_scan_transform(msg)
        if transform is None:
            self.publish_result(
                -1.0, -1.0, 0.0, 0.0, 0.0, False, 0, 0, False, 'NO_TF')
            return

        source = self.scan_to_map_points(msg, transform)
        if len(source) < self.min_valid_scan_points:
            self.publish_result(
                -1.0,
                -1.0,
                0.0,
                0.0,
                0.0,
                False,
                0,
                len(source),
                False,
                'LOW_SCAN_DENSITY')
            return

        result = self.run_icp(source)
        raw_score = normalized_score(
            result.rmse,
            result.inlier_ratio,
            result.soft_score,
            self.rmse_score_scale)
        score_valid = (
            raw_score >= 0.0 and
            result.correspondences >= self.min_correspondences)
        if not score_valid:
            status = 'LOW_CORRESPONDENCE'
        else:
            status = 'AUTO'

        self.publish_result(
            raw_score,
            result.rmse,
            result.inlier_ratio,
            result.correction_translation,
            result.correction_yaw,
            result.converged,
            result.correspondences,
            len(source),
            score_valid,
            status)

    def should_compute(self, now: Time) -> bool:
        if self.force_next_check or self.last_compute_time is None:
            return True

        period = (
            self.localized_compute_period_sec
            if self.is_localized
            else self.active_compute_period_sec)
        if period <= 0.0:
            return True

        return (now - self.last_compute_time).nanoseconds >= period * 1e9

    def scan_to_map_points(self, msg: LaserScan, transform) -> np.ndarray:
        tx = transform.transform.translation.x
        ty = transform.transform.translation.y
        yaw = yaw_from_quaternion(transform.transform.rotation)
        cos_yaw = math.cos(yaw)
        sin_yaw = math.sin(yaw)

        points = []
        angle = msg.angle_min
        for i, distance in enumerate(msg.ranges):
            if i % self.scan_stride == 0 and self.range_is_valid(distance, msg):
                lx = distance * math.cos(angle)
                ly = distance * math.sin(angle)
                mx = tx + cos_yaw * lx - sin_yaw * ly
                my = ty + sin_yaw * lx + cos_yaw * ly
                points.append((mx, my))
                if len(points) >= self.max_scan_points:
                    break
            angle += msg.angle_increment

        if not points:
            return np.empty((0, 2), dtype=np.float64)
        return np.asarray(points, dtype=np.float64)

    def run_icp(self, source: np.ndarray):
        current = source.copy()
        total_r = np.eye(2)
        total_t = np.zeros(2)
        last_rmse = float('inf')
        converged = False
        correspondences = 0
        inlier_ratio = 0.0
        soft_score = 0.0

        for _ in range(self.max_iterations):
            src_corr, tgt_corr, distances = self.find_correspondences(current)
            correspondences = len(distances)
            if correspondences < self.min_correspondences:
                break

            delta_r, delta_t = best_fit_transform(src_corr, tgt_corr)
            current = (delta_r @ current.T).T + delta_t
            total_r = delta_r @ total_r
            total_t = delta_r @ total_t + delta_t

            rmse = float(np.sqrt(np.mean(np.square(distances))))
            inlier_ratio = float(np.count_nonzero(
                distances <= self.inlier_distance) / len(source))
            soft_score = self.soft_score_from_distances(distances, len(source))

            step_translation = float(np.linalg.norm(delta_t))
            step_yaw = abs(yaw_from_rotation_matrix(delta_r))
            if (
                abs(last_rmse - rmse) < 1e-4 and
                step_translation < self.convergence_translation_epsilon and
                step_yaw < self.convergence_rotation_epsilon
            ):
                converged = True
                last_rmse = rmse
                break
            last_rmse = rmse

        final_corr = self.find_correspondences(current)
        final_distances = final_corr[2]
        if len(final_distances) >= self.min_correspondences:
            correspondences = len(final_distances)
            last_rmse = self.penalized_rmse(final_distances, len(source))
            inlier_ratio = float(np.count_nonzero(
                final_distances <= self.inlier_distance) / len(source))
            soft_score = self.soft_score_from_distances(final_distances, len(source))

        correction_translation = float(np.linalg.norm(total_t))
        correction_yaw = abs(yaw_from_rotation_matrix(total_r))
        return IcpResult(
            rmse=last_rmse if math.isfinite(last_rmse) else -1.0,
            inlier_ratio=inlier_ratio,
            soft_score=soft_score,
            correction_translation=correction_translation,
            correction_yaw=correction_yaw,
            correspondences=correspondences,
            converged=converged)

    def penalized_rmse(self, distances: np.ndarray, source_count: int) -> float:
        miss_count = max(0, source_count - len(distances))
        if source_count <= 0:
            return -1.0
        squared_sum = float(np.sum(np.square(distances)))
        squared_sum += miss_count * (self.nearest_search_radius ** 2)
        return math.sqrt(squared_sum / source_count)

    def soft_score_from_distances(self, distances: np.ndarray, source_count: int) -> float:
        if source_count <= 0 or len(distances) == 0:
            return 0.0
        sigma_sq = max(self.soft_score_sigma * self.soft_score_sigma, 1e-9)
        soft_hits = np.exp(-np.square(distances) / (2.0 * sigma_sq))
        return float(np.sum(soft_hits) / source_count)

    def find_correspondences(self, source: np.ndarray):
        src = []
        tgt = []
        distances = []

        radius_sq = self.nearest_search_radius * self.nearest_search_radius
        for point in source:
            nearest = self.nearest_map_point(point[0], point[1], radius_sq)
            if nearest is None:
                continue
            target_point, distance_sq = nearest
            src.append(point)
            tgt.append(target_point)
            distances.append(math.sqrt(distance_sq))

        if not src:
            return (
                np.empty((0, 2), dtype=np.float64),
                np.empty((0, 2), dtype=np.float64),
                np.empty((0,), dtype=np.float64))

        return (
            np.asarray(src, dtype=np.float64),
            np.asarray(tgt, dtype=np.float64),
            np.asarray(distances, dtype=np.float64))

    def nearest_map_point(self, x: float, y: float, radius_sq: float):
        key_x, key_y = self.index_key(x, y)
        best_point = None
        best_dist_sq = radius_sq

        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                for index in self.spatial_index.get((key_x + dx, key_y + dy), []):
                    point = self.map_points[index]
                    dist_sq = float((point[0] - x) ** 2 + (point[1] - y) ** 2)
                    if dist_sq <= best_dist_sq:
                        best_dist_sq = dist_sq
                        best_point = point

        if best_point is None:
            return None
        return best_point, best_dist_sq

    def index_key(self, x: float, y: float) -> Tuple[int, int]:
        return (
            int(math.floor(x / self.index_cell_size)),
            int(math.floor(y / self.index_cell_size)))

    def range_is_valid(self, distance: float, msg: LaserScan) -> bool:
        upper_range = min(msg.range_max, self.max_range)
        if self.max_range_margin > 0.0 and distance >= upper_range - self.max_range_margin:
            return False
        return (
            math.isfinite(distance) and
            distance >= max(msg.range_min, self.min_range) and
            distance < upper_range)

    def publish_result(
        self,
        raw_score: float,
        rmse: float,
        inlier_ratio: float,
        correction_translation: float,
        correction_yaw: float,
        converged: bool,
        correspondences: int,
        valid_points: int,
        score_valid: bool,
        status: str,
    ):
        filtered_score = self.filtered_score(raw_score, score_valid)
        if status == 'AUTO':
            status = 'GOOD' if filtered_score >= self.good_score_threshold else 'WEAK'
            if filtered_score < 0.0 or filtered_score < 0.35:
                status = 'BAD'

        self.publish_float(self.score_pub, filtered_score)
        self.publish_float(self.raw_score_pub, raw_score)
        self.publish_float(self.rmse_pub, rmse)
        self.publish_float(self.inlier_ratio_pub, inlier_ratio)
        self.publish_float(self.correction_translation_pub, correction_translation)
        self.publish_float(self.correction_yaw_pub, correction_yaw)

        converged_msg = Bool()
        converged_msg.data = bool(converged)
        self.converged_pub.publish(converged_msg)

        valid_points_msg = Int32()
        valid_points_msg.data = int(valid_points)
        self.valid_points_pub.publish(valid_points_msg)

        score_valid_msg = Bool()
        score_valid_msg.data = bool(score_valid)
        self.score_valid_pub.publish(score_valid_msg)

        mode = 'LOCALIZED_CHECK' if self.is_localized else 'ACTIVE_SEARCH'
        metrics = (
            f'status={status} '
            f'mode={mode} '
            f'icp_score={filtered_score:.3f} '
            f'raw={raw_score:.3f} '
            f'rmse={rmse:.3f} '
            f'inliers={inlier_ratio:.3f} '
            f'corr_xy={correction_translation:.3f} '
            f'corr_yaw_deg={math.degrees(correction_yaw):.2f} '
            f'valid_points={valid_points} '
            f'score_valid={str(score_valid).upper()} '
            f'pairs={correspondences} '
            f'converged={str(converged).upper()}')

        metrics_msg = String()
        metrics_msg.data = metrics
        self.metrics_pub.publish(metrics_msg)

        now = self.get_clock().now()
        if (
            self.print_period_sec > 0.0 and
            (
                self.last_print_time is None or
                (now - self.last_print_time).nanoseconds >= self.print_period_sec * 1e9
            )
        ):
            self.last_print_time = now
            self.get_logger().info(metrics)

    def publish_float(self, publisher, value: float):
        msg = Float32()
        msg.data = float(value)
        publisher.publish(msg)

    def filtered_score(self, raw_score: float, score_valid: bool) -> float:
        now = self.get_clock().now()
        if score_valid and math.isfinite(raw_score) and raw_score >= 0.0:
            alpha = min(max(self.smoothing_alpha, 0.0), 1.0)
            if self.smoothed_score < 0.0:
                self.smoothed_score = raw_score
            else:
                self.smoothed_score = (1.0 - alpha) * self.smoothed_score + alpha * raw_score
            self.last_valid_score_time = now
            return self.smoothed_score

        if (
            self.last_valid_score_time is not None and
            self.smoothed_score >= 0.0 and
            (now - self.last_valid_score_time).nanoseconds <= self.invalid_hold_sec * 1e9
        ):
            return self.smoothed_score

        self.smoothed_score = -1.0
        return -1.0

    def lookup_scan_transform(self, msg: LaserScan):
        source_frame = msg.header.frame_id
        try:
            return self.tf_buffer.lookup_transform(
                self.target_frame,
                source_frame,
                Time.from_msg(msg.header.stamp),
                timeout=Duration(seconds=self.tf_timeout_sec))
        except Exception as stamped_exc:
            try:
                return self.tf_buffer.lookup_transform(
                    self.target_frame,
                    source_frame,
                    Time(),
                    timeout=Duration(seconds=self.tf_timeout_sec))
            except Exception as latest_exc:
                self.warn_tf_failure(stamped_exc, latest_exc)
                return None

    def warn_tf_failure(self, stamped_exc: Exception, latest_exc: Exception):
        now = self.get_clock().now()
        if (
            self.last_tf_warn_time is not None and
            (now - self.last_tf_warn_time).nanoseconds < 2e9
        ):
            return
        self.last_tf_warn_time = now
        self.get_logger().warn(
            f'TF lookup failed: stamped={stamped_exc}; latest={latest_exc}')


class IcpResult:
    def __init__(
        self,
        rmse: float,
        inlier_ratio: float,
        soft_score: float,
        correction_translation: float,
        correction_yaw: float,
        correspondences: int,
        converged: bool,
    ):
        self.rmse = rmse
        self.inlier_ratio = inlier_ratio
        self.soft_score = soft_score
        self.correction_translation = correction_translation
        self.correction_yaw = correction_yaw
        self.correspondences = correspondences
        self.converged = converged


def best_fit_transform(source: np.ndarray, target: np.ndarray):
    source_centroid = np.mean(source, axis=0)
    target_centroid = np.mean(target, axis=0)
    source_centered = source - source_centroid
    target_centered = target - target_centroid

    covariance = source_centered.T @ target_centered
    u, _, vt = np.linalg.svd(covariance)
    rotation = vt.T @ u.T
    if np.linalg.det(rotation) < 0:
        vt[-1, :] *= -1
        rotation = vt.T @ u.T

    translation = target_centroid - rotation @ source_centroid
    return rotation, translation


def normalized_score(
    rmse: float,
    inlier_ratio: float,
    soft_score: float,
    rmse_scale: float,
):
    if rmse < 0.0 or not math.isfinite(rmse):
        return -1.0
    rmse_quality = math.exp(-0.5 * rmse / max(rmse_scale, 1e-6))
    match_quality = 0.65 * soft_score + 0.35 * inlier_ratio
    return max(0.0, min(1.0, match_quality * rmse_quality))


def yaw_from_rotation_matrix(rotation: np.ndarray) -> float:
    return math.atan2(rotation[1, 0], rotation[0, 0])


def yaw_from_quaternion(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def main(args=None):
    rclpy.init(args=args)
    node = IcpScanMatchQualityNode()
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
