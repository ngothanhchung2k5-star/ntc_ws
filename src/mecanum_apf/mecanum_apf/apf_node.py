import math
from typing import List, Optional, Tuple

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from mecanum_apf.apf_controller import APFController


def _quat_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


class APFNode(Node):
    """Predictive Omnidirectional APF node for Mecanum robots."""

    def __init__(self) -> None:
        super().__init__("apf_node")

        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_footprint")
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("goal_topic", "/goal_pose")
        self.declare_parameter("cmd_vel_topic", "/cmd_vel")
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("rate_hz", 30.0)
        self.declare_parameter("scan_stride", 2)
        self.declare_parameter("max_obs_range", 1.15)
        self.declare_parameter("scan_timeout_sec", 0.45)
        self.declare_parameter("odom_timeout_sec", 0.20)
        self.declare_parameter("tf_fallback_tolerance_sec", 0.05)

        self.declare_parameter("k_att", 1.85)
        self.declare_parameter("k_rep", 0.90)
        self.declare_parameter("d_influence", 0.48)
        self.declare_parameter("d_safe", 0.21)
        self.declare_parameter("front_margin", 0.05)
        self.declare_parameter("vortex_deg", 25.0)
        self.declare_parameter("goal_tol", 0.10)
        self.declare_parameter("max_vel", 0.42)
        self.declare_parameter("max_wz", 0.85)
        self.declare_parameter("kp_yaw", 1.05)
        self.declare_parameter("cmd_alpha", 0.30)
        self.declare_parameter("wz_alpha", 0.20)

        self.odom_frame = str(self.get_parameter("odom_frame").value)
        self.base_frame = str(self.get_parameter("base_frame").value)
        scan_topic = str(self.get_parameter("scan_topic").value)
        goal_topic = str(self.get_parameter("goal_topic").value)
        cmd_vel_topic = str(self.get_parameter("cmd_vel_topic").value)
        odom_topic = str(self.get_parameter("odom_topic").value)
        rate_hz = max(float(self.get_parameter("rate_hz").value), 10.0)
        self.scan_stride = max(int(self.get_parameter("scan_stride").value), 1)
        self.max_obs_range = float(self.get_parameter("max_obs_range").value)
        self.scan_timeout_sec = max(float(self.get_parameter("scan_timeout_sec").value), 0.2)
        self.odom_timeout_sec = max(float(self.get_parameter("odom_timeout_sec").value), 0.1)
        self.tf_fallback_tolerance_sec = max(
            float(self.get_parameter("tf_fallback_tolerance_sec").value), 0.0
        )

        self.controller = APFController(
            k_att=float(self.get_parameter("k_att").value),
            k_rep=float(self.get_parameter("k_rep").value),
            d_influence=float(self.get_parameter("d_influence").value),
            d_safe=float(self.get_parameter("d_safe").value),
            front_margin=float(self.get_parameter("front_margin").value),
            vortex_deg=float(self.get_parameter("vortex_deg").value),
            goal_tol=float(self.get_parameter("goal_tol").value),
            max_vel=float(self.get_parameter("max_vel").value),
            max_wz=float(self.get_parameter("max_wz").value),
            kp_yaw=float(self.get_parameter("kp_yaw").value),
            cmd_alpha=float(self.get_parameter("cmd_alpha").value),
            wz_alpha=float(self.get_parameter("wz_alpha").value),
        )

        self.tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)

        scan_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.scan_sub = self.create_subscription(LaserScan, scan_topic, self._on_scan, scan_qos)
        self.goal_sub = self.create_subscription(PoseStamped, goal_topic, self._on_goal, 10)
        self.odom_sub = self.create_subscription(Odometry, odom_topic, self._on_odom, 10)
        self.cmd_pub = self.create_publisher(Twist, cmd_vel_topic, 10)
        self.reset_fault_srv = self.create_service(
            Trigger, "/apf/reset_fault", self._on_reset_fault
        )

        self.latest_scan: Optional[LaserScan] = None
        self.latest_odom_pose: Optional[Tuple[float, float, float]] = None
        self.latest_odom_stamp: Optional[Time] = None
        self.odom_error_reason: Optional[str] = None
        self.last_scan_rx_time: Optional[Time] = None
        self.last_odom_rx_time: Optional[Time] = None

        self.goal_frame: Optional[str] = None
        self.goal_raw_xy: Optional[Tuple[float, float]] = None
        self.goal_raw_yaw: Optional[float] = None
        self.goal_odom_xy: Optional[Tuple[float, float]] = None
        self.goal_odom_yaw: Optional[float] = None
        self.goal_active: bool = False
        self.fault_latched: bool = False
        self.fault_reason: Optional[str] = None
        self._last_log_time = self.get_clock().now()
        self._last_stop_log_time = self.get_clock().now()
        self._last_stop_reason: Optional[str] = None

        self.timer = self.create_timer(1.0 / rate_hz, self._on_timer)
        self.get_logger().info(f"APFNode ready (goal={goal_topic}, cmd_vel={cmd_vel_topic})")

    def _on_scan(self, msg: LaserScan) -> None:
        self.latest_scan = msg
        self.last_scan_rx_time = self.get_clock().now()

    def _on_odom(self, msg: Odometry) -> None:
        now = self.get_clock().now()
        if msg.header.frame_id.strip() != self.odom_frame or msg.child_frame_id.strip() != self.base_frame:
            self.latest_odom_pose = None
            self.latest_odom_stamp = None
            self.odom_error_reason = "APF STOP: Odometry frame mismatch"
            return

        if msg.header.stamp.sec == 0 and msg.header.stamp.nanosec == 0:
            self.latest_odom_pose = None
            self.latest_odom_stamp = None
            self.odom_error_reason = "APF STOP: Odometry timestamp invalid"
            return

        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        vals = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
        if not all(math.isfinite(v) for v in vals):
            self.latest_odom_pose = None
            self.latest_odom_stamp = None
            self.odom_error_reason = "APF STOP: Odometry non-finite values"
            return

        norm_sq = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w
        if norm_sq < 0.5 or norm_sq > 1.5:
            self.latest_odom_pose = None
            self.latest_odom_stamp = None
            self.odom_error_reason = "APF STOP: Odometry invalid quaternion"
            return

        self.latest_odom_pose = (p.x, p.y, _quat_to_yaw(q.x, q.y, q.z, q.w))
        self.latest_odom_stamp = Time.from_msg(msg.header.stamp)
        self.last_odom_rx_time = now
        self.odom_error_reason = None

    def _get_smooth_odom_pose(self) -> Optional[Tuple[float, float, float]]:
        return self.latest_odom_pose

    def _lookup_2d_tf(
        self, dst_frame: str, src_frame: str, stamp: Optional[Time] = None
    ) -> Optional[Tuple[float, float, float]]:
        if dst_frame == src_frame:
            return (0.0, 0.0, 0.0)
        if stamp is None:
            try:
                tf = self.tf_buffer.lookup_transform(
                    dst_frame, src_frame, Time(), timeout=Duration(seconds=0.0)
                )
            except TransformException:
                return None
        else:
            if stamp.nanoseconds <= 0:
                return None
            try:
                tf = self.tf_buffer.lookup_transform(
                    dst_frame, src_frame, stamp, timeout=Duration(seconds=0.0)
                )
            except TransformException:
                try:
                    tf = self.tf_buffer.lookup_transform(
                        dst_frame, src_frame, Time(), timeout=Duration(seconds=0.0)
                    )
                except TransformException:
                    return None
                tf_stamp = Time.from_msg(tf.header.stamp)
                if tf_stamp.nanoseconds <= 0:
                    return None
                dt_sec = abs(stamp.nanoseconds - tf_stamp.nanoseconds) / 1e9
                if dt_sec > self.tf_fallback_tolerance_sec:
                    return None

        tx = tf.transform.translation.x
        ty = tf.transform.translation.y
        r = tf.transform.rotation
        return (tx, ty, _quat_to_yaw(r.x, r.y, r.z, r.w))

    def _transform_goal_to_odom(self) -> bool:
        if self.goal_frame is None or self.goal_raw_xy is None or self.goal_raw_yaw is None:
            return False
        tf_params = self._lookup_2d_tf(self.odom_frame, self.goal_frame)
        if tf_params is None:
            return False
        gx, gy = self.goal_raw_xy
        gyaw = self.goal_raw_yaw
        tx, ty, tyaw = tf_params
        cy = math.cos(tyaw)
        sy = math.sin(tyaw)
        self.goal_odom_xy = (tx + cy * gx - sy * gy, ty + sy * gx + cy * gy)
        self.goal_odom_yaw = math.atan2(math.sin(gyaw + tyaw), math.cos(gyaw + tyaw))
        return True

    def _clear_goal(self) -> None:
        self.goal_active = False
        self.goal_frame = None
        self.goal_raw_xy = None
        self.goal_raw_yaw = None
        self.goal_odom_xy = None
        self.goal_odom_yaw = None

    def _reject_invalid_goal(self, reason: str, was_active: bool) -> None:
        if was_active:
            self._failsafe_stop(reason)
        else:
            self._clear_goal()
            self._publish_stop()
            self.get_logger().warn(reason)

    def _on_goal(self, msg: PoseStamped) -> None:
        if self.fault_latched:
            self._publish_stop()
            self.get_logger().warn(
                f"APF FAULT LATCHED ({self.fault_reason}): ignoring new goal. "
                "Call /apf/reset_fault after sensors/TF recover."
            )
            return

        was_active = self.goal_active
        gx = msg.pose.position.x
        gy = msg.pose.position.y
        q = msg.pose.orientation
        vals = (gx, gy, q.x, q.y, q.z, q.w)
        if not all(math.isfinite(v) for v in vals):
            self._reject_invalid_goal("APF STOP: Goal contains non-finite values", was_active)
            return

        norm_sq = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w
        if norm_sq < 0.5 or norm_sq > 1.5:
            self._reject_invalid_goal("APF STOP: Goal quaternion norm invalid", was_active)
            return

        gyaw = _quat_to_yaw(q.x, q.y, q.z, q.w)
        src_frame = msg.header.frame_id.strip() if msg.header.frame_id else "map"
        if not src_frame:
            src_frame = "map"

        if self._lookup_2d_tf(self.odom_frame, src_frame) is None:
            self._reject_invalid_goal(
                f"APF STOP: No TF from [{src_frame}] to [{self.odom_frame}] for goal",
                was_active,
            )
            return

        self.goal_frame = src_frame
        self.goal_raw_xy = (gx, gy)
        self.goal_raw_yaw = gyaw
        if not self._transform_goal_to_odom():
            self._reject_invalid_goal(
                f"APF STOP: Failed to transform goal from [{src_frame}] to [{self.odom_frame}]",
                was_active,
            )
            return

        self.goal_active = True
        self._last_stop_reason = None
        self.controller.reset()

        self.get_logger().info(
            f"Locked goal [{src_frame}] -> [{self.odom_frame}]: "
            f"({self.goal_odom_xy[0]:.2f}, {self.goal_odom_xy[1]:.2f})"
        )

    def _extract_obstacles_in_odom(
        self, now: Time
    ) -> Tuple[Optional[List[Tuple[float, float]]], Optional[str]]:
        scan = self.latest_scan
        if scan is None or not scan.ranges:
            return None, "APF STOP: Empty LaserScan"

        scan_frame = scan.header.frame_id.strip()
        if not scan_frame:
            return None, "APF STOP: LaserScan empty frame_id"

        if scan.header.stamp.sec == 0 and scan.header.stamp.nanosec == 0:
            return None, "APF STOP: LaserScan invalid timestamp"

        scan_time = Time.from_msg(scan.header.stamp)
        stamp_age_ns = abs(now.nanoseconds - scan_time.nanoseconds)
        if stamp_age_ns > int(self.scan_timeout_sec * 1e9):
            return None, "APF STOP: LaserScan stale timestamp"

        if (
            not math.isfinite(scan.angle_min)
            or not math.isfinite(scan.angle_max)
            or not math.isfinite(scan.angle_increment)
            or scan.angle_increment == 0.0
            or (scan.angle_increment > 0.0 and scan.angle_max <= scan.angle_min)
            or (scan.angle_increment < 0.0 and scan.angle_max >= scan.angle_min)
        ):
            return None, "APF STOP: LaserScan invalid angle metadata"

        if (
            not math.isfinite(scan.range_min)
            or not math.isfinite(scan.range_max)
            or scan.range_min < 0.0
            or scan.range_max <= scan.range_min
        ):
            return None, "APF STOP: LaserScan invalid range metadata"

        expected_rays = int(round((scan.angle_max - scan.angle_min) / scan.angle_increment)) + 1
        if expected_rays <= 1 or abs(len(scan.ranges) - expected_rays) > 2:
            return None, "APF STOP: LaserScan inconsistent ranges length"

        tf_bo = self._lookup_2d_tf(self.odom_frame, scan_frame, stamp=scan_time)
        if tf_bo is None:
            return None, "APF STOP: LiDAR transform unavailable"
        sx, sy, syaw = tf_bo

        cy = math.cos(syaw)
        sy_sin = math.sin(syaw)

        obstacles: List[Tuple[float, float]] = []
        valid_ray_count = 0
        angle = scan.angle_min
        inc = scan.angle_increment
        stride = self.scan_stride
        min_valid = max(0.05, scan.range_min)
        max_valid = min(self.max_obs_range, scan.range_max)

        for i, rng in enumerate(scan.ranges):
            if math.isinf(rng) and rng > 0.0:
                valid_ray_count += 1
            elif math.isfinite(rng) and rng > 0.0 and scan.range_min <= rng <= scan.range_max:
                valid_ray_count += 1
                if i % stride == 0 and min_valid <= rng <= max_valid:
                    bx = rng * math.cos(angle)
                    by = rng * math.sin(angle)
                    obstacles.append((sx + cy * bx - sy_sin * by, sy + sy_sin * bx + cy * by))
            angle += inc

        if valid_ray_count == 0:
            return None, "APF STOP: LaserScan all rays invalid"

        return obstacles, None

    def _publish_stop(self) -> None:
        self.controller.reset()
        self.cmd_pub.publish(Twist())

    def _failsafe_stop(self, reason: str) -> None:
        self.fault_latched = True
        self.fault_reason = reason
        self._clear_goal()
        self._publish_stop()
        now = self.get_clock().now()
        if (
            self._last_stop_reason != reason
            or (now - self._last_stop_log_time).nanoseconds >= 1_000_000_000
        ):
            self._last_stop_reason = reason
            self._last_stop_log_time = now
            self.get_logger().warn(f"{reason} (FAULT LATCHED)")

    def _validate_inputs(
        self, now: Time
    ) -> Tuple[Optional[Tuple[float, float, float]], Optional[List[Tuple[float, float]]], Optional[str]]:
        if self.latest_scan is None or self.last_scan_rx_time is None:
            return None, None, "APF STOP: No LaserScan received"

        if (now - self.last_scan_rx_time).nanoseconds > int(self.scan_timeout_sec * 1e9):
            return None, None, "APF STOP: LaserScan timeout"

        if self.odom_error_reason is not None:
            return None, None, self.odom_error_reason

        if (
            self.last_odom_rx_time is None
            or self.latest_odom_stamp is None
            or (now - self.last_odom_rx_time).nanoseconds > int(self.odom_timeout_sec * 1e9)
            or abs(now.nanoseconds - self.latest_odom_stamp.nanoseconds)
            > int(self.odom_timeout_sec * 1e9)
        ):
            return None, None, "APF STOP: Odometry timeout"

        pose_odom = self._get_smooth_odom_pose()
        if pose_odom is None:
            return None, None, "APF STOP: Robot pose unavailable"

        if self._lookup_2d_tf(self.odom_frame, self.base_frame) is None:
            return None, None, "APF STOP: Base transform unavailable"

        obstacles, scan_err = self._extract_obstacles_in_odom(now)
        if obstacles is None:
            return None, None, scan_err or "APF STOP: LiDAR data unavailable"

        return pose_odom, obstacles, None

    def _on_reset_fault(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        del request
        if not self.fault_latched:
            self._clear_goal()
            self._publish_stop()
            response.success = True
            response.message = "No active fault. Robot stopped and waiting for a new goal."
            return response

        now = self.get_clock().now()
        _, _, err = self._validate_inputs(now)
        if err is not None:
            self._publish_stop()
            response.success = False
            response.message = f"Cannot reset fault: {err}"
            return response

        self.fault_latched = False
        self.fault_reason = None
        self._last_stop_reason = None
        self._clear_goal()
        self._publish_stop()
        self.get_logger().info("APF fault reset succeeded. Waiting for a new goal.")
        response.success = True
        response.message = "Fault cleared. Robot stopped and waiting for a new goal."
        return response

    def _on_timer(self) -> None:
        if self.fault_latched:
            self._publish_stop()
            return

        if not self.goal_active or self.goal_raw_xy is None:
            return

        now = self.get_clock().now()

        pose_odom, obstacles, err = self._validate_inputs(now)
        if err is not None or pose_odom is None or obstacles is None:
            self._failsafe_stop(err or "APF STOP: Sensor/TF validation failed")
            return

        if not self._transform_goal_to_odom() or self.goal_odom_xy is None:
            self._failsafe_stop("APF STOP: Goal transform unavailable")
            return

        self._last_stop_reason = None
        out = self.controller.compute(
            robot_pose=pose_odom,
            goal_xy=self.goal_odom_xy,
            obstacles=obstacles,
            goal_yaw=self.goal_odom_yaw,
        )

        twist = Twist()
        twist.linear.x = float(out["vx"])
        twist.linear.y = float(out["vy"])
        twist.angular.z = float(out["wz"])
        self.cmd_pub.publish(twist)

        now = self.get_clock().now()
        if (now - self._last_log_time).nanoseconds >= 1_000_000_000:
            self._last_log_time = now
            self.get_logger().info(
                f"dist={float(out['dist_goal']):.2f}m min_obs={float(out['min_obs_dist']):.2f}m "
                f"cmd=({twist.linear.x:.2f}, {twist.linear.y:.2f}, {twist.angular.z:.2f})"
            )

        if bool(out["reached"]):
            self.goal_active = False
            self._publish_stop()
            self.get_logger().info("Goal reached.")

    def destroy_node(self) -> bool:
        try:
            self._publish_stop()
        except Exception:
            pass
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = APFNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):
        pass
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass
