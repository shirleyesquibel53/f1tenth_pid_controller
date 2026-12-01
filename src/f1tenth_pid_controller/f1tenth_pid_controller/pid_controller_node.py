#!/usr/bin/env python3
"""
pid_controller_node.py
-----------------------
ROS 2 node implementing a trajectory tracking (path tracking) controller
for the F1TENTH vehicle in the AutoDRIVE simulator.

Steering law: Pure Pursuit (geometric) with a slew-rate limiter.
Speed law: feedforward + corrective PID on the estimated speed.

REVISION NOTES (based on real track telemetry)
----------------------------------------------
The problem that prevented completing a lap was NOT gain tuning,
but a broken feedback loop in the speed estimation:

  1. The teleportation detector used a FIXED 2.0 m threshold. Since /ips
     publishes at ~1.4 Hz (0.7 s between samples), a car at 3 m/s travels 2.1 m
     between samples -> it was classified as "teleportation" -> v_est = 0.0
     was forced. With v_est=0 the speed PID saw a huge error and
     saturated the throttle at 1.0, which sped the car up further, which
     enlarged the jumps, which produced more false teleportations...
     Vicious circle: the car reached 4.3 m/s with v_target=1.85 m/s.
     -> Fixed: the threshold now scales with elapsed time.

  2. The loop ran at 20 Hz but the pose only updates at ~1.4 Hz, so
     the PID integrated the SAME old error ~14 times (pure windup).
     That is why the throttle rose 0.05 -> 0.60 -> 1.00 with the car stopped.
     -> Fixed: the PID is only updated when a new pose arrives.

  3. Without feedforward, all the throttle effort came from the integral
     term, which is precisely the slowest one and the one most prone to windup.
     -> Fixed: throttle_feedforward_per_mps provides the operating
        point and the PID only corrects the difference.

  4. After a TF outage the car keeps moving "blindly", and when the pose
     returns the heading could differ by >1 rad, causing a full-authority
     steering whip.
     -> Fixed: smooth recovery (PID reset + index re-search).
"""

import csv
import math
import os
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSHistoryPolicy, QoSReliabilityPolicy, QoSDurabilityPolicy
from rcl_interfaces.msg import SetParametersResult, ParameterDescriptor, FloatingPointRange

from std_msgs.msg import Float32
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped

import tf2_ros
from tf2_ros import TransformException


def normalize_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def yaw_from_quaternion(x, y, z, w) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class PID:
    def __init__(self, kp, ki, kd, integral_limit=1.0, output_limit=None):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.integral_limit = integral_limit
        self.output_limit = output_limit
        self._integral = 0.0
        self._prev_error = 0.0
        self._prev_error_valid = False

    def reset(self):
        self._integral = 0.0
        self._prev_error = 0.0
        self._prev_error_valid = False

    def update(self, error: float, dt: float) -> float:
        if dt <= 0.0:
            return 0.0

        p_term = self.kp * error

        tentative_integral = self._integral + error * dt
        tentative_integral = max(-self.integral_limit, min(self.integral_limit, tentative_integral))
        i_term = self.ki * tentative_integral

        if self._prev_error_valid:
            derivative = (error - self._prev_error) / dt
        else:
            derivative = 0.0
        d_term = self.kd * derivative

        output = p_term + i_term + d_term

        if self.output_limit is not None:
            clamped = max(-self.output_limit, min(self.output_limit, output))
            saturated = clamped != output
            # Anti-windup: if we are already saturated AND the error keeps pushing
            # in the same direction, do NOT commit the tentative integral (this
            # prevents it from growing while the output cannot do anything more,
            # which would cause overshoot once the saturation is released).
            if not (saturated and (error > 0) == (output > 0)):
                self._integral = tentative_integral
            output = clamped
        else:
            self._integral = tentative_integral

        self._prev_error = error
        self._prev_error_valid = True
        return output


class PIDControllerNode(Node):

    def __init__(self):
        super().__init__('pid_controller_node')

        self.declare_parameter('path_source', 'csv')
        self.declare_parameter('path_csv', os.path.expanduser('~/f1tenth_waypoints/smoothed_path.csv'))
        self.declare_parameter('path_topic', '/smoothed_path')

        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('vehicle_frame', 'f1tenth_1')

        self.declare_parameter('steering_topic', '/autodrive/f1tenth_1/steering_command')
        self.declare_parameter('throttle_topic', '/autodrive/f1tenth_1/throttle_command')

        # 10 Hz instead of 20: with /ips at ~1.4 Hz, running at 20 Hz only
        # re-processes old data and uses CPU that worsens the sim lag.
        self.declare_parameter('control_frequency', 10.0)
        self.declare_parameter('max_tf_age_sec', 1.5)

        # Descriptors for rqt_reconfigure
        kp_desc = ParameterDescriptor(
            description='Proportional gain',
            floating_point_range=[FloatingPointRange(from_value=0.0, to_value=5.0, step=0.05)]
        )
        self.declare_parameter('kp_steer', 0.85, kp_desc)
        self.declare_parameter('ki_steer', 0.00)

        kd_desc = ParameterDescriptor(
            description='Derivative gain (damper)',
            floating_point_range=[FloatingPointRange(from_value=0.0, to_value=1.0, step=0.01)]
        )
        self.declare_parameter('kd_steer', 0.15, kd_desc)

        k_cte_desc = ParameterDescriptor(
            description='Lateral correction strength',
            floating_point_range=[FloatingPointRange(from_value=0.0, to_value=3.0, step=0.1)]
        )
        self.declare_parameter('k_cte', 0.8, k_cte_desc)

        k_cte_curve_desc = ParameterDescriptor(
            description='k_cte boost proportional to local curvature (0 = disabled)',
            floating_point_range=[FloatingPointRange(from_value=0.0, to_value=2.0, step=0.01)]
        )
        self.declare_parameter('k_cte_curve_gain', 0.0, k_cte_curve_desc)
        self.declare_parameter('heading_weight_speed_ref', 0.0)
        self.declare_parameter('heading_weight_min', 0.3)

        eps_desc = ParameterDescriptor(
            description='Start-up smoothing',
            floating_point_range=[FloatingPointRange(from_value=0.1, to_value=5.0, step=0.1)]
        )
        self.declare_parameter('speed_epsilon', 1.2, eps_desc)

        # Lowered from 3.0 -> 2.0: limits the steering whip when the
        # pose returns after a TF outage with a strongly diverging heading.
        self.declare_parameter('max_steering_rate', 2.0)
        self.declare_parameter('max_throttle_rate', 0.5)
        self.declare_parameter('cross_track_sign', 1.0)
        self.declare_parameter('steering_sign', -1.0)

        # Per-cycle telemetry (idx, e_y, v_est, thr...). Useful for debugging,
        # but it floods the console during a race: with debug_logging=false only
        # completed laps and safety warnings are printed.
        self.declare_parameter('debug_logging', False)
        self.declare_parameter('debug_period', 1.0)

        # Recalibrated speed gains: with feedforward active, the PID
        # no longer has to generate the whole operating point, only
        # correct the difference -> much softer gains and minimal ki
        # (integral windup was the cause of the throttle stuck at 1.0).
        self.declare_parameter('kp_speed', 0.25)
        self.declare_parameter('ki_speed', 0.02)
        self.declare_parameter('kd_speed', 0.02)

        # Throttle feedforward: how much throttle is needed per desired
        # m/s. The initial value (0.23) came from measuring throttle=1.0 -> 4.3
        # m/s during a run with the broken speed estimator, so it
        # was inflated. With clean telemetry: thr~0.22 sustained ~1.4 m/s
        # on a straight, i.e. ~0.157. With 0.23 the car ran ~50% above the
        # target on straights and arrived too fast at the next curve,
        # which is what produced the weaving.
        self.declare_parameter('throttle_feedforward_per_mps', 0.16)

        self.declare_parameter('max_steering_angle_rad', 0.5236)
        # SAFETY CEILING. Even if the speed estimate fails again,
        # the car cannot exceed ~1.9 m/s with this limit, which
        # leaves room to regain control instead of leaving the track.
        self.declare_parameter('max_throttle', 0.45)
        self.declare_parameter('min_throttle', 0.0)

        # Steering law: Pure Pursuit aims at a point further ahead on
        # the path instead of mixing heading_error + lateral term (Stanley).
        # It is much more robust in tight curves at low speed, because
        # it does not depend on heading and cross-track "having the same sign" —
        # it always steers towards the target point, regardless of the
        # car's instantaneous orientation.
        self.declare_parameter('use_pure_pursuit', True)
        self.declare_parameter('wheelbase_m', 0.33)
        # Lookahead raised from 0.7 -> 1.3 m. With /ips at ~1.4Hz the pose
        # delay (~0.7s) means that at 1.3 m/s the car moves ~0.9 m between
        # updates: a 0.7 m lookahead was SMALLER than the delay
        # itself, so the car aimed at a point it had already passed
        # -> oversteer and oscillation. A longer lookahead smooths the
        # response and leaves margin for the delay.
        self.declare_parameter('min_lookahead_m', 1.3)
        self.declare_parameter('lookahead_speed_gain', 1.0)

        # Latency compensation (dead reckoning). Instead of controlling
        # on the last known pose (up to 0.7s old), the position and
        # heading are projected forward using the bicycle model
        # with the estimated speed and the last steering command. This
        # tackles the root cause of the delay instead of just smoothing the
        # response.
        self.declare_parameter('latency_compensation', True)
        self.declare_parameter('max_prediction_sec', 0.8)

        # Speed averaging window. With /ips at ~1.4Hz, 5 samples
        # covered ~3.5s of history: v_est lagged far behind the
        # actual speed (it reported 0.43 m/s when the car was at 1.36 m/s),
        # and since the lookahead is computed from v_est, that produced a
        # lookahead that was too short exactly when it was needed most.
        self.declare_parameter('speed_history_len', 8)
        # Time window (s) over which the speed is averaged. It must
        # cover several /ips samples (~1.4 Hz) so that irregular
        # arrival does not translate into speed noise.
        self.declare_parameter('speed_window_sec', 1.5)

        # ---- Closing the trajectory into a continuous loop ----
        # The path generated by Dijkstra is an OPEN array: it ends at the
        # goal, which is on the other side of the virtual wall and ~1.3 m from
        # the start point, with a heading jump of ~52°. When reaching the end
        # the controller ran out of points ahead and lost
        # control. Here the path is closed onto itself:
        #   1. The last points that deviate towards the goal are trimmed
        #      (they are an artifact of where the goal ended up, not part of the track).
        #   2. A Hermite bridge that respects the tangents at both ends is
        #      inserted, resampled at the same spacing as the path.
        #   3. All indices wrap around modulo n.
        self.declare_parameter('loop_path', True)
        # Bridge mode between the end of the path and the start:
        #   "straight" -> straight line. On the real track the virtual wall
        #                 does not exist (it was only drawn on the map image to
        #                 force Dijkstra around the circuit), the track
        #                 is wide and the car turns sharply enough, so the
        #                 direct joint is valid and more predictable.
        #   "hermite"  -> cubic spline that respects the tangents at both
        #                 ends. Bridge without heading kinks, useful if
        #                 the gap is large or the headings very different.
        self.declare_parameter('loop_bridge_mode', 'straight')
        # Maximum number of tail points that may be trimmed while looking for a
        # physically feasible bridge.
        self.declare_parameter('loop_max_trim', 12)
        # Safety margin over the vehicle's minimum turning radius.
        self.declare_parameter('loop_curvature_margin', 0.8)
        # Maximum heading kink tolerated at the bridge joints.
        # 0.44 rad = 25 degrees: above that the vehicle reaches the
        # bridge with its nose clearly misaligned and corrects jerkily
        # (zigzagging when closing the lap).
        self.declare_parameter('loop_max_kink_rad', 0.44)

        # Conservative speed profile for Test 1 (10 laps without
        # collision). For Test 2 (fast lap) raise base_speed
        # gradually and check that v_est follows the actual speed.
        self.declare_parameter('base_speed', 1.0)
        self.declare_parameter('min_speed', 0.4)
        self.declare_parameter('curvature_gain', 9.0)
        self.declare_parameter('lookahead_curvature_pts', 10)
        self.declare_parameter('speed_lookahead_m', 1.2)

        self.declare_parameter('lap_trigger_radius', 0.45)
        self.declare_parameter('lap_exit_radius_factor', 4.0)
        self.declare_parameter('min_lap_time', 8.0)

        self.declare_parameter('stall_speed_threshold', 0.05)
        self.declare_parameter('max_plausible_speed', 6.0)  # m/s
        self.declare_parameter('stall_timeout', 3.0)

        # How much time may pass since the last REAL pose for the
        # current cycle to be considered "fresh" and allowed to feed the PIDs.
        # It must be on the order of the loop period, not the /ips period.
        self.declare_parameter('pose_fresh_window_sec', 0.05)

        # Read parameters
        self.path_source = self.get_parameter('path_source').value
        self.path_csv = self.get_parameter('path_csv').value
        self.path_topic = self.get_parameter('path_topic').value

        self.map_frame = self.get_parameter('map_frame').value
        self.vehicle_frame = self.get_parameter('vehicle_frame').value

        steering_topic = self.get_parameter('steering_topic').value
        throttle_topic = self.get_parameter('throttle_topic').value

        self.control_period = 1.0 / float(self.get_parameter('control_frequency').value)
        self.max_tf_age_sec = float(self.get_parameter('max_tf_age_sec').value)

        self.max_steering_angle_rad = float(self.get_parameter('max_steering_angle_rad').value)
        self.max_throttle = float(self.get_parameter('max_throttle').value)
        self.min_throttle = float(self.get_parameter('min_throttle').value)
        self.throttle_ff_per_mps = float(self.get_parameter('throttle_feedforward_per_mps').value)

        self.use_pure_pursuit = bool(self.get_parameter('use_pure_pursuit').value)
        self.wheelbase_m = float(self.get_parameter('wheelbase_m').value)
        self.min_lookahead_m = float(self.get_parameter('min_lookahead_m').value)
        self.lookahead_speed_gain = float(self.get_parameter('lookahead_speed_gain').value)
        self.latency_compensation = bool(self.get_parameter('latency_compensation').value)
        self.max_prediction_sec = float(self.get_parameter('max_prediction_sec').value)
        self.speed_history_len = int(self.get_parameter('speed_history_len').value)
        self.speed_window_sec = float(self.get_parameter('speed_window_sec').value)
        self.loop_path = bool(self.get_parameter('loop_path').value)
        self.loop_bridge_mode = str(self.get_parameter('loop_bridge_mode').value).lower()
        self.loop_max_trim = int(self.get_parameter('loop_max_trim').value)
        self.loop_curvature_margin = float(self.get_parameter('loop_curvature_margin').value)
        self.loop_max_kink_rad = float(self.get_parameter('loop_max_kink_rad').value)

        self.k_cte = float(self.get_parameter('k_cte').value)
        self.k_cte_curve_gain = float(self.get_parameter('k_cte_curve_gain').value)
        self.heading_weight_speed_ref = float(self.get_parameter('heading_weight_speed_ref').value)
        self.heading_weight_min = float(self.get_parameter('heading_weight_min').value)
        self.speed_epsilon = float(self.get_parameter('speed_epsilon').value)
        self.max_steering_rate = float(self.get_parameter('max_steering_rate').value)
        self.max_throttle_rate = float(self.get_parameter('max_throttle_rate').value)
        self._prev_steering_norm = 0.0
        self._prev_throttle = 0.0

        self.cross_track_sign = float(self.get_parameter('cross_track_sign').value)
        self.steering_sign = float(self.get_parameter('steering_sign').value)

        self.debug_logging = bool(self.get_parameter('debug_logging').value)
        self.debug_period = float(self.get_parameter('debug_period').value)
        self._last_debug_log = 0.0
        self._last_tf_error_log = 0.0

        self.base_speed = float(self.get_parameter('base_speed').value)
        self.min_speed = float(self.get_parameter('min_speed').value)
        self.curvature_gain = float(self.get_parameter('curvature_gain').value)
        self.lookahead_curvature_pts = int(self.get_parameter('lookahead_curvature_pts').value)
        self.speed_lookahead_m = float(self.get_parameter('speed_lookahead_m').value)

        self.lap_trigger_radius = float(self.get_parameter('lap_trigger_radius').value)
        self.lap_exit_radius = self.lap_trigger_radius * float(self.get_parameter('lap_exit_radius_factor').value)
        self.min_lap_time = float(self.get_parameter('min_lap_time').value)

        self.stall_speed_threshold = float(self.get_parameter('stall_speed_threshold').value)
        self.max_plausible_speed = float(self.get_parameter('max_plausible_speed').value)
        self.stall_timeout = float(self.get_parameter('stall_timeout').value)
        self.pose_fresh_window = float(self.get_parameter('pose_fresh_window_sec').value)
        self._stall_since = None

        # PIDs
        self.steer_pid = PID(
            kp=float(self.get_parameter('kp_steer').value),
            ki=float(self.get_parameter('ki_steer').value),
            kd=float(self.get_parameter('kd_steer').value),
            integral_limit=1.0,
            output_limit=self.max_steering_angle_rad,
        )
        self.speed_pid = PID(
            kp=float(self.get_parameter('kp_speed').value),
            ki=float(self.get_parameter('ki_speed').value),
            kd=float(self.get_parameter('kd_speed').value),
            integral_limit=1.0,
            # The PID only provides the CORRECTION on top of the feedforward, so
            # its output is limited to a fraction of the total range.
            output_limit=self.max_throttle,
        )

        self.path_xy = []
        self.path_yaw = []
        self.path_ready = False
        self.path_is_loop = False
        self._nearest_idx_hint = 0

        self._last_pos = None
        self._last_real_update_time = None
        self._last_time = None
        self._speed_estimate = 0.0
        # Pose history (t, x, y) for the speed computation.
        self._pose_history = deque(maxlen=max(2, self.speed_history_len))

        # State for the speed loop with intermittent data
        self._last_pid_correction = 0.0
        self._recovering_from_stale = False
        self._pose_is_fresh = False

        self.lap_count = 0
        self.away_from_start = False
        self.race_start_time = None
        self.lap_start_time = None
        self.best_lap_time = None
        self._lap_times = []

        self.steering_pub = self.create_publisher(Float32, steering_topic, 10)
        self.throttle_pub = self.create_publisher(Float32, throttle_topic, 10)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        if self.path_source == 'csv':
            self._load_path_from_csv(self.path_csv)
            if self.path_ready and self.loop_path:
                self._close_path_loop()
            if self.path_ready:
                self.get_logger().info(
                    f'Trajectory loaded from CSV: {len(self.path_xy)} points '
                    f'({self.path_csv})')
            else:
                self.get_logger().error(
                    f'Could NOT load the trajectory from {self.path_csv}. '
                    f'The car will not move. Regenerate the CSV with the global planner.')
        else:
            qos = QoSProfile(
                depth=1,
                reliability=QoSReliabilityPolicy.RELIABLE,
                durability=QoSDurabilityPolicy.VOLATILE,
                history=QoSHistoryPolicy.KEEP_LAST,
            )
            self.create_subscription(Path, self.path_topic, self._path_callback, qos)

        self.control_timer = self.create_timer(self.control_period, self._control_loop)
        self.add_on_set_parameters_callback(self._parameter_callback)

    def _parameter_callback(self, params):
        for param in params:
            name = param.name
            value = param.value

            # --- Steering PID ---
            if name == 'kp_steer':
                self.steer_pid.kp = value
            elif name == 'ki_steer':
                self.steer_pid.ki = value
            elif name == 'kd_steer':
                self.steer_pid.kd = value

            # --- Speed PID ---
            elif name == 'kp_speed':
                self.speed_pid.kp = value
            elif name == 'ki_speed':
                self.speed_pid.ki = value
            elif name == 'kd_speed':
                self.speed_pid.kd = value
            elif name == 'throttle_feedforward_per_mps':
                self.throttle_ff_per_mps = value

            # --- Lateral control ---
            elif name == 'k_cte':
                self.k_cte = value
            elif name == 'k_cte_curve_gain':
                self.k_cte_curve_gain = value
            elif name == 'heading_weight_speed_ref':
                self.heading_weight_speed_ref = value
            elif name == 'heading_weight_min':
                self.heading_weight_min = value
            elif name == 'speed_epsilon':
                self.speed_epsilon = value
            elif name == 'cross_track_sign':
                self.cross_track_sign = value
            elif name == 'steering_sign':
                self.steering_sign = value
            elif name == 'max_steering_rate':
                self.max_steering_rate = value

            # --- Target speed / curvature ---
            elif name == 'base_speed':
                self.base_speed = value
            elif name == 'min_speed':
                self.min_speed = value
            elif name == 'curvature_gain':
                self.curvature_gain = value
            elif name == 'min_throttle':
                self.min_throttle = value
            elif name == 'max_throttle':
                self.max_throttle = value
                self.speed_pid.output_limit = value
            elif name == 'max_steering_angle_rad':
                self.max_steering_angle_rad = value
                self.steer_pid.output_limit = value
            elif name == 'use_pure_pursuit':
                self.use_pure_pursuit = bool(value)
            elif name == 'wheelbase_m':
                self.wheelbase_m = value
            elif name == 'min_lookahead_m':
                self.min_lookahead_m = value
            elif name == 'lookahead_speed_gain':
                self.lookahead_speed_gain = value
            elif name == 'latency_compensation':
                self.latency_compensation = bool(value)
            elif name == 'max_prediction_sec':
                self.max_prediction_sec = value
            elif name == 'loop_max_kink_rad':
                self.loop_max_kink_rad = value
            elif name == 'loop_bridge_mode':
                self.loop_bridge_mode = str(value).lower()
            elif name == 'speed_history_len':
                self.speed_history_len = int(value)
                self._pose_history = deque(self._pose_history,
                                           maxlen=max(2, int(value)))
            elif name == 'speed_window_sec':
                self.speed_window_sec = value
            elif name == 'lookahead_curvature_pts':
                self.lookahead_curvature_pts = int(value)
            elif name == 'speed_lookahead_m':
                self.speed_lookahead_m = value
            elif name == 'max_throttle_rate':
                self.max_throttle_rate = value
            elif name == 'max_tf_age_sec':
                self.max_tf_age_sec = value
            elif name == 'stall_timeout':
                self.stall_timeout = value
            elif name == 'pose_fresh_window_sec':
                self.pose_fresh_window = value

            # --- Debug ---
            elif name == 'debug_logging':
                self.debug_logging = value
            elif name == 'debug_period':
                self.debug_period = value

        return SetParametersResult(successful=True)

    def _load_path_from_csv(self, csv_path: str):
        if not os.path.isfile(csv_path):
            return
        xy = []
        yaw = []
        with open(csv_path, 'r', newline='') as f:
            reader = csv.reader(f)
            for row in reader:
                if not row:
                    continue
                try:
                    x = float(row[1])
                    y = float(row[2])
                    yw = float(row[3]) if len(row) > 3 else 0.0
                except (ValueError, IndexError):
                    continue
                xy.append((x, y))
                yaw.append(yw)

        if len(xy) < 2:
            return

        if all(y == 0.0 for y in yaw):
            yaw = self._compute_yaw_from_points(xy)

        self.path_xy = xy
        self.path_yaw = yaw
        self.path_ready = True

    def _path_callback(self, msg: Path):
        if len(msg.poses) < 2:
            return
        xy = []
        yaw = []
        for pose_stamped in msg.poses:
            p = pose_stamped.pose.position
            q = pose_stamped.pose.orientation
            xy.append((p.x, p.y))
            yaw.append(yaw_from_quaternion(q.x, q.y, q.z, q.w))
        self.path_xy = xy
        self.path_yaw = yaw
        self.path_ready = True
        self.path_is_loop = False
        if self.loop_path:
            self._close_path_loop()

    @staticmethod
    def _compute_yaw_from_points(xy):
        n = len(xy)
        yaw = [0.0] * n
        for i in range(n):
            j = min(i + 1, n - 1)
            dx = xy[j][0] - xy[i][0]
            dy = xy[j][1] - xy[i][1]
            yaw[i] = math.atan2(dy, dx)
        return yaw

    def _close_path_loop(self):
        """Turn the open path (start -> goal) into a closed circuit.

        The global planner delivers an array that ends at the goal.
        Since the goal is on the other side of the virtual wall, it lies ~1.3 m
        from the start point with a large heading jump: on reaching it the
        controller ran out of points ahead and lost control.

        The last points usually deviate to "reach" the goal and are not
        part of the racing line; different tail trims are tried and
        the first one whose bridge is physically feasible for the
        vehicle (curvature below its minimum turning radius) is chosen.
        """
        n = len(self.path_xy)
        if n < 5:
            return

        spacing = sum(
            math.hypot(self.path_xy[i + 1][0] - self.path_xy[i][0],
                       self.path_xy[i + 1][1] - self.path_xy[i][1])
            for i in range(n - 1)) / (n - 1)
        if spacing < 1e-6:
            return

        x1, y1 = self.path_xy[0]
        yaw1 = self.path_yaw[0]

        # Maximum curvature the vehicle can follow, with margin.
        r_min = self.wheelbase_m / max(1e-6, math.tan(self.max_steering_angle_rad))
        max_kappa = (1.0 / r_min) * self.loop_curvature_margin

        best = None
        fallback = None
        for trim in range(0, min(self.loop_max_trim, n - 3) + 1):
            i = n - 1 - trim
            x0, y0 = self.path_xy[i]
            yaw0 = self.path_yaw[i]
            gap = math.hypot(x1 - x0, y1 - y0)
            if gap < 1e-6:
                continue
            samples = self._bridge_samples(x0, y0, yaw0, x1, y1, yaw1, gap)
            kappa = self._max_discrete_curvature(samples)

            # The internal curvature of the bridge is NOT enough as a criterion: a
            # straight line has zero curvature by definition, but it can join the
            # path with a sharp heading kink at the ends. That
            # kink is exactly what makes the vehicle zigzag when
            # closing the lap, so it is measured and penalized here.
            entry_kink = abs(normalize_angle(
                math.atan2(samples[1][1] - samples[0][1],
                           samples[1][0] - samples[0][0]) - yaw0))
            exit_kink = abs(normalize_angle(
                yaw1 - math.atan2(samples[-1][1] - samples[-2][1],
                                  samples[-1][0] - samples[-2][0])))
            max_kink = max(entry_kink, exit_kink)

            if kappa > max_kappa or max_kink > self.loop_max_kink_rad:
                if fallback is None or max_kink < fallback[6]:
                    fallback = (trim, i, samples, kappa, gap,
                                self._max_curvature_between(max(0, i - 30), i),
                                max_kink)
                continue

            # It is not enough for the BRIDGE to be followable: the tail that
            # is KEPT must be followable too. The planner may
            # leave a turn tighter than the vehicle's minimum radius in
            # the last points (the ones that curve to reach the goal),
            # and keeping them would mean asking the car for something it cannot
            # do, right in the finish zone.
            tail_kappa = self._max_curvature_between(max(0, i - 30), i)
            if tail_kappa > max_kappa:
                if fallback is None or max_kink < fallback[6]:
                    fallback = (trim, i, samples, kappa, gap, tail_kappa, max_kink)
                continue

            best = (trim, i, samples, kappa, gap, tail_kappa, max_kink)
            break

        if best is None and fallback is not None:
            # No trim leaves a clean tail within loop_max_trim.
            # The best available bridge is used and a warning is issued, because the
            # problem lies in the generated path, not in the closing.
            best = fallback
            self.get_logger().warn(
                f'Non-ideal bridge: tail curvature {fallback[5]:.2f} 1/m '
                f'(limit {max_kappa:.2f}), joint kink '
                f'{math.degrees(fallback[6]):.0f}° (limit '
                f'{math.degrees(self.loop_max_kink_rad):.0f}°). Using the best '
                f'available; consider loop_bridge_mode:="hermite".')

        if best is None:
            self.get_logger().warn(
                'No feasible bridge found to close the loop; the path '
                'stays open. Check the goal position or increase loop_max_trim.')
            return

        trim, i, samples, kappa, gap, tail_kappa, max_kink = best

        # Resample the bridge at the same spacing as the rest of the path,
        # excluding the endpoints (they already exist as path[i] and path[0]).
        bridge = self._resample_by_arclength(samples, spacing)

        new_xy = self.path_xy[:i + 1] + bridge
        new_yaw = self._compute_yaw_from_points(new_xy + [self.path_xy[0]])[:len(new_xy)]

        self.path_xy = new_xy
        self.path_yaw = new_yaw
        self.path_is_loop = True

        self.get_logger().info(
            f'Loop closed: {trim} tail point(s) trimmed, '
            f'{len(bridge)} bridge point(s) inserted over a gap of '
            f'{gap:.2f} m in "{self.loop_bridge_mode}" mode '
            f'(bridge curvature {kappa:.2f} 1/m, tail {tail_kappa:.2f} 1/m, '
            f'joint kink {math.degrees(max_kink):.0f}°). '
            f'Final path: {len(self.path_xy)} points.')

    def _max_curvature_between(self, i0, i1, window_m=0.5):
        """Maximum sustained curvature between two indices of the current array.

        The heading change is measured over a window of ~window_m meters of
        arc instead of between consecutive points. An isolated single-point
        spike (typical of a "kink" left by the smoother when forced to pass
        exactly through the goal) is not something the vehicle has to follow:
        Pure Pursuit averages it within its lookahead. What does matter
        is curvature sustained over several decimeters, which is
        what this computation detects.
        """
        max_kappa = 0.0
        i0 = max(0, i0)
        i1 = min(i1, len(self.path_xy) - 1)
        for i in range(i0, i1):
            traveled = 0.0
            j = i
            while j < i1 and traveled < window_m:
                traveled += math.hypot(self.path_xy[j + 1][0] - self.path_xy[j][0],
                                       self.path_xy[j + 1][1] - self.path_xy[j][1])
                j += 1
            if j == i or traveled < 1e-6:
                continue
            dtheta = normalize_angle(self.path_yaw[j] - self.path_yaw[i])
            max_kappa = max(max_kappa, abs(dtheta) / traveled)
        return max_kappa

    def _bridge_samples(self, x0, y0, yaw0, x1, y1, yaw1, scale, n_samples=200):
        """Generate the bridge according to loop_bridge_mode.

        In "straight" mode the bridge is the direct joint. Heading kinks
        at the ends are absorbed by Pure Pursuit within its
        lookahead, so there is no need to force tangent continuity if
        the gap is short and the track wide.
        """
        if self.loop_bridge_mode == 'straight':
            return [(x0 + (x1 - x0) * k / n_samples,
                     y0 + (y1 - y0) * k / n_samples)
                    for k in range(n_samples + 1)]
        return self._hermite_samples(x0, y0, yaw0, x1, y1, yaw1, scale, n_samples)

    @staticmethod
    def _hermite_samples(x0, y0, yaw0, x1, y1, yaw1, scale, n_samples=200):
        """Cubic Hermite spline between two poses, respecting the tangents.
        Guarantees heading continuity at both joints (C1)."""
        mx0, my0 = math.cos(yaw0) * scale, math.sin(yaw0) * scale
        mx1, my1 = math.cos(yaw1) * scale, math.sin(yaw1) * scale
        out = []
        for k in range(n_samples + 1):
            t = k / n_samples
            t2, t3 = t * t, t * t * t
            h00 = 2 * t3 - 3 * t2 + 1
            h10 = t3 - 2 * t2 + t
            h01 = -2 * t3 + 3 * t2
            h11 = t3 - t2
            out.append((h00 * x0 + h10 * mx0 + h01 * x1 + h11 * mx1,
                        h00 * y0 + h10 * my0 + h01 * y1 + h11 * my1))
        return out

    @staticmethod
    def _max_discrete_curvature(samples):
        max_kappa = 0.0
        for k in range(1, len(samples) - 1):
            ax = samples[k][0] - samples[k - 1][0]
            ay = samples[k][1] - samples[k - 1][1]
            bx = samples[k + 1][0] - samples[k][0]
            by = samples[k + 1][1] - samples[k][1]
            ds = math.hypot(bx, by)
            if ds < 1e-9 or math.hypot(ax, ay) < 1e-9:
                continue
            dtheta = normalize_angle(math.atan2(by, bx) - math.atan2(ay, ax))
            max_kappa = max(max_kappa, abs(dtheta) / ds)
        return max_kappa

    @staticmethod
    def _resample_by_arclength(samples, spacing):
        """Resample a dense polyline at uniform spacing,
        excluding the first and last points (which already exist in the path)."""
        out = []
        acc = 0.0
        for k in range(1, len(samples)):
            seg = math.hypot(samples[k][0] - samples[k - 1][0],
                             samples[k][1] - samples[k - 1][1])
            acc += seg
            if acc >= spacing:
                out.append(samples[k])
                acc = 0.0
        # The last point of the bridge coincides with path[0]; it is dropped so
        # it is not duplicated when wrapping around the modulo.
        if out and math.hypot(out[-1][0] - samples[-1][0],
                              out[-1][1] - samples[-1][1]) < spacing * 0.5:
            out.pop()
        return out

    def _find_nearest_index(self, x, y):
        n = len(self.path_xy)
        window = 40

        best_idx = 0
        best_dist = float('inf')
        hit_edge = False

        if self.path_is_loop:
            # In loop mode the window wraps around: the nearest point may be
            # "before" index 0 (i.e. at the end of the array).
            for off in range(-window, window + 1):
                i = (self._nearest_idx_hint + off) % n
                px, py = self.path_xy[i]
                d = (px - x) ** 2 + (py - y) ** 2
                if d < best_dist:
                    best_dist = d
                    best_idx = i
                    hit_edge = (off in (-window, window))
        else:
            start = max(0, self._nearest_idx_hint - window)
            end = min(n, self._nearest_idx_hint + window)
            best_idx = start
            for i in range(start, end):
                px, py = self.path_xy[i]
                d = (px - x) ** 2 + (py - y) ** 2
                if d < best_dist:
                    best_dist = d
                    best_idx = i
            hit_edge = best_idx in (start, end - 1)

        if hit_edge:
            for i in range(n):
                px, py = self.path_xy[i]
                d = (px - x) ** 2 + (py - y) ** 2
                if d < best_dist:
                    best_dist = d
                    best_idx = i

        self._nearest_idx_hint = best_idx
        return best_idx, math.sqrt(best_dist)

    def _find_lookahead_point(self, idx, lookahead_dist):
        """First point of the path, searching forward from `idx`,
        whose straight-line distance to `idx` is >= lookahead_dist.
        In loop mode the search wraps around through index 0, so
        the controller never runs out of points ahead."""
        n = len(self.path_xy)
        x0, y0 = self.path_xy[idx]

        if self.path_is_loop:
            for step in range(1, n):
                j = (idx + step) % n
                xj, yj = self.path_xy[j]
                if math.hypot(xj - x0, yj - y0) >= lookahead_dist:
                    return j
            return (idx + 1) % n

        j = idx
        while j < n - 1:
            xj, yj = self.path_xy[j]
            if math.hypot(xj - x0, yj - y0) >= lookahead_dist:
                return j
            j += 1
        return n - 1

    def _signed_cross_track_error(self, x, y, idx):
        px, py = self.path_xy[idx]
        path_yaw = self.path_yaw[idx]
        dx = x - px
        dy = y - py
        return -math.sin(path_yaw) * dx + math.cos(path_yaw) * dy

    def _estimate_curvature(self, idx):
        n = len(self.path_xy)
        if self.path_is_loop:
            j = (idx + self.lookahead_curvature_pts) % n
        else:
            j = min(idx + self.lookahead_curvature_pts, n - 1)
        if j == idx:
            return 0.0
        dyaw = normalize_angle(self.path_yaw[j] - self.path_yaw[idx])
        px, py = self.path_xy[idx]
        qx, qy = self.path_xy[j]
        ds = math.hypot(qx - px, qy - py)
        if ds < 1e-3:
            return 0.0
        return abs(dyaw) / ds

    def _max_curvature_ahead(self, idx, lookahead_m):
        """Maximum curvature between `idx` and `idx` + lookahead_m (in meters),
        sampled with the same local window as `_estimate_curvature`.
        Unlike using a single pair of widely separated points (which
        becomes unstable if the segment reverses direction, as in a
        tight hairpin), this detects the tightest upcoming segment
        in advance, in order to brake BEFORE reaching it instead of
        reacting only once already at the tightest point."""
        n = len(self.path_xy)
        max_kappa = 0.0
        traveled = 0.0
        steps = 0
        j = idx
        while traveled < lookahead_m and steps < n - 1:
            kappa = self._estimate_curvature(j)
            if kappa > max_kappa:
                max_kappa = kappa
            nxt = (j + 1) % n if self.path_is_loop else j + 1
            if not self.path_is_loop and nxt > n - 1:
                break
            px, py = self.path_xy[j]
            qx, qy = self.path_xy[nxt]
            traveled += math.hypot(qx - px, qy - py)
            j = nxt
            steps += 1
        return max_kappa

    def _publish_zero_commands(self):
        self.steering_pub.publish(Float32(data=0.0))
        self.throttle_pub.publish(Float32(data=0.0))
        self._prev_steering_norm = 0.0
        self._prev_throttle = 0.0

    def _speed_from_history(self, now_sec):
        """Speed = displacement between the oldest and the most recent
        pose in the window, divided by the time separating them.

        Two important details:

        - Computing it as dist/dt between TWO CONSECUTIVE poses makes it very
          noisy: with irregular /ips, two samples 50 ms apart give an
          absurd value. That noise reached the PID, which switched the
          throttle on and off (the jerky motion).

        - Summing the length of each segment does not work either: since each
          |segment| is positive, position noise ACCUMULATES instead of
          cancelling out and the speed ends up biased upwards. Using the
          displacement between the endpoints, the noise only affects two
          points and is spread over the whole window.

        In curves the straight-line displacement slightly underestimates the
        arc traveled, but for ~1 s windows at these speeds the
        difference is a few percentage points: much smaller than the noise
        it removes.
        """
        while (len(self._pose_history) > 2 and
               (now_sec - self._pose_history[0][0]) > self.speed_window_sec):
            self._pose_history.popleft()

        if len(self._pose_history) < 2:
            return self._speed_estimate

        t0, x0, y0 = self._pose_history[0]
        t1, x1, y1 = self._pose_history[-1]
        span = t1 - t0
        if span < 1e-3:
            return self._speed_estimate
        return math.hypot(x1 - x0, y1 - y0) / span

    def _update_speed_estimate(self, x, y, now_sec):
        """Estimate the vehicle speed from successive poses.

        This is the most delicate part of the node: /ips publishes at ~1.4 Hz while
        the TF is republished at 20 Hz, so most cycles see the
        SAME position. Distinguishing "no new sample arrived" from "the car
        is stopped" is what makes the speed loop work.
        """
        min_move_eps = 0.01  # meters
        STALE_TIMEOUT = 2.0  # seconds

        self._pose_is_fresh = False

        if self._last_pos is None or self._last_time is None:
            self._last_pos = (x, y)
            self._last_time = now_sec
            self._last_real_update_time = now_sec
            self._pose_history.clear()
            self._pose_history.append((now_sec, x, y))
            return

        dist = math.hypot(x - self._last_pos[0], y - self._last_pos[1])

        if dist > min_move_eps:
            dt_speed = now_sec - self._last_time

            # The jump threshold scales with elapsed time: with /ips
            # at ~1.4Hz a legitimate jump can be several meters. It is only
            # teleportation if the implied speed is impossible.
            plausible_jump = self.max_plausible_speed * max(dt_speed, 0.05)
            is_teleport = dist > max(2.0, plausible_jump * 1.5)

            if is_teleport:
                self._pose_history.clear()
                self._pose_history.append((now_sec, x, y))
                self._speed_estimate = 0.0
                self.steer_pid.reset()
                self.speed_pid.reset()
                self._last_pid_correction = 0.0
                self._nearest_idx_hint = 0
            else:
                self._pose_history.append((now_sec, x, y))
                self._speed_estimate = self._speed_from_history(now_sec)
                self._pose_is_fresh = True

            self._last_pos = (x, y)
            self._last_time = now_sec
            self._last_real_update_time = now_sec

        elif (self._last_real_update_time is not None and
                (now_sec - self._last_real_update_time) > STALE_TIMEOUT):
            # No movement for longer than /ips takes: the car
            # is really stopped, it is not just a missing sample.
            self._pose_history.append((now_sec, x, y))
            self._speed_estimate = self._speed_from_history(now_sec)
            self._pose_is_fresh = True

    def _control_loop(self):
        if not self.path_ready or len(self.path_xy) < 2:
            return

        try:
            tf = self.tf_buffer.lookup_transform(
                self.map_frame, self.vehicle_frame, rclpy.time.Time()
            )
        except TransformException as exc:
            # Without this warning the node exited every cycle silently and
            # looked "frozen": it loaded the path and never printed anything again.
            # The usual cause is that sim_tf_broadcaster_node is not
            # running, or that the bridge is not yet publishing /ips and /imu.
            now_sec = self.get_clock().now().nanoseconds * 1e-9
            if (now_sec - self._last_tf_error_log) >= 2.0:
                self._last_tf_error_log = now_sec
                self.get_logger().warn(
                    f'No transform {self.map_frame} -> {self.vehicle_frame}: {exc}. '
                    f'Is sim_tf_broadcaster_node running and the bridge publishing?')
            self._publish_zero_commands()
            return

        tf_age = self.get_clock().now() - rclpy.time.Time.from_msg(tf.header.stamp)
        if tf_age.nanoseconds * 1e-9 > self.max_tf_age_sec:
            # The map->vehicle transform has not been updated for a
            # while (e.g. the bridge/sim disconnected or the TF
            # broadcaster kept republishing old data). Continuing to
            # publish commands based on a stale pose would be driving
            # blind, so throttle/steering are cut and we wait.
            self._publish_zero_commands()
            self._recovering_from_stale = True
            if self.debug_logging and (
                self.get_clock().now().nanoseconds * 1e-9 - self._last_debug_log
            ) >= self.debug_period:
                self._last_debug_log = self.get_clock().now().nanoseconds * 1e-9
                self.get_logger().warn(
                    f'Stale TF for {self.vehicle_frame} '
                    f'({tf_age.nanoseconds * 1e-9:.2f}s) — stopping for safety.')
            return

        x = tf.transform.translation.x
        y = tf.transform.translation.y
        q = tf.transform.rotation
        yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)

        now = self.get_clock().now()
        now_sec = now.nanoseconds * 1e-9

        if self._recovering_from_stale:
            # The pose is back after an outage. During the outage the car
            # kept moving "blindly", so its actual heading may
            # have diverged a lot from the path and the stored index
            # is no longer valid. The accumulated state is discarded to prevent
            # the first cycle after recovery from producing a full-authority
            # steering whip.
            self._recovering_from_stale = False
            self._nearest_idx_hint = 0
            self.steer_pid.reset()
            self.speed_pid.reset()
            self._last_pid_correction = 0.0
            self._pose_history.clear()
            self._pose_history.append((now_sec, x, y))
            self._speed_estimate = 0.0
            self._last_pos = (x, y)
            self._last_time = now_sec
            self._last_real_update_time = now_sec

        self._update_speed_estimate(x, y, now_sec)

        # ---- Latency compensation (dead reckoning) ----
        # The pose we just read may be up to ~0.7s old
        # (/ips publishes at ~1.4Hz). Controlling on it means aiming at
        # where the car WAS, not where it is: at 1.3 m/s that is ~0.9 m of
        # lag, more than the whole lookahead. Here we project the pose
        # forward with the bicycle model before computing the
        # steering command.
        x_ctrl, y_ctrl, yaw_ctrl = x, y, yaw
        pose_age = 0.0
        if self.latency_compensation and self._last_real_update_time is not None:
            pose_age = min(now_sec - self._last_real_update_time,
                           self.max_prediction_sec)
            if pose_age > 1e-3 and self._speed_estimate > 1e-3:
                # Actual steering angle from the last published normalized
                # command (steering_norm = sign * ang / max).
                steer_angle_prev = (self._prev_steering_norm
                                    * self.max_steering_angle_rad
                                    * self.steering_sign)
                yaw_rate = (self._speed_estimate
                            * math.tan(steer_angle_prev) / self.wheelbase_m)
                yaw_ctrl = normalize_angle(yaw + yaw_rate * pose_age)
                # Integrate using the mean heading of the interval so that the
                # projection follows the arc rather than a straight line, which is where
                # the error in curves was most noticeable.
                yaw_mid = normalize_angle(yaw + 0.5 * yaw_rate * pose_age)
                travel = self._speed_estimate * pose_age
                x_ctrl = x + travel * math.cos(yaw_mid)
                y_ctrl = y + travel * math.sin(yaw_mid)

        if self._speed_estimate < self.stall_speed_threshold:
            if self._stall_since is None:
                self._stall_since = now_sec
            elif (now_sec - self._stall_since) > self.stall_timeout:
                self.steer_pid.reset()
                self.speed_pid.reset()
                self._last_pid_correction = 0.0
                self._stall_since = now_sec
        else:
            self._stall_since = None

        idx, _ = self._find_nearest_index(x_ctrl, y_ctrl)
        path_yaw = self.path_yaw[idx]

        cross_track_error = self.cross_track_sign * self._signed_cross_track_error(
            x_ctrl, y_ctrl, idx)
        heading_error = normalize_angle(path_yaw - yaw_ctrl)

        # Effective k_cte: boosted in tight curves (high local curvature)
        # to give more correction authority there, without destabilizing the
        # straight segments (where curvature ~ 0 and k_cte stays at its base value).
        curvature = self._estimate_curvature(idx)
        effective_k_cte = self.k_cte + self.k_cte_curve_gain * curvature

        dt = self.control_period

        # ---------------- Steering law ----------------
        if self.use_pure_pursuit:
            # Pure Pursuit: aims at a point further ahead on the path instead
            # of mixing heading_error + lateral term. The steering
            # angle comes straight from the car→point triangle geometry,
            # so it does not depend on both terms "having the same sign"
            # as in Stanley — it is robust even in hairpins where the
            # car's heading is not yet aligned with the path's.
            lookahead_dist = max(self.min_lookahead_m,
                                 self.lookahead_speed_gain * self._speed_estimate)
            target_idx = self._find_lookahead_point(idx, lookahead_dist)
            tx, ty = self.path_xy[target_idx]
            dx_l = tx - x_ctrl
            dy_l = ty - y_ctrl
            local_x = math.cos(yaw_ctrl) * dx_l + math.sin(yaw_ctrl) * dy_l
            local_y = -math.sin(yaw_ctrl) * dx_l + math.cos(yaw_ctrl) * dy_l
            Ld = math.hypot(local_x, local_y)
            if Ld < 1e-3:
                steering_angle = 0.0
            else:
                alpha = math.atan2(local_y, local_x)
                steering_angle = math.atan2(2.0 * self.wheelbase_m * math.sin(alpha), Ld)
            steering_angle = max(-self.max_steering_angle_rad,
                                 min(self.max_steering_angle_rad, steering_angle))
        else:
            lateral_term = math.atan2(effective_k_cte * cross_track_error,
                                      self._speed_estimate + self.speed_epsilon)

            heading_weight = 1.0
            if self.heading_weight_speed_ref > 0.0:
                heading_weight = max(self.heading_weight_min,
                                     min(1.0, self._speed_estimate / self.heading_weight_speed_ref))

            combined_error = heading_weight * heading_error + lateral_term
            steering_angle = self.steer_pid.update(combined_error, dt)

        steering_norm_raw = self.steering_sign * (steering_angle / self.max_steering_angle_rad)
        steering_norm_raw = max(-1.0, min(1.0, steering_norm_raw))

        max_delta = self.max_steering_rate * dt
        steering_norm = self._prev_steering_norm + max(
            -max_delta, min(max_delta, steering_norm_raw - self._prev_steering_norm)
        )
        self._prev_steering_norm = steering_norm

        # ---------------- Speed law ----------------
        # Brake in anticipation: use the tightest curvature that appears
        # within speed_lookahead_m meters ahead (not just the local
        # curvature at idx), to reduce speed BEFORE reaching
        # a tight hairpin instead of reacting while already in it.
        braking_curvature = curvature
        if self.speed_lookahead_m > 0.0:
            braking_curvature = max(curvature, self._max_curvature_ahead(idx, self.speed_lookahead_m))

        target_speed = self.base_speed / (1.0 + self.curvature_gain * braking_curvature)
        target_speed = max(self.min_speed, min(self.base_speed, target_speed))

        speed_error = target_speed - self._speed_estimate

        # The speed PID is ONLY updated when a new pose has arrived.
        # With the loop at 10Hz and /ips at ~1.4Hz, updating it every cycle
        # meant integrating the same old error ~7 times: that is what
        # drove the throttle to 1.000 with the car still stopped.
        if self._pose_is_fresh:
            self._last_pid_correction = self.speed_pid.update(speed_error, dt)

        # Feedforward: provides the operating point (throttle needed to
        # sustain target_speed) and the PID only corrects the difference. Without
        # it all the effort fell on the integral, which is the slowest
        # term and the most prone to windup.
        throttle_ff = self.throttle_ff_per_mps * target_speed
        throttle_raw = throttle_ff + self._last_pid_correction
        throttle_raw = max(self.min_throttle, min(self.max_throttle, throttle_raw))

        max_dthrottle = self.max_throttle_rate * dt
        throttle = self._prev_throttle + max(
            -max_dthrottle, min(max_dthrottle, throttle_raw - self._prev_throttle)
        )
        throttle = max(self.min_throttle, min(self.max_throttle, throttle))
        self._prev_throttle = throttle

        steer_msg = Float32()
        steer_msg.data = float(steering_norm)
        self.steering_pub.publish(steer_msg)

        throttle_msg = Float32()
        throttle_msg.data = float(throttle)
        self.throttle_pub.publish(throttle_msg)

        if self.debug_logging and (now_sec - self._last_debug_log) >= self.debug_period:
            self._last_debug_log = now_sec
            self.get_logger().info(
                f'idx={idx:4d} | e_y={cross_track_error:+.3f} m | e_head={heading_error:+.3f} rad | '
                f'steer_cmd={steering_norm:+.3f} | v_est={self._speed_estimate:.2f} | '
                f'v_target={target_speed:.2f} | curv={braking_curvature:.2f} | '
                f'thr={throttle:.3f} (ff={throttle_ff:.3f} pid={self._last_pid_correction:+.3f}) | '
                f'age={pose_age:.2f}s | lap={self.lap_count}'
            )

        self._update_lap_tracking(x, y, now)

    def _update_lap_tracking(self, x, y, now):
        start_x, start_y = self.path_xy[0]
        dist_to_start = math.hypot(x - start_x, y - start_y)

        if self.race_start_time is None:
            self.race_start_time = now
            self.lap_start_time = now

        if not self.away_from_start:
            if dist_to_start > self.lap_exit_radius:
                self.away_from_start = True
        else:
            if dist_to_start < self.lap_trigger_radius:
                elapsed = (now.nanoseconds - self.lap_start_time.nanoseconds) * 1e-9
                if elapsed > self.min_lap_time:
                    self.lap_count += 1
                    self._lap_times.append(elapsed)

                    is_best = (self.best_lap_time is None or
                               elapsed < self.best_lap_time)
                    if is_best:
                        self.best_lap_time = elapsed

                    # The marker is only shown when a previous time is
                    # beaten, not on the first lap (which is the "best"
                    # simply because there is nothing to compare it with).
                    marker = '  ⭐ best time' if (
                        is_best and self.lap_count > 1) else ''

                    self.get_logger().info(
                        f'🏁 Lap {self.lap_count} completed | '
                        f'time: {elapsed:.3f} s{marker}')

                    self.lap_start_time = now
                    self.away_from_start = False


def main(args=None):
    rclpy.init(args=args)
    node = PIDControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()