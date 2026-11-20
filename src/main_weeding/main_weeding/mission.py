"""Look-ahead weeding mission.

1. Move the arm to a look pose (camera pointing down at the ground in front of the arm).
2. Drive slowly forward until green_spotter reports green in `spot_frames` frames in a row.
3. Enter: green is spotted as soon as it enters the image's leading edge, partly cut off, so its
   measured position would be wrong. Keep driving until its box (green_spotter's /green_target) is
   `edge_margin` clear of that edge, i.e. the whole plant is in view.
4. Measure: stop, wait `measure_settle`, average the plant's forward offset from the image centre
   (metres on the ground) over `measure_samples` new frames. Standing still, so no motion blur and
   no need to match frame times to odometry.
5. Approach: drive that averaged distance, so the camera ends up above the plant.
6. Stop, settle, run one RemoveWeed cycle (the sweep) on the arm (/arm/remove_weed).
7. Back to 1. Green is ignored until the rover has driven `clear_distance` past the last stop, or a
   weed the arm missed (NO_WEED_FOUND, LOST_TARGET...) would stop it on the same spot forever.

Velocity goes out on /cmd_vel, twist_mux's lowest-priority input, so holding the joystick's enable
button always overrides the mission. While the arm works, zero velocity is published so the rover
holds still (RemoveWeed requires that).

The look pose is commanded the way the task controller commands its scan pose: one TCP target on
/arm/desired_tcp_pose_euler (live_ik_streamer does the IK), checked with the arm's forward kinematics
on /arm/joint_states. The task controller publishes nothing while idle, so the two never fight.

The mission ends with the rover stopped when: max_stops cycles are done, max_search_distance is
driven without seeing green, the arm doesn't reach the look pose, the arm reports ARM_FAULT, or the
arm server rejects goals -- driving on with the arm in an unknown pose is not safe.
"""

import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from robot_arm_control.ForwardKinematics import forward_kinematics
from robot_arm_interfaces.action import RemoveWeed
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32MultiArray, Float64MultiArray


OUTCOME_NAMES = {
    RemoveWeed.Result.EXTRACTED: 'EXTRACTED',
    RemoveWeed.Result.NO_WEED_FOUND: 'NO_WEED_FOUND',
    RemoveWeed.Result.LOST_TARGET: 'LOST_TARGET',
    RemoveWeed.Result.UNREACHABLE: 'UNREACHABLE',
    RemoveWeed.Result.PLUNGE_BLOCKED: 'PLUNGE_BLOCKED',
    RemoveWeed.Result.ARM_FAULT: 'ARM_FAULT',
    RemoveWeed.Result.CANCELED: 'CANCELED',
}

ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']

# States
WAIT_READY = 'WAIT_READY'
LOOK = 'LOOK'            # arm moving to the look pose, rover still
SEARCHING = 'SEARCHING'  # driving slowly, watching for green
ENTERING = 'ENTERING'    # green spotted at the edge, driving on until the whole plant is in view
MEASURING = 'MEASURING'  # stopped, averaging the plant's position
APPROACH = 'APPROACH'    # driving the averaged distance, until the camera is above the plant
SETTLING = 'SETTLING'
ARM_BUSY = 'ARM_BUSY'
DONE = 'DONE'


class Mission(Node):

    def __init__(self):
        super().__init__('mission')

        self.speed = self.declare_parameter('speed', 0.1).value                  # [m/s] while searching; negative drives backwards
        # After a stop the plant is below the camera centre; it is out of view only after half the
        # image's ground length along the driving direction (1.26 m / 2 = 0.63 m from the look pose)
        # plus its own size. Less would re-trigger on a missed weed straight away.
        self.clear_distance = self.declare_parameter('clear_distance', 0.8).value  # [m] driven after a stop before green counts again
        # Which image direction points to the rover's front: 'up', 'down', 'left' or 'right'.
        # 'right', measured 2026-11-20: driving forward, the floor and a plant moved left in the
        # image (plant at right +0.58 m -> +0.43 m, its up/down offset unchanged). The earlier guess
        # 'up' made the mission drive the plant's sideways offset instead.
        self.forward_axis = self.declare_parameter('forward_axis', 'right').value
        self.approach_offset = self.declare_parameter('approach_offset', 0.0).value  # [m] added to the computed approach
        self.approach_max = self.declare_parameter('approach_max', 0.9).value        # [m] cap on one approach (a plant is seen up to ~0.63 m ahead)
        self.edge_margin = self.declare_parameter('edge_margin', 0.05).value      # plant box this far (share of the image) from the leading edge
        self.enter_max = self.declare_parameter('enter_max', 0.6).value           # [m] give up waiting for 'clear of the edge' (huge plant) and measure anyway
        self.measure_samples = self.declare_parameter('measure_samples', 10).value  # frames averaged
        self.measure_settle = self.declare_parameter('measure_settle', 0.5).value   # [s] standstill before sampling
        self.measure_timeout = self.declare_parameter('measure_timeout', 3.0).value  # [s] for the samples, after settling
        self.max_search_distance = self.declare_parameter('max_search_distance', 2.0).value  # [m] without green -> end
        self.spot_frames = self.declare_parameter('spot_frames', 3).value        # consecutive green frames to stop
        self.green_timeout = self.declare_parameter('green_timeout', 1.0).value  # [s] without green_spotter -> hold still
        self.settle_time = self.declare_parameter('settle_time', 1.0).value      # [s] standstill before the arm starts
        self.search_timeout = self.declare_parameter('search_timeout', 0.0).value  # [s] arm sweep, 0 = arm's default
        self.max_stops = self.declare_parameter('max_stops', 0).value            # 0 = unlimited
        self.odom_timeout = self.declare_parameter('odom_timeout', 0.5).value    # [s]
        self.rate = self.declare_parameter('rate', 20.0).value                   # [Hz], must beat twist_mux's 0.5 s timeout
        # Look pose, in the arm's base frame (same frame as the task controller's sweep). Default: the
        # middle of the sweep arc (radius 0.5 m, angle 0, scan height 0.10 m), so whatever is seen here
        # is inside what the sweep covers -- and the arm already reaches this pose during every sweep.
        self.look_x = self.declare_parameter('look_x', 0.5).value
        self.look_y = self.declare_parameter('look_y', 0.0).value
        self.look_z = self.declare_parameter('look_z', 0.10).value
        self.look_tolerance = self.declare_parameter('look_tolerance', 0.01).value  # [m], the task controller's
        self.look_timeout = self.declare_parameter('look_timeout', 15.0).value      # [s]

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.tcp_pub = self.create_publisher(Float64MultiArray, '/arm/desired_tcp_pose_euler', 10)
        self.create_subscription(Odometry, '/diff_cont/odom', self.odom_callback, 10)
        self.create_subscription(JointState, '/arm/joint_states', self.joint_callback, 10)
        self.create_subscription(Bool, '/green_spotted', self.green_callback, 10)
        self.create_subscription(Float32MultiArray, '/green_target', self.target_callback, 10)
        if self.forward_axis not in ('up', 'down', 'left', 'right'):
            raise ValueError(f"forward_axis must be up, down, left or right, not {self.forward_axis!r}")
        self.arm_client = ActionClient(self, RemoveWeed, '/arm/remove_weed')

        self.state = WAIT_READY
        self.pose = None             # latest (x, y) from odom
        self.last_odom_time = None
        self.joints = None           # latest arm joints [q1..q5, 0]
        self.green_streak = 0        # consecutive green frames
        self.last_green_time = None
        self.target = None           # latest /green_target data
        self.target_time = None
        self.samples = []            # forward offsets collected while MEASURING
        self.enter_start = None
        self.approach_distance = 0.0
        self.approach_start = None
        self.leg_start = None        # where the current search leg began
        self.state_since = self.now()
        self.stops_done = 0
        self.rejections = 0
        self.goal_handle = None
        self.last_feedback = None
        self.last_wait_log = None

        self.timer = self.create_timer(1.0 / self.rate, self.step)
        self.get_logger().info(
            f"Mission: arm to look pose ({self.look_x:.2f}, {self.look_y:.2f}, {self.look_z:.2f}), drive at "
            f"{self.speed:.2f} m/s until green, then RemoveWeed; stops: "
            f"{'unlimited' if self.max_stops == 0 else self.max_stops}, "
            f"give up after {self.max_search_distance:.1f} m without green")

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def set_state(self, state):
        self.get_logger().info(f"{self.state} -> {state}")
        self.state = state
        self.state_since = self.now()

    # ---------------- Inputs ----------------

    def odom_callback(self, msg):
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        self.last_odom_time = self.now()

    def odom_fresh(self):
        return self.last_odom_time is not None and self.now() - self.last_odom_time < self.odom_timeout

    def joint_callback(self, msg):
        if all(name in msg.name for name in ARM_JOINTS):
            # forward_kinematics takes 6 joints; the 6th (removed) is always 0, as in the task controller.
            self.joints = [msg.position[msg.name.index(n)] for n in ARM_JOINTS] + [0.0]

    def green_callback(self, msg):
        self.last_green_time = self.now()
        self.green_streak = self.green_streak + 1 if msg.data else 0

    def target_callback(self, msg):
        self.target = list(msg.data)
        self.target_time = self.now()
        # Only frames taken after the rover has settled count; each message is one sample.
        if self.state == MEASURING and self.now() - self.state_since >= self.measure_settle:
            self.samples.append(self.forward_offset())

    def target_fresh(self, max_age=0.5):
        return self.target_time is not None and self.now() - self.target_time < max_age

    def forward_offset(self):
        """How far ahead of the camera centre the green patch is, along the driving direction [m]."""
        right_m, down_m = self.target[0], self.target[1]
        return {'up': -down_m, 'down': down_m, 'left': -right_m, 'right': right_m}[self.forward_axis]

    def clear_of_leading_edge(self):
        """Whether the plant's box is edge_margin away from the image edge it enters through."""
        left, top, right, bottom = self.target[3:7]
        return {'up': top, 'down': 1.0 - bottom,
                'left': left, 'right': 1.0 - right}[self.forward_axis] >= self.edge_margin

    def green_fresh(self):
        return self.last_green_time is not None and self.now() - self.last_green_time < self.green_timeout

    def publish_velocity(self, linear_x):
        msg = Twist()
        msg.linear.x = float(linear_x)
        self.cmd_pub.publish(msg)

    def look_error(self):
        tcp = forward_kinematics(self.joints)
        return math.dist((tcp[0, 3], tcp[1, 3], tcp[2, 3]), (self.look_x, self.look_y, self.look_z))

    # ---------------- State machine ----------------

    def step(self):
        if self.state == WAIT_READY:
            missing = [name for name, ok in (
                ('/diff_cont/odom', self.odom_fresh()),
                ('/arm/remove_weed', self.arm_client.server_is_ready()),
                ('/arm/joint_states', self.joints is not None),
                ('/green_spotted', self.green_fresh()),
            ) if not ok]
            if not missing:
                self.get_logger().info("Odometry, arm and green spotter are up. Starting.")
                self.set_state(LOOK)
            elif self.last_wait_log is None or self.now() - self.last_wait_log > 5.0:
                self.last_wait_log = self.now()
                self.get_logger().info(f"Waiting for: {' '.join(missing)}")

        elif self.state == LOOK:
            self.publish_velocity(0.0)
            # Same message the task controller sends: pointing straight down (roll = pi), wrist
            # aligned with the base (yaw = atan2(y, x)).
            self.tcp_pub.publish(Float64MultiArray(data=[
                float(self.look_x), float(self.look_y), float(self.look_z),
                math.pi, 0.0, math.atan2(self.look_y, self.look_x)]))
            if self.look_error() <= self.look_tolerance:
                self.get_logger().info("Arm at the look pose.")
                self.start_leg()
            elif self.now() - self.state_since > self.look_timeout:
                self.finish(f"arm did not reach the look pose in {self.look_timeout:.0f} s "
                            f"(still {100 * self.look_error():.1f} cm off)")

        elif self.state == SEARCHING:
            if not self.odom_fresh() or not self.green_fresh():
                # Without odometry we don't know how far we went; without the green spotter we'd drive
                # blind past weeds. Hold still until both come back.
                self.publish_velocity(0.0)
                self.get_logger().warn(
                    f"{'Odometry' if not self.odom_fresh() else 'Green spotter'} lost, holding still.",
                    throttle_duration_sec=2.0)
                return
            travelled = math.hypot(self.pose[0] - self.leg_start[0], self.pose[1] - self.leg_start[1])
            armed = self.stops_done == 0 or travelled >= self.clear_distance
            if armed and self.green_streak >= self.spot_frames:
                self.get_logger().info(f"Green spotted after {travelled:.2f} m, waiting until it is fully in view.")
                self.enter_start = self.pose
                self.set_state(ENTERING)
            elif travelled >= self.max_search_distance:
                self.finish(f"drove {travelled:.2f} m without spotting green", error=False)
            else:
                self.publish_velocity(self.speed)

        elif self.state == ENTERING:
            if not self.odom_fresh() or not self.green_fresh():
                self.publish_velocity(0.0)
                self.get_logger().warn("Odometry or green spotter lost, holding still.", throttle_duration_sec=2.0)
                return
            entered = math.hypot(self.pose[0] - self.enter_start[0], self.pose[1] - self.enter_start[1])
            if not self.target_fresh(1.0):
                # Gone again (a speck, or it left through a side edge): keep searching.
                self.get_logger().info("Green disappeared before it was fully in view, searching on.")
                self.green_streak = 0
                self.set_state(SEARCHING)
            elif self.target_fresh() and self.clear_of_leading_edge():
                self.publish_velocity(0.0)
                self.get_logger().info(f"Plant fully in view after {entered:.2f} m more. Measuring.")
                self.start_measuring()
            elif entered >= self.enter_max:
                self.publish_velocity(0.0)
                self.get_logger().warn(f"Plant still touches the image edge after {entered:.2f} m "
                                       "(bigger than the view?), measuring anyway.")
                self.start_measuring()
            else:
                self.publish_velocity(self.speed)

        elif self.state == MEASURING:
            self.publish_velocity(0.0)
            if len(self.samples) >= self.measure_samples:
                self.start_approach()
            elif self.now() - self.state_since > self.measure_settle + self.measure_timeout:
                if len(self.samples) >= 3:
                    self.get_logger().warn(f"Only {len(self.samples)}/{self.measure_samples} samples in time, using them.")
                    self.start_approach()
                else:
                    self.get_logger().warn("Plant not seen while standing still, searching on.")
                    self.green_streak = 0
                    self.set_state(SEARCHING)

        elif self.state == APPROACH:
            if not self.odom_fresh():
                self.publish_velocity(0.0)
                self.get_logger().warn("Odometry lost, holding still.", throttle_duration_sec=2.0)
                return
            done = math.hypot(self.pose[0] - self.approach_start[0], self.pose[1] - self.approach_start[1])
            if done >= self.approach_distance:
                self.publish_velocity(0.0)
                self.get_logger().info(f"Approached {done:.2f} m, camera should be above the plant. Stopping.")
                self.set_state(SETTLING)
            else:
                self.publish_velocity(self.speed)

        elif self.state == SETTLING:
            self.publish_velocity(0.0)
            if self.now() - self.state_since >= self.settle_time:
                self.send_arm_goal()

        elif self.state == ARM_BUSY:
            self.publish_velocity(0.0)

        # DONE: publish nothing; twist_mux times out and diff_cont stops the wheels.

    def start_measuring(self):
        self.samples = []
        self.set_state(MEASURING)

    def start_approach(self):
        n = len(self.samples)
        ahead = sum(self.samples) / n
        spread = max(self.samples) - min(self.samples)
        # Negative = the centre is already past the plant: no reversing, just stop.
        self.approach_distance = min(max(ahead + self.approach_offset, 0.0), self.approach_max)
        self.get_logger().info(
            f"Plant {ahead:.3f} m ahead of the camera centre (mean of {n}, spread {100 * spread:.1f} cm, "
            f"ground {self.target[2]:.2f} m below): driving {self.approach_distance:.2f} m on.")
        self.approach_start = self.pose
        self.set_state(APPROACH)

    def start_leg(self):
        self.leg_start = self.pose
        self.green_streak = 0
        self.set_state(SEARCHING)

    def finish(self, reason, error=True):
        self.publish_velocity(0.0)
        if error:
            self.get_logger().error(f"Mission stopped: {reason}")
        else:
            self.get_logger().info(f"Mission complete: {reason}")
        self.set_state(DONE)

    # ---------------- Arm action ----------------

    def send_arm_goal(self):
        if not self.arm_client.server_is_ready():
            self.finish("arm action server /arm/remove_weed disappeared")
            return
        goal = RemoveWeed.Goal()
        goal.search_timeout_s = float(self.search_timeout)
        self.last_feedback = None
        self.set_state(ARM_BUSY)
        self.get_logger().info(f"Stop {self.stops_done + 1}: sending RemoveWeed goal.")
        future = self.arm_client.send_goal_async(goal, feedback_callback=self.feedback_callback)
        future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.rejections += 1
            if self.rejections >= 3:
                self.finish("arm rejected the RemoveWeed goal 3 times (is a cycle already running?)")
            else:
                self.get_logger().warn("Arm rejected the goal, retrying.")
                self.set_state(SETTLING)
            return
        self.rejections = 0
        self.goal_handle = goal_handle
        goal_handle.get_result_async().add_done_callback(self.result_callback)

    def feedback_callback(self, feedback_msg):
        state = feedback_msg.feedback.state
        if state != self.last_feedback:
            self.last_feedback = state
            self.get_logger().info(f"Arm: {state}")

    def result_callback(self, future):
        self.goal_handle = None
        result = future.result().result
        outcome = OUTCOME_NAMES.get(result.outcome, str(result.outcome))
        self.stops_done += 1
        self.get_logger().info(f"Arm finished: {outcome} ({result.message})")

        if result.outcome == RemoveWeed.Result.ARM_FAULT:
            self.finish("arm reported ARM_FAULT")
        elif result.outcome == RemoveWeed.Result.CANCELED:
            self.finish("arm goal was canceled")
        elif self.max_stops and self.stops_done >= self.max_stops:
            self.finish(f"{self.stops_done} stop(s) done", error=False)
        else:
            # The cycle leaves the arm at the scan pose; go back to looking ahead before driving.
            self.set_state(LOOK)

    def shutdown(self):
        self.publish_velocity(0.0)
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()


def main(args=None):
    rclpy.init(args=args)
    node = Mission()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
