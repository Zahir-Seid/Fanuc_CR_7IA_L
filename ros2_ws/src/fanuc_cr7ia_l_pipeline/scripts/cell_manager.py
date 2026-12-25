#!/usr/bin/env python3
"""Runs the single-arm factory cell.

Cycle:
  1. Drive the board along the L-shaped belt to the camera stop.
  2. Let the inspection/decision pipeline publish a SortCommand.
  3. Drive the board on to the static staging table at the belt end.
  4. The sorter arm picks it from the staging table and places it in the
     bin chosen by the decision.
  5. Park the board and repeat.

The arm stands at world (0.85, 1.0) on a 0.127 m mounting surface, so
world points map to its base frame by subtracting (0.85, 1.0, 0.127).
The cell work surfaces are raised by the same 0.127 m so the validated
base-frame work heights (around z = 0.5 m) stay unchanged.

Belt drive is kinematic: the board is moved along the belt centreline with
Gazebo's set_pose service instead of VelocityControl. VelocityControl
overrides the board's velocity every physics step, which fights the
detachable joint that welds the board to the vacuum plate and ejects the
board. Setting the pose has no such conflict, and because the pose follows
the path centreline exactly the board cannot cut the corner.
"""

import bisect
import math
import time

import rclpy
from gz.transport13 import Node as GzNode
import gz.msgs10.boolean_pb2 as boolean_pb2
import gz.msgs10.empty_pb2 as empty_pb2
import gz.msgs10.pose_pb2 as pose_pb2
import gz.msgs10.stringmsg_pb2 as stringmsg_pb2
from rclpy.node import Node

from fanuc_cr7ia_l_demo.pick_place import PickPlace, make_pose
from fanuc_cr7ia_l_interfaces.msg import SortCommand
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool

# World coordinates (metres).
BELT_START = (-0.70, 0.0, 0.631)
STOP = (0.35, 0.75)           # camera stop (x, y)
STAGING = (0.35, 1.13)        # static staging table at the belt end
CORNER = (0.2, 0.15)          # belt corner arc centre
CORNER_RADIUS = 0.15
WORK_TOP = 0.627             # belt and staging table surface (0.50 + 0.127)
BIN_POS = {
    'accept': (1.10, 0.55),
    'reject': (1.10, 0.80),
    'review': (1.10, 1.05),
}
# Static stand table under the three bin floors (world centre and size).
BIN_TABLE_CENTER = (1.10, 0.80, 0.582)
BIN_TABLE_SIZE = (0.16, 0.66, 0.03)

BOARD_Z = WORK_TOP + 0.004    # board centre on the belt or a table
BOARD_HALF = 0.004
ARM_POS = (0.85, 1.0)
ARM_BASE_Z = 0.127            # base_link height above the world floor
# Park pose: HOME turned 90 degrees so the wrist (and the vacuum plate below
# tcp) is away from the belt, with a modest wrist swing from the zero spawn.
CELL_HOME = [1.5708, 0.42, 0.16, 0.0, 0.80, 0.0]

CONVEYOR_SPEED = 0.15
BOARD_VARIANTS = ['board_ok', 'board_missing_pad', 'board_bridge']
# Idle variants wait far away and below the floor, out of sight of the cell.
PARK_POS = {v: (6.0 + i, 8.0, -5.0) for i, v in enumerate(BOARD_VARIANTS)}

# Suction face heights used for the arm transfers. Both are measured from
# the belt/bin top surface; the board adds its own thickness (2 * BOARD_HALF).
PICK_CLEARANCE = 0.002   # plate just above the board top at the pick
PLACE_CLEARANCE = 0.02   # stay above the bin floor (IK collision margin)
# Bins closer to the arm base cannot be reached as low with the tool pointing
# down: upper arm and forearm self-collide. Release a little higher and let
# place_in_bin put the board on the bin floor.
BIN_PLACE_CLEARANCE = {
    'accept': 0.02,
    'reject': 0.05,
    'review': 0.10,
}
BIN_SLOT_OFFSET = 0.04   # two boards share a 0.16 m bin side by side


class CellManager(Node):
    def __init__(self):
        super().__init__('cell_manager')
        self.arm = PickPlace('arm_controller', namespace='',
                             velocity_scaling=0.08)

        self.board_x = None
        self.board_xy = {}
        self.nominal = BELT_START[:2]
        self.pending = None
        self.board_at_stop = False

        for variant in BOARD_VARIANTS:
            self.create_subscription(
                PoseStamped, f'/model/{variant}/pose',
                lambda m, v=variant: self.on_board_pose(m, v), 10)
        self.create_subscription(
            SortCommand, 'pcb/sort_command', self.on_sort_command, 10)
        self.board_at_stop_pub = self.create_publisher(
            Bool, 'cell/board_at_stop', 10)

        # Direct Gazebo transport: set_pose is a gz service, and the
        # vacuum attach/detach topics are gz topics.
        self.gz = GzNode()
        self.vacuum_state = {}
        self.vacuum_pubs = {}
        for variant in BOARD_VARIANTS:
            self.gz.subscribe(
                stringmsg_pb2.StringMsg,
                f'/model/{variant}/detachable_joint/state',
                lambda m, v=variant: self.on_vacuum_state(m, v))

        self.speed = float(self.declare_parameter(
            'conveyor_speed', CONVEYOR_SPEED).value)
        # Keep the board at the stop at least this long so the annotated
        # inspection result stays on the camera panel.
        self.inspection_hold = float(self.declare_parameter(
            'inspection_hold', 10.0).value)
        # Keep the verdict on the panel at least this long after the decision,
        # even when slow (CPU) inference already used up inspection_hold.
        self.result_visible = float(self.declare_parameter(
            'result_visible', 4.0).value)
        # YOLO on CPU can take tens of seconds per image.
        self.decision_timeout = float(self.declare_parameter(
            'decision_timeout', 120.0).value)
        self.cycles = int(self.declare_parameter('cycles', 0).value)
        raw = self.declare_parameter(
            'board_variants', ','.join(BOARD_VARIANTS)).value
        self.variants = (raw if isinstance(raw, list)
                         else [v.strip() for v in str(raw).split(',') if v.strip()])
        self.active_board = None
        self.sorted_bins = {}   # variant -> bin, boards left in view

    # ---------------------------------------------------------------- inputs
    def on_board_pose(self, msg, variant):
        self.board_xy[variant] = (msg.pose.position.x, msg.pose.position.y)
        if variant == self.active_board:
            self.board_x = msg.pose.position.x

    def set_board_at_stop(self, value):
        self.board_at_stop = bool(value)
        msg = Bool()
        msg.data = self.board_at_stop
        self.board_at_stop_pub.publish(msg)

    def on_sort_command(self, msg):
        if self.board_at_stop:
            self.pending = msg

    def on_vacuum_state(self, msg, variant):
        self.vacuum_state[variant] = msg.data

    def vacuum_publisher(self, variant, action):
        key = (variant, action)
        pub = self.vacuum_pubs.get(key)
        if pub is None:
            pub = self.gz.advertise(
                f'/vacuum/robot/{variant}/{action}', empty_pb2.Empty)
            deadline = time.monotonic() + 5.0
            while not pub.has_connections() and time.monotonic() < deadline:
                time.sleep(0.05)
            self.vacuum_pubs[key] = pub
        return pub

    def release_startup_welds(self):
        """Detach the welds gz-sim creates on startup.

        gz-sim 8.15 DetachableJoint initializes attachRequested=true, so all
        three boards are welded to link_6 as soon as the robot spawns. That
        drags the arm down and makes homing fail, so release every board
        before moving the arm.
        """
        pubs = {v: self.vacuum_publisher(v, 'detach')
                for v in BOARD_VARIANTS}
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline:
            if all(self.vacuum_state.get(v) == 'detached'
                   for v in BOARD_VARIANTS):
                break
            # Re-send until the plugin confirms: a detach that arrives before
            # the plugin's first PreUpdate (isAttached still false) is ignored.
            for pub in pubs.values():
                pub.publish(empty_pb2.Empty())
            time.sleep(0.1)
        states = {v: self.vacuum_state.get(v) for v in BOARD_VARIANTS}
        self.get_logger().info(f'startup welds released: {states}')
        if not all(s == 'detached' for s in states.values()):
            raise RuntimeError(f'could not release startup welds: {states}')

    # ---------------------------------------------------------------- helpers
    def arm_pose(self, world_xyz):
        return make_pose(world_xyz[0] - ARM_POS[0],
                         world_xyz[1] - ARM_POS[1],
                         world_xyz[2] - ARM_BASE_Z)

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def set_vacuum(self, attach):
        """Weld or release the active board and wait for the plugin ack."""
        action = 'attach' if attach else 'detach'
        expected = 'attached' if attach else 'detached'
        variant = self.active_board
        pub = self.vacuum_publisher(variant, action)
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            if self.vacuum_state.get(variant) == expected:
                self.get_logger().info(f'vacuum {action} ({variant})')
                return
            # Repeat the request until the state topic confirms it: a lone
            # first publish can race with transport discovery and be lost.
            pub.publish(empty_pb2.Empty())
            time.sleep(0.05)
        self.get_logger().warning(
            f'vacuum {action} not confirmed ({variant}, '
            f'state={self.vacuum_state.get(variant)})')

    def set_board_pose(self, variant, x, y, z, timeout=0.5):
        """Move a board with Gazebo's set_pose service (kinematic)."""
        request = pose_pb2.Pose()
        request.name = variant
        request.position.x = float(x)
        request.position.y = float(y)
        request.position.z = float(z)
        request.orientation.w = 1.0
        ok, response = False, None
        for _ in range(3):
            ok, response = self.gz.request(
                '/world/factory/set_pose', request, pose_pb2.Pose,
                boolean_pb2.Boolean, int(timeout * 1000))
            if ok and response is not None and response.data:
                break
            time.sleep(0.05)
        if not (ok and response is not None and response.data):
            self.get_logger().warning(
                f'set_pose {variant} ({x:.2f}, {y:.2f}, {z:.2f}) failed')
        self.board_xy[variant] = (x, y)
        if variant == self.active_board:
            self.board_x = x

    def park_board(self, variant):
        self.set_board_pose(variant, *PARK_POS[variant])

    def bin_slot(self, bin_name, variant):
        members = [v for v in BOARD_VARIANTS
                   if self.sorted_bins.get(v) == bin_name]
        if len(members) < 2:
            return 0.0
        index = members.index(variant)
        return -BIN_SLOT_OFFSET if index == 0 else BIN_SLOT_OFFSET

    def place_in_bin(self, variant, bin_name):
        """Show the board in its decided bin, sharing a bin if needed."""
        self.sorted_bins[variant] = bin_name
        members = [v for v in BOARD_VARIANTS
                   if self.sorted_bins.get(v) == bin_name]
        bx, by = BIN_POS[bin_name]
        for member in members:
            self.set_board_pose(member, bx, by + self.bin_slot(bin_name, member),
                                BOARD_Z)

    def activate_board(self, variant):
        self.active_board = variant
        self.sorted_bins.pop(variant, None)
        for other in BOARD_VARIANTS:
            if other == variant:
                self.set_board_pose(other, *BELT_START)
            elif other not in self.sorted_bins:
                # Park boards that have never been sorted; keep boards that
                # are already displayed in their decision bin.
                self.park_board(other)
        self.nominal = BELT_START[:2]
        self.spin(1.0)
        self.get_logger().info(f'active board: {variant}')

    # ------------------------------------------------------------------ path
    def path_waypoints(self, target_y):
        points = []
        x = BELT_START[0]
        while x < CORNER[0] - 1e-6:
            points.append((x, 0.0))
            x += 0.02
        for k in range(1, 11):
            angle = -math.pi / 2 + (math.pi / 2) * k / 10
            points.append((CORNER[0] + CORNER_RADIUS * math.cos(angle),
                           CORNER[1] + CORNER_RADIUS * math.sin(angle)))
        y = CORNER[1]
        while y < target_y:
            points.append((CORNER[0] + CORNER_RADIUS, y))
            y += 0.02
        points.append((CORNER[0] + CORNER_RADIUS, target_y))
        return points

    def drive_to(self, target_y, label):
        """Move the board along the belt centreline to y = target_y.

        Kinematic drive: the board's pose is set from the arc length
        travelled (speed * elapsed time) along the centreline waypoints, so
        it stays centred through the curve and there is no velocity
        override to fight the vacuum weld later in the cycle.
        """
        waypoints = self.path_waypoints(target_y)
        start = min(range(len(waypoints)),
                    key=lambda i: math.hypot(waypoints[i][0] - self.nominal[0],
                                            waypoints[i][1] - self.nominal[1]))
        # Cumulative arc length from the start waypoint.
        cum = [0.0]
        for i in range(start + 1, len(waypoints)):
            cum.append(cum[-1] + math.hypot(
                waypoints[i][0] - waypoints[i - 1][0],
                waypoints[i][1] - waypoints[i - 1][1]))
        total = cum[-1]
        self.get_logger().info(f'conveyor: driving to {label} (y={target_y})')
        if total < 1e-6:
            self.set_board_pose(self.active_board, *waypoints[-1], BOARD_Z)
            self.nominal = waypoints[-1]
            return

        period = 0.02
        t0 = time.monotonic()
        next_tick = t0
        while True:
            distance = self.speed * (time.monotonic() - t0)
            if distance >= total:
                break
            k = bisect.bisect_left(cum, distance)
            k = max(1, min(k, len(cum) - 1))
            segment = cum[k] - cum[k - 1]
            fraction = (distance - cum[k - 1]) / segment if segment > 0 else 1.0
            a = waypoints[start + k - 1]
            b = waypoints[start + k]
            self.set_board_pose(
                self.active_board,
                a[0] + (b[0] - a[0]) * fraction,
                a[1] + (b[1] - a[1]) * fraction,
                BOARD_Z)
            next_tick += period
            delay = next_tick - time.monotonic()
            if delay > 0:
                time.sleep(delay)
        self.set_board_pose(self.active_board, *waypoints[-1], BOARD_Z)
        self.nominal = waypoints[-1]

    # --------------------------------------------------------------- decision
    def wait_for_decision(self, timeout=None):
        if timeout is None:
            timeout = self.decision_timeout
        self.spin(1.5)  # let the inspector produce fresh results
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.pending is not None:
                command = self.pending
                self.pending = None
                self.get_logger().info(
                    f'decision: {command.board_id} -> {command.bin} '
                    f'({command.reason})')
                return command.bin
        raise RuntimeError('no sort command received')

    # ----------------------------------------------------------------- motion
    def goto_pose_chunked(self, pose, label, max_delta=0.8):
        """Move to a pose, splitting long joint moves into shorter ones.

        The position-only interface struggles with fast, large wrist moves
        (it aborts on path tolerance), so a big change is executed as a few
        smaller PTP segments.
        """
        joints, code = self.arm.solve_ik(pose)
        if joints is None:
            raise RuntimeError(f'{label}: IK failed (error {code})')
        start = list(self.arm.current)
        delta = max(abs(a - b) for a, b in zip(joints, start))
        chunks = max(1, int(math.ceil(delta / max_delta)))
        for k in range(1, chunks + 1):
            fraction = k / chunks
            target = [s + (t - s) * fraction for s, t in zip(start, joints)]
            self.arm.plan_execute_joints(target, f'{label} [{k}/{chunks}]')

    def transfer(self, pick_world, place_world, pick_board_z, place_board_z,
                 approach=0.10, place_clearance=PLACE_CLEARANCE):
        pick_grasp = (pick_board_z + 2.0 * BOARD_HALF + PICK_CLEARANCE)
        place_grasp = (place_board_z + 2.0 * BOARD_HALF + place_clearance)
        pick_pre = (pick_world[0], pick_world[1], pick_grasp + approach)
        place_pre = (place_world[0], place_world[1], place_grasp + approach)

        self.goto_pose_chunked(self.arm_pose(pick_pre), 'pre-pick')
        self.goto_pose_chunked(self.arm_pose((*pick_world[:2], pick_grasp)),
                               'grasp')
        self.arm.attach_board()
        self.set_vacuum(True)
        self.goto_pose_chunked(self.arm_pose(pick_pre), 'lift')
        self.goto_pose_chunked(self.arm_pose(place_pre), 'pre-place')
        self.goto_pose_chunked(self.arm_pose((*place_world[:2], place_grasp)),
                               'place')
        self.set_vacuum(False)
        self.arm.clear_attached()
        self.goto_pose_chunked(self.arm_pose(place_pre), 'retreat')

    def transfer_with_retry(self, pick_world, place_world, pick_board_z,
                            place_board_z, place_clearance=PLACE_CLEARANCE,
                            attempts=2):
        last = None
        for attempt in range(1, attempts + 1):
            try:
                self.transfer(pick_world, place_world, pick_board_z,
                              place_board_z, place_clearance=place_clearance)
                return
            except Exception as exc:  # noqa: BLE001 - retry then report
                last = exc
                self.get_logger().warning(
                    f'transfer attempt {attempt}/{attempts} failed: {exc}')
                if attempt < attempts:
                    self.recover(attempt)
        raise RuntimeError(f'transfer failed: {last}')

    def recover(self, attempt):
        # Release the physical weld too, otherwise the board stays glued to
        # the arm after a failed transfer.
        self.set_vacuum(False)
        try:
            self.arm.clear_attached()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning(f'recovery: clear failed: {exc}')
        self.set_board_pose(self.active_board, *STAGING, BOARD_Z)
        self.nominal = STAGING
        try:
            self.arm.plan_execute_joints(list(CELL_HOME), 'recovery home')
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'recovery home failed: {exc}')

    # ------------------------------------------------------------------ setup
    def setup_cell(self):
        self.arm.wait_until_ready(timeout=120.0)
        self.release_startup_welds()
        self.arm.plan_execute_joints(list(CELL_HOME), 'home')
        self.get_logger().info('arm ready')

        from moveit_msgs.msg import CollisionObject, PlanningScene
        from shape_msgs.msg import SolidPrimitive
        from geometry_msgs.msg import Quaternion

        scene = PlanningScene()
        scene.is_diff = True
        boxes = [(*STAGING, WORK_TOP / 2, 0.30, 0.25, WORK_TOP)]
        boxes += [(x, y, WORK_TOP - 0.015, 0.16, 0.16, 0.03)
                  for x, y in BIN_POS.values()]
        boxes.append((*BIN_TABLE_CENTER, *BIN_TABLE_SIZE))
        for i, (x, y, z, sx, sy, sz) in enumerate(boxes):
            primitive = SolidPrimitive()
            primitive.type = SolidPrimitive.BOX
            primitive.dimensions = [sx, sy, sz]
            obj = CollisionObject()
            obj.header.frame_id = 'base_link'
            obj.id = f'cell_{i}'
            obj.primitives.append(primitive)
            pose = self.arm_pose((x, y, z))
            pose.orientation = Quaternion(w=1.0)
            obj.primitive_poses.append(pose)
            obj.operation = CollisionObject.ADD
            scene.world.collision_objects.append(obj)
        self.arm.apply_scene(scene)

    # ------------------------------------------------------------------- run
    def run_cycle(self, number):
        variant = self.variants[(number - 1) % len(self.variants)]
        self.get_logger().info(f'--- cycle {number} ({variant}) ---')
        self.activate_board(variant)

        self.set_board_at_stop(False)
        self.pending = None
        try:
            self.drive_to(STOP[1], 'camera stop')
            self.set_board_at_stop(True)
            stop_time = time.monotonic()
            bin_name = self.wait_for_decision()
            # Hold the result on the inspection panel for a minimum time:
            # inspection_hold from arrival, or result_visible after the
            # decision when inference was slower than the hold (CPU).
            remaining = max(
                self.inspection_hold - (time.monotonic() - stop_time),
                self.result_visible)
            if remaining > 0.0:
                self.get_logger().info(
                    f'holding inspection result for {remaining:.1f}s')
                self.spin(remaining)
        except Exception:
            self.park_board(self.active_board)
            raise
        finally:
            self.set_board_at_stop(False)

        try:
            self.drive_to(STAGING[1], 'staging table')
            self.transfer_with_retry(
                STAGING, BIN_POS[bin_name], WORK_TOP, WORK_TOP,
                place_clearance=BIN_PLACE_CLEARANCE.get(bin_name,
                                                        PLACE_CLEARANCE))
            self.place_in_bin(self.active_board, bin_name)
            self.get_logger().info(f'cycle {number} sorted into {bin_name}')
        except Exception as exc:  # noqa: BLE001 - keep the cell alive
            # The decision was made: show the board in the chosen bin even
            # if the arm transfer failed.
            self.get_logger().error(
                f'cycle {number} arm transfer failed: {exc}')
            self.set_vacuum(False)
            try:
                self.arm.clear_attached()
            except Exception as clear_exc:  # noqa: BLE001 - keep the cell alive
                self.get_logger().warning(
                    f'cycle {number}: clear attached failed: {clear_exc}')
            self.place_in_bin(self.active_board, bin_name)
            self.get_logger().error(
                f'cycle {number}: board placed in {bin_name} bin after failure')

    def run(self):
        self.setup_cell()
        number = 1
        while rclpy.ok() and (self.cycles == 0 or number <= self.cycles):
            try:
                self.run_cycle(number)
            except Exception as exc:  # noqa: BLE001 - keep the cell alive
                self.get_logger().error(f'cycle {number} failed: {exc}')
                if self.active_board is not None:
                    self.park_board(self.active_board)
            number += 1


def main():
    rclpy.init()
    node = CellManager()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
