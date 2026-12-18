#!/usr/bin/env python3
"""Runs the single-arm factory cell.

Cycle:
  1. Drive the board along the L-shaped belt to the camera stop.
  2. Let the inspection/decision pipeline publish a SortCommand.
  3. Drive the board on to the static staging table at the belt end.
  4. The sorter arm picks it from the staging table and places it in the
     bin chosen by the decision.
  5. Park the board and repeat.

The arm stands at world (0.85, 1.0) with yaw 0, so world points map to its
base frame by subtracting that position.
"""

import math
import subprocess
import time

import rclpy
from rclpy.node import Node

from fanuc_cr7ia_l_demo.pick_place import (
    GRASP_CLEARANCE, SUCTION_OFFSET, PickPlace, make_pose,
)
from fanuc_cr7ia_l_interfaces.msg import SortCommand
from geometry_msgs.msg import PoseStamped, Twist

# World coordinates (metres).
BELT_START = (-0.70, 0.0, 0.504)
STOP = (0.35, 0.75)           # camera stop (x, y)
STAGING = (0.35, 1.13)        # static staging table at the belt end
CORNER = (0.2, 0.15)          # belt corner arc centre
CORNER_RADIUS = 0.15
WORK_TOP = 0.50              # belt and staging table surface
BIN_POS = {
    'accept': (1.10, 0.55),
    'reject': (1.10, 0.80),
    'review': (1.10, 1.05),
}

BOARD_Z = WORK_TOP + 0.004    # board centre on the belt or a table
BOARD_HALF = 0.004
ARM_POS = (0.85, 1.0)
# Park pose: HOME turned 90 degrees so the wrist (and the vacuum plate below
# tcp) is away from the belt, with a modest wrist swing from the zero spawn.
CELL_HOME = [1.5708, 0.42, 0.16, 0.0, 0.80, 0.0]

CONVEYOR_SPEED = 0.15
BOARD_VARIANTS = ['board_ok', 'board_missing_pad', 'board_bridge']


class CellManager(Node):
    def __init__(self):
        super().__init__('cell_manager')
        self.arm = PickPlace('arm_controller', namespace='',
                             velocity_scaling=0.03)

        self.board_x = None
        self.board_xy = {}
        self.nominal = BELT_START[:2]
        self.pending = None
        self.board_at_stop = False

        for variant in BOARD_VARIANTS:
            self.create_subscription(
                PoseStamped, f'/model/{variant}/pose',
                lambda m, v=variant: self.on_board_pose(m, v), 10)
        self.cmd_pubs = {
            v: self.create_publisher(Twist, f'/model/{v}/cmd_vel', 10)
            for v in BOARD_VARIANTS}
        self.create_subscription(
            SortCommand, 'pcb/sort_command', self.on_sort_command, 10)

        self.speed = float(self.declare_parameter(
            'conveyor_speed', CONVEYOR_SPEED).value)
        self.cycles = int(self.declare_parameter('cycles', 0).value)
        raw = self.declare_parameter(
            'board_variants', ','.join(BOARD_VARIANTS)).value
        self.variants = (raw if isinstance(raw, list)
                         else [v.strip() for v in str(raw).split(',') if v.strip()])
        self.active_board = None

    # ---------------------------------------------------------------- inputs
    def on_board_pose(self, msg, variant):
        self.board_xy[variant] = (msg.pose.position.x, msg.pose.position.y)
        if variant == self.active_board:
            self.board_x = msg.pose.position.x

    def on_sort_command(self, msg):
        if self.board_at_stop:
            self.pending = msg

    # ---------------------------------------------------------------- helpers
    def arm_pose(self, world_xyz):
        return make_pose(world_xyz[0] - ARM_POS[0],
                         world_xyz[1] - ARM_POS[1], world_xyz[2])

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def publish_cmd(self, vx, vy=0.0):
        if self.active_board is None:
            return
        cmd = Twist()
        cmd.linear.x = vx
        cmd.linear.y = vy
        self.cmd_pubs[self.active_board].publish(cmd)

    def set_vacuum(self, attach):
        """Weld or release the active board on the vacuum plate."""
        action = 'attach' if attach else 'detach'
        topic = f'/vacuum/robot/{self.active_board}/{action}'
        cmd = ['gz', 'topic', '-t', topic, '-m', 'gz.msgs.Empty', '-p', '']
        try:
            subprocess.run(cmd, check=True, capture_output=True, timeout=10)
            self.get_logger().info(f'vacuum {action} ({self.active_board})')
        except Exception as exc:  # noqa: BLE001 - keep the cycle going
            self.get_logger().warning(f'vacuum {action} failed: {exc}')

    def set_board_pose(self, variant, x, y, z):
        request = (f'name: "{variant}", position: {{x: {x}, y: {y}, z: {z}}}, '
                   f'orientation: {{w: 1}}')
        cmd = ['gz', 'service', '-s', '/world/factory/set_pose',
               '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
               '--timeout', '300', '--req', request]
        try:
            subprocess.run(cmd, check=True, capture_output=True, timeout=10)
        except Exception as exc:  # noqa: BLE001 - keep the cycle going
            self.get_logger().warning(f'board teleport failed: {exc}')
        self.board_xy[variant] = (x, y)
        if variant == self.active_board:
            self.board_x = x

    def activate_board(self, variant):
        self.active_board = variant
        for i, other in enumerate(BOARD_VARIANTS):
            if other == variant:
                self.set_board_pose(other, *BELT_START)
            else:
                self.set_board_pose(other, i * 0.3, 5.0, 0.004)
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
        """Drive the board along the belt to y = target_y (timed, open loop).

        Timed rather than pose-driven: the bridged Gazebo pose lags by
        seconds and the VelocityControl system follows the commanded velocity
        closely. The world runs at real-time factor 1.
        """
        waypoints = self.path_waypoints(target_y)
        index = min(range(len(waypoints)),
                    key=lambda i: math.hypot(waypoints[i][0] - self.nominal[0],
                                            waypoints[i][1] - self.nominal[1]))
        self.get_logger().info(f'conveyor: driving to {label} (y={target_y})')
        for i in range(index + 1, len(waypoints)):
            dx = waypoints[i][0] - waypoints[i - 1][0]
            dy = waypoints[i][1] - waypoints[i - 1][1]
            segment = math.hypot(dx, dy)
            if segment < 1e-6:
                continue
            t0 = time.monotonic()
            while time.monotonic() - t0 < segment / self.speed:
                self.publish_cmd(self.speed * dx / segment,
                                 self.speed * dy / segment)
                rclpy.spin_once(self, timeout_sec=0.02)
        self.publish_cmd(0.0)
        self.nominal = waypoints[-1]

    # --------------------------------------------------------------- decision
    def wait_for_decision(self, timeout=30.0):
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
                 approach=0.10):
        pick_grasp = (pick_board_z + BOARD_HALF + SUCTION_OFFSET
                      + GRASP_CLEARANCE)
        place_grasp = (place_board_z + BOARD_HALF + SUCTION_OFFSET
                       + GRASP_CLEARANCE)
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
                            place_board_z, attempts=2):
        last = None
        for attempt in range(1, attempts + 1):
            try:
                self.transfer(pick_world, place_world, pick_board_z,
                              place_board_z)
                return
            except Exception as exc:  # noqa: BLE001 - retry then report
                last = exc
                self.get_logger().warning(
                    f'transfer attempt {attempt}/{attempts} failed: {exc}')
                if attempt < attempts:
                    self.recover(attempt)
        raise RuntimeError(f'transfer failed: {last}')

    def recover(self, attempt):
        # Release the physical weld too, or the board stays glued to the arm.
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

        self.board_at_stop = False
        self.pending = None
        self.drive_to(STOP[1], 'camera stop')
        self.board_at_stop = True
        bin_name = self.wait_for_decision()

        # Stop at the belt end and hand the board to the table: driving
        # across the table edge makes the velocity-controlled board
        # catch the lip and get ejected by the solver.
        self.drive_to(STAGING[1] - 0.11, 'belt end')
        self.set_board_pose(self.active_board, *STAGING, BOARD_Z)
        self.spin(0.5)
        self.transfer_with_retry(STAGING, BIN_POS[bin_name], WORK_TOP,
                                 WORK_TOP)
        self.set_board_pose(self.active_board, *BIN_POS[bin_name], BOARD_Z)
        self.get_logger().info(f'cycle {number} sorted into {bin_name}')

    def run(self):
        self.setup_cell()
        number = 1
        while rclpy.ok() and (self.cycles == 0 or number <= self.cycles):
            try:
                self.run_cycle(number)
            except Exception as exc:  # noqa: BLE001 - keep the cell alive
                self.get_logger().error(f'cycle {number} failed: {exc}')
                self.publish_cmd(0.0)
            number += 1


def main():
    rclpy.init()
    node = CellManager()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_cmd(0.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
