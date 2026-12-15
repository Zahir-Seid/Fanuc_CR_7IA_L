#!/usr/bin/env python3
"""Runs the two-arm factory cell.

Cycle:
  1. Drive the conveyor board to the inspection stop (closed loop on pose).
  2. Wait for the inspection/decision pipeline to publish a SortCommand.
  3. Arm A transfers the board from the stop to the handoff pedestal.
  4. Arm B transfers it from the pedestal to the bin chosen by the command.
  5. Teleport the board back to the belt infeed and repeat.

Arm A is at world (0.35, -0.45) and arm B at (0.35, 0.45), both yaw 0, so a
world point maps to an arm frame by subtracting the arm position.
"""

import math
import subprocess
import time

import rclpy
from rclpy.node import Node

from fanuc_cr7ia_l_demo.pick_place import (
    BINS, HOME, SUCTION_OFFSET, PickPlace, make_pose,
)
from fanuc_cr7ia_l_interfaces.msg import SortCommand
from geometry_msgs.msg import PoseStamped, Twist

# World coordinates (metres).
BELT_START = (-0.70, 0.0, 0.504)
STOP = (0.35, 0.75)          # inspection stop (x, y)
CORNER = (0.2, 0.15)         # belt corner arc centre
CORNER_RADIUS = 0.15         # belt centreline radius in the corner
PEDESTAL = (0.35, 1.25)
PEDESTAL_TOP = 0.50
BIN_POS = {
    'accept': (1.10, 0.55),
    'reject': (1.10, 0.80),
    'review': (1.10, 1.05),
}
BIN_TOP = 0.50

BOARD_HALF = 0.004
GRASP_CLEAR = 0.005
ARM_POS = {'a': (-0.10, 0.80), 'b': (0.80, 0.80)}
# Park pose for the cell: HOME turned 90 degrees so the wrist (and the
# vacuum plate hanging below tcp) is away from the belt, and a smaller
# wrist swing from the singular zero spawn.
CELL_HOME = [1.5708, 0.42, 0.16, 0.0, 0.80, 0.0]

CONVEYOR_SPEED = 0.15
BOARD_VARIANTS = ['board_ok', 'board_missing_pad', 'board_bridge']
STOP_TOLERANCE = 0.004


class CellManager(Node):
    def __init__(self):
        super().__init__('cell_manager')
        # Slower than the single-arm demo: the position interface lags at
        # speed and the two arms must not trip the controller tolerances.
        self.arm_a = PickPlace('arm_a_controller', namespace='a',
                               velocity_scaling=0.03)
        self.arm_b = PickPlace('arm_b_controller', namespace='b',
                               velocity_scaling=0.03)

        self.board_x = None
        self.board_xy = {}
        self.pending = None
        self.board_at_stop = False

        self.active_board = None
        self.board_poses = {}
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

    # ---------------------------------------------------------------- inputs
    def on_board_pose(self, msg, variant):
        self.board_poses[variant] = msg.pose.position.x
        self.board_xy[variant] = (msg.pose.position.x, msg.pose.position.y)
        if variant == self.active_board:
            self.board_x = msg.pose.position.x

    def publish_cmd(self, vx, vy=0.0):
        if self.active_board is not None:
            cmd = Twist()
            cmd.linear.x = vx
            cmd.linear.y = vy
            self.cmd_pubs[self.active_board].publish(cmd)

    def path_waypoints(self):
        """Carrot points along the L-shaped belt centreline."""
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
        while y < STOP[1]:
            points.append((CORNER[0] + CORNER_RADIUS, y))
            y += 0.02
        points.append((CORNER[0] + CORNER_RADIUS, STOP[1]))
        return points

    def on_sort_command(self, msg):
        if self.board_at_stop:
            self.pending = msg

    # ---------------------------------------------------------------- helpers
    @staticmethod
    def arm_pose(arm, world_xyz):
        ax, ay = ARM_POS[arm]
        return make_pose(world_xyz[0] - ax, world_xyz[1] - ay, world_xyz[2])

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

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
        self.board_poses[variant] = x
        if variant == self.active_board:
            self.board_x = x

    def activate_board(self, variant):
        self.active_board = variant
        for i, other in enumerate(BOARD_VARIANTS):
            if other == variant:
                self.set_board_pose(other, *BELT_START)
            else:
                # Park inactive variants on the floor, away from the cell.
                self.set_board_pose(other, i * 0.3, 5.0, 0.004)
        self.board_x = BELT_START[0]
        # Pose feedback lags, so just give the teleport time to apply.
        self.spin(1.0)
        self.get_logger().info(
            f'active board: {variant} at {self.board_xy.get(variant)}')

    def teleport_board(self, x, y, z):
        request = (f'name: "{self.active_board}", position: {{x: {x}, y: {y}, z: {z}}}, '
                   f'orientation: {{w: 1}}')
        cmd = ['gz', 'service', '-s', '/world/factory/set_pose',
               '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
               '--timeout', '300', '--req', request]
        try:
            subprocess.run(cmd, check=True, capture_output=True, timeout=10)
        except Exception as exc:  # noqa: BLE001 - keep the cycle going
            self.get_logger().warning(f'board teleport failed: {exc}')
        self.board_x = x

    # ------------------------------------------------------------------ cell
    def setup_cell(self):
        for arm, name in ((self.arm_a, 'a'), (self.arm_b, 'b')):
            arm.wait_until_ready(timeout=120.0)
            # Start from the known-good, non-singular home configuration.
            arm.plan_execute_joints(list(CELL_HOME), f'{name} home')
            self.get_logger().info(f'arm {name} ready')

        # Collision objects: the belt and pedestal for both, the bins for B.
        for arm in (self.arm_a, self.arm_b):
            # The belt is deliberately not a collision object: the arm must
            # reach over it to pick, and its surface is below every path.
            scene = arm_scene(self, arm, [
                (*PEDESTAL, PEDESTAL_TOP / 2, 0.12, 0.12, PEDESTAL_TOP)])
            arm.apply_scene(scene)
        scene = arm_scene(self, self.arm_b, [
            (BIN_POS[name][0], BIN_POS[name][1], BIN_TOP - 0.015,
             0.16, 0.16, 0.03) for name in BINS])
        self.arm_b.apply_scene(scene)

    def drive_to_stop(self):
        """Drive the board along the belt path at constant speed.

        Timed rather than pose-driven: the bridged Gazebo pose lags by
        several seconds, and the VelocityControl system follows the
        commanded velocity closely, so open-loop timing is the reliable
        option. The world runs at real-time factor 1.
        """
        self.board_at_stop = False
        self.pending = None
        waypoints = self.path_waypoints()
        # Trim the end so the final commanded velocity does not overshoot.
        waypoints[-1] = (waypoints[-1][0], STOP[1] - 0.015)
        self.get_logger().info('conveyor: driving board to the stop')
        for i in range(1, len(waypoints)):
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
        self.board_at_stop = True
        self.get_logger().info('conveyor: board at the stop')

    def wait_for_decision(self, timeout=30.0):
        # Let the inspector produce fresh results for the stopped board.
        self.spin(1.5)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.pending is not None:
                cmd = self.pending
                self.pending = None
                self.get_logger().info(
                    f'decision: {cmd.board_id} -> {cmd.bin} ({cmd.reason})')
                return cmd.bin
        raise RuntimeError('no sort command received')

    def recover_arm(self, arm, name, pick_world, pick_board_z):
        """Clear the arm after a failed transfer and return it home."""
        try:
            arm.clear_attached()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning(f'{name} recovery: clear failed: {exc}')
        # Put the board back at the pick point so the next attempt starts clean.
        self.set_board_pose(self.active_board, pick_world[0], pick_world[1],
                            pick_board_z)
        try:
            arm.plan_execute_joints(list(CELL_HOME), f'{name} recovery home')
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'{name} recovery home failed: {exc}')

    def transfer_with_retry(self, arm, name, pick_world, place_world,
                            pick_board_z, place_board_z, attempts=2):
        last = None
        for attempt in range(1, attempts + 1):
            try:
                self.transfer(arm, name, pick_world, place_world,
                              pick_board_z, place_board_z)
                return
            except Exception as exc:  # noqa: BLE001 - retry then report
                last = exc
                self.get_logger().warning(
                    f'{name} transfer attempt {attempt}/{attempts} failed: '
                    f'{exc}')
                if attempt < attempts:
                    self.recover_arm(arm, name, pick_world, pick_board_z)
        raise RuntimeError(f'{name} transfer failed: {last}')

    def transfer(self, arm, name, pick_world, place_world, pick_board_z,
                 place_board_z, approach=0.10, add_to_world=False):
        pick_grasp = pick_board_z + BOARD_HALF + SUCTION_OFFSET + GRASP_CLEAR
        place_grasp = place_board_z + BOARD_HALF + SUCTION_OFFSET + GRASP_CLEAR
        pick_pre = (pick_world[0], pick_world[1], pick_grasp + approach)
        place_pre = (place_world[0], place_world[1], place_grasp + approach)

        arm.goto_pose(self.arm_pose(name, pick_pre), f'{name} pre-pick')
        arm.goto_pose(self.arm_pose(name, (*pick_world[:2], pick_grasp)),
                      f'{name} grasp')
        arm.attach_board()
        arm.goto_pose(self.arm_pose(name, pick_pre), f'{name} lift')
        arm.goto_pose(self.arm_pose(name, place_pre), f'{name} pre-place')
        arm.goto_pose(self.arm_pose(name, (*place_world[:2], place_grasp)),
                      f'{name} place')
        if add_to_world:
            arm.detach_board(place_world[0] - ARM_POS[name][0],
                             place_world[1] - ARM_POS[name][1], place_board_z)
        else:
            # No lingering world copy: it collided with the pedestal in the
            # next cycle's start-state check.
            arm.clear_attached()
        arm.goto_pose(self.arm_pose(name, place_pre), f'{name} retreat')

    def run_cycle(self, number):
        variant = self.variants[(number - 1) % len(self.variants)]
        self.get_logger().info(f'--- cycle {number} ({variant}) ---')
        self.activate_board(variant)
        self.spin(1.0)
        self.drive_to_stop()
        bin_name = self.wait_for_decision()

        # A: stop -> pedestal.
        self.transfer_with_retry(self.arm_a, 'a', (*STOP, 0.0),
                                 (*PEDESTAL, 0.0), board_z_on_belt(),
                                 PEDESTAL_TOP)
        self.teleport_board(PEDESTAL[0], PEDESTAL[1], PEDESTAL_TOP + BOARD_HALF)

        # B: pedestal -> bin.
        self.transfer_with_retry(self.arm_b, 'b', (*PEDESTAL, 0.0),
                                 (*BIN_POS[bin_name], 0.0), PEDESTAL_TOP,
                                 BIN_TOP)
        self.teleport_board(BIN_POS[bin_name][0], BIN_POS[bin_name][1], BIN_TOP + BOARD_HALF)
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


def board_z_on_belt():
    # Belt top at 0.5.
    return 0.5 + BOARD_HALF


def arm_scene(node, arm, boxes):
    """PlanningScene with `boxes` (world x,y,z,sx,sy,sz) in the arm frame."""
    from moveit_msgs.msg import CollisionObject, PlanningScene
    from shape_msgs.msg import SolidPrimitive
    from geometry_msgs.msg import Quaternion

    scene = PlanningScene()
    scene.is_diff = True
    for i, (x, y, z, sx, sy, sz) in enumerate(boxes):
        prim = SolidPrimitive()
        prim.type = SolidPrimitive.BOX
        prim.dimensions = [sx, sy, sz]
        obj = CollisionObject()
        obj.header.frame_id = 'base_link'
        obj.id = f'cell_{arm.ns.strip("/")}_{i}'
        obj.primitives.append(prim)
        pose = node.arm_pose(arm.ns.strip('/'), (x, y, z))
        pose.orientation = Quaternion(w=1.0)
        obj.primitive_poses.append(pose)
        obj.operation = CollisionObject.ADD
        scene.world.collision_objects.append(obj)
    return scene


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
