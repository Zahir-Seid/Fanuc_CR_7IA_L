#!/usr/bin/env python3
"""Scripted PCB pick-and-place for the FANUC CR-7iA/L.

The node builds a simple workcell in the MoveIt planning scene (table, a PCB
and three sorting bins), then moves the suction point (`tcp`) through a
pick -> lift -> transport -> place sequence and attaches/detaches the board to
simulate a vacuum grip.

Run it on top of the simulation stack:

    ros2 launch fanuc_cr7ia_l_demo pick_place.launch.py
    ros2 launch fanuc_cr7ia_l_demo pick_place.launch.py headless:=true use_rviz:=false

The motion is executed through `joint_trajectory_controller`, so it works in
Gazebo. The grasp itself is a planning-scene attachment only; Gazebo physics
attachment is a separate step.
"""

import argparse
import math
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose, Quaternion
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    AttachedCollisionObject,
    CollisionObject,
    Constraints,
    JointConstraint,
    MotionPlanRequest,
    PlanningScene,
    WorkspaceParameters,
)
from moveit_msgs.srv import ApplyPlanningScene, GetPositionIK
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive

JOINTS = ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6']
HOME = [0.0, 0.41787, 0.15740, 0.0, 0.99552, 0.0]

# Workcell geometry, expressed in the `base_link` frame (metres).
TABLE_TOP = 0.20
TABLE_POSE = (0.60, 0.0, 0.175)
TABLE_SIZE = (0.80, 0.90, 0.05)

BOARD_SIZE = (0.10, 0.08, 0.008)
# Keep the PCB 2 mm above the table: an exact face contact is reported as a
# collision once the board is attached to the robot.
BOARD_CENTER_Z = TABLE_TOP + BOARD_SIZE[2] / 2.0 + 0.002
BOARD_ID = 'pcb'

BIN_INNER = 0.16
BIN_WALL = 0.008
BIN_HEIGHT = 0.03
BINS = {
    'accept': (0.70, -0.20),
    'reject': (0.70, 0.00),
    'review': (0.70, 0.20),
}

GRASP_CLEARANCE = 0.005
# The vacuum plate face is flush with the tcp frame (the 33 mm plate spans
# tool0 to tcp), so there is no stand-off. An attached board hangs directly
# beneath it: its centre is half a board thickness below tcp (+z points down
# at grasp poses).
SUCTION_OFFSET = BOARD_SIZE[2] / 2.0
TRAVEL_Z = 0.34


def tool_down_quaternion():
    """180 deg about x: the tool z axis points down (-z)."""
    return Quaternion(x=1.0, y=0.0, z=0.0, w=0.0)


def make_pose(x, y, z):
    pose = Pose()
    pose.position.x = float(x)
    pose.position.y = float(y)
    pose.position.z = float(z)
    pose.orientation = tool_down_quaternion()
    return pose


def box(size, pose, object_id):
    primitive = SolidPrimitive()
    primitive.type = SolidPrimitive.BOX
    primitive.dimensions = list(size)
    obj = CollisionObject()
    obj.header.frame_id = 'base_link'
    obj.id = object_id
    obj.primitives.append(primitive)
    obj.primitive_poses.append(pose)
    obj.operation = CollisionObject.ADD
    return obj


class PickPlace(Node):
    def __init__(self, node_name='pick_place_demo', namespace='',
                 velocity_scaling=0.1):
        super().__init__(node_name)
        self.velocity_scaling = velocity_scaling
        # Namespace of the arm this node drives ('' for a single robot).
        ns = str(self.declare_parameter(
            'robot_namespace', namespace).value).strip('/')
        self.ns = f'/{ns}' if ns else ''
        self.current = None
        self.current_velocity = None
        self.subscription = self.create_subscription(
            JointState, self.ns + '/joint_states', self._on_joint_state, 10)

        self.ik_client = self.create_client(
            GetPositionIK, self.ns + '/compute_ik')
        self.scene_client = self.create_client(
            ApplyPlanningScene, self.ns + '/apply_planning_scene')
        self.move_client = ActionClient(
            self, MoveGroup, self.ns + '/move_action')
        self.controller_client = ActionClient(
            self, FollowJointTrajectory,
            self.ns + '/joint_trajectory_controller/follow_joint_trajectory')

    # ------------------------------------------------------------------ state
    def _on_joint_state(self, msg):
        positions = dict(zip(msg.name, msg.position))
        if all(j in positions for j in JOINTS):
            self.current = [positions[j] for j in JOINTS]
        velocities = dict(zip(msg.name, msg.velocity))
        if all(j in velocities for j in JOINTS):
            self.current_velocity = [velocities[j] for j in JOINTS]

    def wait_until_ready(self, timeout=60.0):
        deadline = time.monotonic() + timeout
        for name, client in ((self.ns + '/compute_ik', self.ik_client),
                             (self.ns + '/apply_planning_scene',
                              self.scene_client)):
            if not client.wait_for_service(timeout_sec=timeout):
                raise RuntimeError(f'{name} is not available')
        if not self.move_client.wait_for_server(timeout_sec=timeout):
            raise RuntimeError(self.ns + '/move_action is not available')
        if not self.controller_client.wait_for_server(timeout_sec=timeout):
            raise RuntimeError(
                'joint_trajectory_controller action is not available')

        while self.current is None:
            if time.monotonic() > deadline:
                raise RuntimeError(self.ns + '/joint_states not received')
            rclpy.spin_once(self, timeout_sec=0.1)

    def wait_settled(self, target, tolerance=0.01, velocity_tolerance=0.02,
                     timeout=10.0):
        """Wait until the measured joints reach `target` and stop moving.

        Position alone is not enough: a joint passing through the target at
        speed would otherwise hand momentum to the next trajectory and trip
        the controller's path tolerance.
        """
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.current is None:
                continue
            position_ok = max(
                abs(a - b) for a, b in zip(self.current, target)) < tolerance
            velocity_ok = (
                self.current_velocity is None
                or max(abs(v) for v in self.current_velocity)
                < velocity_tolerance)
            if position_ok and velocity_ok:
                return True
        return False

    # ------------------------------------------------------------- planning scene
    def apply_scene(self, scene):
        request = ApplyPlanningScene.Request()
        request.scene = scene
        future = self.scene_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=15.0)
        response = future.result()
        if response is None or not response.success:
            raise RuntimeError('failed to apply the planning scene')

    def setup_workcell(self):
        scene = PlanningScene()
        scene.is_diff = True

        table = box(TABLE_SIZE, make_pose(*TABLE_POSE), 'table')
        # A table pose has no meaningful orientation; keep it upright.
        table.primitive_poses[0].orientation = Quaternion(w=1.0)
        scene.world.collision_objects.append(table)

        board_pose = make_pose(0.40, -0.28, BOARD_CENTER_Z)
        board_pose.orientation = Quaternion(w=1.0)
        scene.world.collision_objects.append(
            box(BOARD_SIZE, board_pose, BOARD_ID))

        for name, (cx, cy) in BINS.items():
            self._add_bin(scene, name, cx, cy)

        self.apply_scene(scene)
        self.get_logger().info('workcell: table, PCB and 3 bins added')

    @staticmethod
    def _add_bin(scene, name, cx, cy):
        z = TABLE_TOP + BIN_HEIGHT / 2.0
        outer = BIN_INNER + 2.0 * BIN_WALL
        # Walls along x (front/back).
        for sign in (-1.0, 1.0):
            pose = make_pose(cx + sign * (BIN_INNER + BIN_WALL) / 2.0, cy, z)
            pose.orientation = Quaternion(w=1.0)
            scene.world.collision_objects.append(
                box((BIN_WALL, outer, BIN_HEIGHT), pose,
                    f'{name}_wall_x{int(sign > 0)}'))
        # Walls along y (left/right).
        for sign in (-1.0, 1.0):
            pose = make_pose(cx, cy + sign * (BIN_INNER + BIN_WALL) / 2.0, z)
            pose.orientation = Quaternion(w=1.0)
            scene.world.collision_objects.append(
                box((BIN_INNER, BIN_WALL, BIN_HEIGHT), pose,
                    f'{name}_wall_y{int(sign > 0)}'))

    def attach_board(self):
        scene = PlanningScene()
        scene.is_diff = True
        attached = AttachedCollisionObject()
        attached.link_name = 'tcp'
        attached.object.header.frame_id = 'tcp'
        attached.object.id = BOARD_ID
        attached.object.operation = CollisionObject.ADD
        # tcp z points along the tool (down at the grasp pose). The plate
        # face is at tcp, so the board centre sits half a thickness below it
        # (+z = 0.004). That matches the physical weld pose and keeps the
        # board just clear of the table instead of resting on it.
        attached.object.pose.position.z = SUCTION_OFFSET
        attached.touch_links = ['tcp', 'tool0', 'vacuum_plate', 'link_6']
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects.append(attached)
        self.apply_scene(scene)
        self.get_logger().info('PCB attached to tcp (virtual suction)')

    def clear_attached(self):
        """Remove the attached board from this arm's planning scene.

        Unlike detach_board it does not put the board back into the world,
        which is what recovery wants after a failed transfer.
        """
        scene = PlanningScene()
        scene.is_diff = True
        attached = AttachedCollisionObject()
        attached.link_name = 'tcp'
        attached.object.header.frame_id = 'base_link'
        attached.object.id = BOARD_ID
        attached.object.operation = CollisionObject.REMOVE
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects.append(attached)
        self.apply_scene(scene)

    def detach_board(self, bin_x, bin_y, z=None):
        if z is None:
            z = BOARD_CENTER_Z
        scene = PlanningScene()
        scene.is_diff = True
        attached = AttachedCollisionObject()
        attached.link_name = 'tcp'
        attached.object.header.frame_id = 'base_link'
        attached.object.id = BOARD_ID
        attached.object.operation = CollisionObject.REMOVE
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects.append(attached)
        # Put the board back in the world where it was placed.
        placed = make_pose(bin_x, bin_y, z)
        placed.orientation = Quaternion(w=1.0)
        scene.world.collision_objects.append(box(BOARD_SIZE, placed, BOARD_ID))
        self.apply_scene(scene)
        self.get_logger().info('PCB detached and placed in the bin')

    # ------------------------------------------------------------------ motion
    def solve_ik(self, pose):
        """Solve IK, preferring the solution closest to the current pose.

        A single call can return a valid but far-away configuration (e.g. the
        elbow folded the other way), leaving the arm where the next pose has
        no solution. Try several seeds and keep the closest solution.
        """
        seeds = [list(self.current), list(HOME)]
        best = None
        best_distance = None
        error = None
        for seed in seeds:
            request = GetPositionIK.Request()
            ik = request.ik_request
            ik.group_name = 'arm'
            ik.avoid_collisions = True
            ik.timeout.sec = 1
            ik.pose_stamped.header.frame_id = 'base_link'
            ik.pose_stamped.pose = pose
            ik.robot_state.joint_state.name = JOINTS
            ik.robot_state.joint_state.position = seed

            future = self.ik_client.call_async(request)
            rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
            response = future.result()
            if response is None or response.error_code.val != 1:
                error = None if response is None else response.error_code.val
                continue
            solution = list(response.solution.joint_state.position[:6])
            distance = max(abs(a - b) for a, b in zip(solution, self.current))
            if best_distance is None or distance < best_distance:
                best, best_distance = solution, distance
        if best is None:
            return None, error
        return best, 1

    def plan_execute_joints(self, target, label):
        if self.current is not None:
            delta = max(abs(a - b) for a, b in zip(target, self.current))
            if delta > 2.5:
                self.get_logger().warning(
                    f'{label}: large joint change ({delta:.2f} rad)')

        # Prefer Pilz PTP: it produces a smooth synchronized joint motion.
        # Fall back to OMPL if the point-to-point path is not valid.
        attempts = [
            ('pilz_industrial_motion_planner', 'PTP'),
            ('ompl', 'RRTConnectkConfigDefault'),
        ]
        last_error = None
        for pipeline, planner in attempts:
            request = MotionPlanRequest()
            request.group_name = 'arm'
            request.pipeline_id = pipeline
            request.planner_id = planner
            request.num_planning_attempts = 20
            request.allowed_planning_time = 15.0
            request.max_velocity_scaling_factor = self.velocity_scaling
            request.max_acceleration_scaling_factor = self.velocity_scaling
            request.workspace_parameters = WorkspaceParameters()
            request.workspace_parameters.header.frame_id = 'base_link'
            request.workspace_parameters.min_corner.x = -1.2
            request.workspace_parameters.min_corner.y = -1.2
            request.workspace_parameters.min_corner.z = -0.4
            request.workspace_parameters.max_corner.x = 1.4
            request.workspace_parameters.max_corner.y = 1.2
            request.workspace_parameters.max_corner.z = 1.6

            # Do not pin the start state: move_group uses the live monitored
            # state, which keeps the trajectory start consistent with execution.
            request.start_state.is_diff = True

            constraint = Constraints()
            for name, position in zip(JOINTS, target):
                joint = JointConstraint()
                joint.joint_name = name
                joint.position = float(position)
                joint.tolerance_above = 0.01
                joint.tolerance_below = 0.01
                joint.weight = 1.0
                constraint.joint_constraints.append(joint)
            request.goal_constraints = [constraint]

            goal = MoveGroup.Goal()
            goal.request = request
            goal.planning_options.plan_only = False

            send = self.move_client.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, send, timeout_sec=20.0)
            handle = send.result()
            if handle is None or not handle.accepted:
                last_error = 'goal rejected'
                continue

            result = handle.get_result_async()
            rclpy.spin_until_future_complete(self, result, timeout_sec=90.0)
            response = result.result()
            if response is None:
                last_error = 'execution timed out'
                continue
            code = response.result.error_code
            if code.val == 1:
                self.get_logger().info(f'{label}: done ({planner})')
                if not self.wait_settled(target):
                    self.get_logger().warning(
                        f'{label}: controller did not fully settle, continuing')
                return
            traj = response.result.planned_trajectory.joint_trajectory
            detail = ''
            if traj.points and 'joint_4' in traj.joint_names:
                idx = list(traj.joint_names).index('joint_4')
                vals = [pt.positions[idx] for pt in traj.points]
                detail = (f'; planned J4 {min(vals):+.3f}..{max(vals):+.3f}'
                          f' over {len(vals)} pts')
            if self.current is not None:
                detail += (f'; current={[round(v, 2) for v in self.current]}'
                           f' target={[round(v, 2) for v in target]}')
            last_error = f'{planner} failed ({code.val}){detail}'
            self.get_logger().warning(f'{label}: {last_error}, retrying')

        raise RuntimeError(f'{label}: {last_error}')

    def goto_pose(self, pose, label):
        joints, code = self.solve_ik(pose)
        if joints is None:
            raise RuntimeError(f'{label}: IK failed (error {code})')
        self.get_logger().info(
            f'{label}: IK q [deg] = '
            f'{[round(math.degrees(v), 1) for v in joints]}')
        self.plan_execute_joints(joints, label)

    # -------------------------------------------------------------------- demo
    def run(self, bin_name):
        self.wait_until_ready()
        self.setup_workcell()

        pick_x, pick_y = 0.40, -0.28
        grasp_z = BOARD_CENTER_Z + BOARD_SIZE[2] / 2.0 + GRASP_CLEARANCE
        bin_x, bin_y = BINS[bin_name]

        self.plan_execute_joints(list(HOME), 'home')
        self.goto_pose(make_pose(pick_x, pick_y, TRAVEL_Z), 'pre-pick')
        self.goto_pose(make_pose(pick_x, pick_y, grasp_z), 'grasp')
        self.attach_board()
        self.goto_pose(make_pose(pick_x, pick_y, TRAVEL_Z), 'lift')
        self.goto_pose(make_pose(bin_x, bin_y, TRAVEL_Z), f'above-{bin_name}')
        self.goto_pose(make_pose(bin_x, bin_y, grasp_z), f'place-{bin_name}')
        self.detach_board(bin_x, bin_y)
        self.goto_pose(make_pose(bin_x, bin_y, TRAVEL_Z), 'retreat')
        self.plan_execute_joints(list(HOME), 'home')

        self.get_logger().info(f'pick-and-place into {bin_name} complete')
