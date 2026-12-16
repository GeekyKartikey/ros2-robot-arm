#!/usr/bin/env python3
"""Plan in MoveIt, execute position-only trajectories in an isolated Fortress workcell."""
import argparse
from math import asin, atan2, dist, isfinite, pi
import os
from pathlib import Path
import re
import subprocess
from time import monotonic
import xml.etree.ElementTree as ET

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Point, Pose, PoseStamped, Quaternion
from moveit_msgs.msg import (AllowedCollisionEntry, PlanningSceneComponents, AttachedCollisionObject, CollisionObject, Constraints,
                             JointConstraint, PlanningScene, RobotState)
from moveit_msgs.srv import (ApplyPlanningScene, GetPlanningScene, GetCartesianPath, GetMotionPlan,
                            GetPositionIK, GetStateValidity)
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from trajectory_msgs.msg import JointTrajectoryPoint

ARM = [f'joint_{i}' for i in range(1, 7)]
HAND = ['left_slide', 'right_slide']
X, PICK, PLACE, CLEAR = .455, -.170, .170, .295
WORLD = Path(get_package_share_directory('robot_arm_bringup')) / 'worlds/workcell.sdf'


def require(ok, detail):
    if not ok:
        raise RuntimeError(detail)


def pose(x, y, z, down=False):
    return Pose(position=Point(x=float(x), y=float(y), z=float(z)),
                orientation=Quaternion(y=1.0 if down else 0.0, w=0.0 if down else 1.0))


def part_position():
    # Read only. The gripper and gravity are the only ways the part moves.
    text = subprocess.check_output(['ign', 'model', '-m', 'part', '-p'], timeout=6, text=True)
    match = re.search(r'RPY \(rad\) \]:\s*\[([^]]+)\]', text)
    require(match, 'Missing Gazebo part pose')
    return tuple(map(float, match[1].split()))


def geometry(model, frame, position, carried=False):
    obj = CollisionObject(id=model, pose=pose(*position))
    obj.header.frame_id = frame
    source = 'bench' if model == 'landing_pad' else model
    for element in ET.parse(WORLD).findall(f"./world/model[@name='{source}']/link/collision"):
        if (element.attrib['name'] == 'contact_place') != (model == 'landing_pad'):
            continue
        dims = list(map(float, element.findtext('geometry/box/size').split()))
        x, y, z, *_ = map(float, element.findtext('pose').split())
        if element.attrib['name'] == 'contact_worktop':
            z -= .001  # leave clearance for the base bolted to the worktop
        obj.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX, dimensions=dims))
        obj.primitive_poses.append(pose(x, y, -z if carried else z))
    require(obj.primitives, 'No collision geometry for ' + model)
    return obj


def seconds(value):
    s, ns = divmod(round(value * 1e9), 10**9)
    return Duration(sec=s, nanosec=ns)


class Workcell(Node):
    def __init__(self):
        super().__init__('workcell_client')
        self.sample = None
        self.create_subscription(JointState, '/joint_states', self.observe, qos_profile_sensor_data)
        self.arm = ActionClient(self, FollowJointTrajectory,
                                '/arm_trajectory_controller/follow_joint_trajectory')
        self.hand = ActionClient(self, FollowJointTrajectory, '/hand_controller/follow_joint_trajectory')
        self.endpoints = {srv: self.create_client(srv, endpoint) for srv, endpoint in [
            (GetPlanningScene, '/get_planning_scene'),
            (ApplyPlanningScene, '/apply_planning_scene'), (GetPositionIK, '/compute_ik'),
            (GetMotionPlan, '/plan_kinematic_path'), (GetCartesianPath, '/compute_cartesian_path'),
            (GetStateValidity, '/check_state_validity')]}
        require(self.arm.wait_for_server(timeout_sec=40) and self.hand.wait_for_server(timeout_sec=8),
                'Gazebo workcell controllers unavailable')
        for service in self.endpoints.values():
            require(service.wait_for_service(timeout_sec=8), 'Missing ' + service.srv_name)
        self.state()

    def observe(self, msg):
        if sorted(msg.name) == sorted(ARM + HAND) and len(msg.position) == 8:
            self.sample = msg

    def state(self):
        old = self.sample
        deadline = monotonic() + 3
        while self.sample is old and monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=.05)
        require(self.sample is not old, 'No fresh eight-joint feedback')
        q = dict(zip(self.sample.name, self.sample.position))
        require(all(map(isfinite, q.values())), 'Invalid feedback')
        return RobotState(joint_state=JointState(name=ARM+HAND, position=[q[n] for n in ARM+HAND]),
                          is_diff=True)

    def wait(self, future, timeout=6):
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        require(future.done(), 'ROS operation timed out')
        return future.result()

    def call(self, kind, req):
        return self.wait(self.endpoints[kind].call_async(req))

    def scene(self, position=None, offset=None, remove=False):
        # The attached object is a collision proxy in MoveIt only. No Gazebo joint or pose edits.
        diff = PlanningScene(is_diff=True)
        diff.robot_state.is_diff = True
        if offset is not None:
            proxy = geometry('part', 'tool_center', (0, 0, offset), True)
            diff.robot_state.attached_collision_objects.append(AttachedCollisionObject(
                link_name='tool_center', object=proxy, touch_links=['left_finger', 'right_finger']))
        else:
            if remove:
                diff.robot_state.attached_collision_objects.append(AttachedCollisionObject(
                    link_name='tool_center', object=CollisionObject(id='part', operation=CollisionObject.REMOVE)))
            diff.world.collision_objects = [geometry('bench', 'world', (0, 0, 0)),
                                            geometry('landing_pad', 'world', (0, 0, 0)),
                                            geometry('part', 'world', position)]
        require(self.call(ApplyPlanningScene, ApplyPlanningScene.Request(scene=diff)).success,
                'Could not update MoveIt scene')

    def landing_contact(self, allowed):
        # At touchdown only the carried part may touch the target support. Keep
        # the bench, divider, fingers and all arm links collision-checked.
        req = GetPlanningScene.Request()
        req.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
        matrix = self.call(GetPlanningScene, req).scene.allowed_collision_matrix
        for key in ('part', 'landing_pad'):
            if key not in matrix.entry_names:
                matrix.entry_names.append(key)
                for row in matrix.entry_values:
                    row.enabled.append(False)
                matrix.entry_values.append(AllowedCollisionEntry(enabled=[False]*len(matrix.entry_names)))
        a, b = (matrix.entry_names.index(k) for k in ('part', 'landing_pad'))
        matrix.entry_values[a].enabled[b] = allowed
        matrix.entry_values[b].enabled[a] = allowed
        diff = PlanningScene(is_diff=True, allowed_collision_matrix=matrix)
        diff.robot_state.is_diff = True
        require(self.call(ApplyPlanningScene, ApplyPlanningScene.Request(scene=diff)).success,
                'Could not update placement contact')

    def valid(self, state):
        response = self.call(GetStateValidity, GetStateValidity.Request(robot_state=state, group_name='arm'))
        return response.valid, [(c.contact_body_1, c.contact_body_2) for c in response.contacts]

    def execute(self, names, path, duration, client):
        require(len(path) > 0 and duration > 0, 'Empty motion')
        request = FollowJointTrajectory.Goal()
        request.trajectory.joint_names = names
        start = self.state().joint_state
        q = dict(zip(start.name, start.position))
        prev = [q[n] for n in names]
        points, lengths = [], []
        for row in path:
            require(len(row) == len(names) and all(map(isfinite, row)), 'Malformed path')
            step = max(abs(a-b) for a,b in zip(prev, row))
            if step < 1e-7:
                continue
            require(step < (.24 if names == ARM else .031), 'Discontinuous trajectory')
            points.append(row)
            lengths.append(step)
            prev = row
        if not points:
            return
        total = sum(lengths)
        # Cosine ease-in/out along the planned path. Retain all collision-checked waypoints.
        duration = max(duration, total * pi / (2 * (.78 if names == ARM else .055)))
        travelled = 0.
        for row, step in zip(points, lengths):
            travelled += step
            t = duration * (.5 + asin(min(1., 2 * travelled / total - 1)) / pi)
            request.trajectory.points.append(JointTrajectoryPoint(
                positions=list(row), time_from_start=seconds(t)))
        handle = self.wait(client.send_goal_async(request))
        require(handle.accepted, 'Controller rejected motion')
        try:
            result = self.wait(handle.get_result_async(), 5 * duration + 8)
        except BaseException:
            if rclpy.ok():
                self.wait(handle.cancel_goal_async(), 2)
            raise
        require(result.status == GoalStatus.STATUS_SUCCEEDED and result.result.error_code == 0,
                f'Controller failure {result.status} {result.result}')
        deadline = monotonic() + 2.
        tolerance = .0005 if names == ARM else .0003
        while True:
            actual = self.state().joint_state
            observed = dict(zip(actual.name, actual.position))
            error = max(abs(observed[n] - value) for n, value in zip(names, points[-1]))
            if error < tolerance:
                break
            require(monotonic() < deadline, f'Excess endpoint error {error}')
        print(f'  {len(points)} waypoints, maximum final error {error:.6f}', flush=True)

    def follow(self, trajectory, duration):
        require(set(trajectory.joint_names) == set(ARM), 'Unexpected MoveIt joints')
        order = [trajectory.joint_names.index(n) for n in ARM]
        path = [[point.positions[j] for j in order] for point in trajectory.points]
        self.execute(ARM, path, duration, self.arm)

    def approach(self, xyz):
        print('Planning approach', xyz, flush=True)
        target = PoseStamped(pose=pose(*xyz, down=True))
        target.header.frame_id = 'world'
        req = GetPositionIK.Request()
        req.ik_request.group_name = 'arm'
        req.ik_request.ik_link_name = 'tool_center'
        req.ik_request.pose_stamped = target
        req.ik_request.avoid_collisions = True
        req.ik_request.robot_state = self.state()
        yaw = atan2(xyz[1], xyz[0])
        req.ik_request.robot_state.joint_state.position = [yaw, .32, 1.18, 0., 1.64, yaw, 0., 0.]
        req.ik_request.timeout = seconds(1)
        result = self.call(GetPositionIK, req)
        require(result.error_code.val == 1, f'No collision-free IK ({result.error_code.val})')
        q = dict(zip(result.solution.joint_state.name, result.solution.joint_state.position))
        print('  KDL solution', [round(q[n], 4) for n in ARM], flush=True)
        req = GetMotionPlan.Request()
        motion = req.motion_plan_request
        motion.group_name, motion.pipeline_id, motion.planner_id = 'arm', 'ompl', 'RRTConnect'
        motion.start_state = self.state()
        ok, contacts = self.valid(motion.start_state)
        require(ok, f'Invalid start {contacts}')
        motion.allowed_planning_time, motion.num_planning_attempts = 3., 2
        motion.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=n, position=q[n], tolerance_above=.0001,
                            tolerance_below=.0001, weight=1.) for n in ARM])]
        plan = self.call(GetMotionPlan, req).motion_plan_response
        require(plan.error_code.val == 1, f'OMPL failure {plan.error_code.val}')
        self.follow(plan.trajectory.joint_trajectory, 3.6)

    def line(self, y, z, duration):
        print(f'Cartesian target {X} {y} {z}', flush=True)
        req = GetCartesianPath.Request()
        req.header.frame_id = 'world'
        req.group_name, req.link_name = 'arm', 'tool_center'
        req.start_state, req.avoid_collisions = self.state(), True
        req.max_step, req.jump_threshold = .006, 4.
        req.waypoints = [pose(X, y, z, down=True)]
        result = self.call(GetCartesianPath, req)
        require(result.error_code.val == 1 and result.fraction > .999999,
                f'Incomplete Cartesian path {result.fraction:.4f}, code {result.error_code.val}')
        self.follow(result.solution.joint_trajectory, duration)

    def grip(self, close):
        print('Closing jaws' if close else 'Opening jaws', flush=True)
        self.execute(HAND, [[.026, .026] if close else [0., 0.]], .95, self.hand)

    def demo(self, target=None):
        initial = part_position()
        require(dist(initial, (X, PICK, .17)) < .003, f'Part outside fixture {initial}')
        self.scene(initial)
        # Negative control. A folded pose intersecting the bench must be rejected.
        bad = self.state()
        bad.joint_state.position = [0., 1.40, 1.0, 0., .60, 0., 0., 0.]
        valid, contacts = self.valid(bad)
        require(not valid and any('bench' in pair for pair in contacts), f'Collision check failed: {contacts}')
        print('PASS bench collision detected', contacts[:2], flush=True)
        if target is not None:
            self.approach(target)
            return
        self.approach((X, PICK, CLEAR))
        self.line(PICK, .175, 1.8)
        self.grip(True)
        self.scene(offset=0.)
        self.line(PICK, CLEAR, 2.)
        lifted = part_position()
        print('Lifted part', lifted, flush=True)
        require(dist(lifted, (X, PICK, CLEAR-.0115)) < .012, 'Grasp did not lift the part')
        self.scene(offset=CLEAR-lifted[2])
        self.line(PLACE, CLEAR, 3.2)
        carried = part_position()
        print('Transferred part', carried, flush=True)
        require(dist(carried, (X, PLACE, CLEAR-.0115)) < .014, 'Lost load during transfer')
        self.landing_contact(True)
        self.line(PLACE, .178, 1.9)
        self.grip(False)
        dropped = part_position()
        print("After release", dropped, flush=True)
        self.scene(dropped, remove=True)
        self.landing_contact(False)
        valid, contacts = self.valid(self.state())
        require(valid, f"Invalid released state {contacts}")
        self.line(PLACE, CLEAR, 1.9)
        final = part_position()
        error = dist(final, (X, PLACE, .17))
        print(f'Released part {final}, centre error {error*1000:.2f} mm', flush=True)
        require(error < .012, 'Part outside placement tolerance')
        print('PASS autonomous pick and place', flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--target', type=float, nargs=3, metavar=('X','Y','Z'))
    args = parser.parse_args()
    require(os.getenv('ROS_LOCALHOST_ONLY') == '1' and
            os.getenv('IGN_PARTITION', '').startswith('workcell_'), 'Use the isolated workcell launcher')
    rclpy.init()
    try:
        node = Workcell()
        try:
            node.demo(args.target)
        finally:
            node.destroy_node()
    finally:
        rclpy.try_shutdown()
