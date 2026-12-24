"""The servo system inside the real ros2_control stack, with VIRTUAL servos only.

Each live test starts servo_bench.launch.py on its own localhost-only ROS domain. No simulator and
no device is involved, and no gait is dispatched: the goals below are single-joint test moves.
"""

import os
import re
import signal
import subprocess
import time
import xml.etree.ElementTree as ET

import pytest
import rclpy
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import (ListControllers, ListHardwareComponents,
                                         SetHardwareComponentState, SwitchController)
from lifecycle_msgs.msg import State
from rclpy.action import ActionClient
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

SHARE = get_package_share_directory('spiderx_firmware')
CONTROLLER_CONFIG = os.path.join(get_package_share_directory('spiderx_controller'), 'config')
XACRO = os.path.join(SHARE, 'urdf', 'spiderx_servo_bench.urdf.xacro')
TEMPLATE = os.path.join(SHARE, 'config', 'actuator_interface_template.yaml')


def load(path):
    with open(path) as f:
        return yaml.safe_load(f)


LEGS = load(os.path.join(CONTROLLER_CONFIG, 'spiderx_legs.yaml'))
JOINTS = {j['name']: j for leg in LEGS['legs'].values() for j in leg['joints'].values()}


# ------------------------------------------------------------------ files
def test_description_carries_the_map_and_the_soft_limits():
    xml = subprocess.run(['xacro', XACRO], capture_output=True, text=True, check=True).stdout
    system = ET.fromstring(xml).find('ros2_control')
    assert system.find('hardware/plugin').text == 'spiderx_firmware/ServoSystem'
    servo_map = load(os.path.join(SHARE, 'config', 'servo_map_virtual.yaml'))
    joints = system.findall('joint')
    assert {j.get('name') for j in joints} == set(JOINTS) == set(servo_map['joints'])
    assert len(joints) == 12
    for j in joints:
        p = {e.get('name'): float(e.text) for e in j.findall('param')}
        name = j.get('name')
        assert (p['soft_lower'], p['soft_upper']) == (
            JOINTS[name]['soft_lower'], JOINTS[name]['soft_upper'])
        assert p['max_velocity_rad_s'] == LEGS['motion_constraints']['max_joint_velocity_rad_s']
        for key, value in servo_map['joints'][name].items():
            assert p[key] == value
    assert 'gazebo' not in xml


def test_description_refuses_a_simulator_backend():
    r = subprocess.run(['xacro', XACRO, 'sim_backend:=fortress'], capture_output=True, text=True)
    assert r.returncode != 0 and 'sim_backend:=none' in r.stderr


def test_bench_controllers_match_the_simulation_controllers():
    sim = load(os.path.join(CONTROLLER_CONFIG, 'spiderx_ros2_controllers.yaml'))
    bench = load(os.path.join(SHARE, 'config', 'servo_bench_controllers.yaml'))
    assert (bench['/servo_bench/leg_trajectory_controller'] == sim['leg_trajectory_controller'])
    sim['controller_manager']['ros__parameters']['use_sim_time'] = False
    assert bench['/servo_bench/controller_manager'] == sim['controller_manager']


# ------------------------------------------------------------------ live stack
class Bench:
    _domain = 201 + os.getpid() % 24  # up to 229; the controller tests use 150-199

    def __init__(self, tmp_path, *args):
        Bench._domain += 1
        self.log = tmp_path / 'launch.log'
        env = {**os.environ, 'ROS_DOMAIN_ID': str(Bench._domain), 'ROS_LOCALHOST_ONLY': '1',
               'ROS_LOG_DIR': str(tmp_path / 'ros_log')}
        self.process = subprocess.Popen(
            ['ros2', 'launch', 'spiderx_firmware', 'servo_bench.launch.py', *args],
            stdout=open(self.log, 'w'), stderr=subprocess.STDOUT, env=env,
            start_new_session=True)
        os.environ['ROS_LOCALHOST_ONLY'] = '1'
        self.context = Context()
        rclpy.init(context=self.context, domain_id=Bench._domain)
        self.node = rclpy.create_node('servo_bench_test', context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.joints, self.clients = {}, {}
        self.node.create_subscription(
            JointState, '/servo_bench/joint_states',
            lambda m: self.joints.update(zip(m.name, m.position)), 10)

    def until(self, condition, timeout_s, what):
        end = time.monotonic() + timeout_s
        while time.monotonic() < end:
            if condition():
                return
            assert self.process.poll() is None or 'REFUSED' in what, self.log.read_text()
            self.executor.spin_once(timeout_sec=0.05)
        raise AssertionError(f'timed out waiting for {what}\n{self.log.read_text()}')

    def call(self, service_type, service, **fields):
        if service not in self.clients:
            self.clients[service] = self.node.create_client(
                service_type, f'/servo_bench/controller_manager/{service}')
        client = self.clients[service]
        self.until(client.service_is_ready, 30, service)
        future = client.call_async(service_type.Request(**fields))
        self.until(future.done, 30, f'the answer of {service}')
        return future.result()

    def wait_active(self):
        # Do not call the controller manager before the spawner is done: with a second client
        # opening and closing on the same service, the spawner sometimes never got its answer.
        self.until(lambda: re.search(r'\[spawner-\d+\]: process has finished cleanly',
                                     self.log.read_text()), 60, 'the spawner to finish')
        found = {c.name: c.state for c in self.call(ListControllers, 'list_controllers').controller}
        assert found == {'joint_state_broadcaster': 'active',
                         'leg_trajectory_controller': 'active'}
        self.until(lambda: len(self.joints) == 12, 10, 'joint states')

    def start_move(self, joint, position, duration_s):
        client = ActionClient(self.node, FollowJointTrajectory,
                              '/servo_bench/leg_trajectory_controller/follow_joint_trajectory')
        self.until(client.server_is_ready, 20, 'the trajectory action')
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = sorted(JOINTS)
        goal.trajectory.points = [JointTrajectoryPoint(
            positions=[position if n == joint else 0.0 for n in sorted(JOINTS)],
            time_from_start=Duration(sec=duration_s))]
        sent = client.send_goal_async(goal)
        self.until(sent.done, 10, 'the goal response')
        assert sent.result().accepted
        return sent.result().get_result_async()

    def move(self, joint, position, duration_s):
        result = self.start_move(joint, position, duration_s)
        self.until(result.done, duration_s + 15, 'the goal result')
        return result.result().status

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        self.until(lambda: time.monotonic() > end, seconds + 5, 'the wait')

    def close(self):
        if self.process.poll() is None:
            os.killpg(self.process.pid, signal.SIGINT)
            try:
                self.process.wait(20)
            except subprocess.TimeoutExpired:
                os.killpg(self.process.pid, signal.SIGKILL)
                self.process.wait()
        self.executor.shutdown()
        self.node.destroy_node()
        rclpy.shutdown(context=self.context)


@pytest.fixture
def bench(tmp_path):
    started = []

    def start(*args):
        started.append(Bench(tmp_path, *args))
        return started[-1]
    yield start
    for b in started:
        b.close()


def test_moves_and_stops_at_the_soft_limit(bench):
    b = bench()
    b.wait_active()
    assert max(abs(v) for v in b.joints.values()) < 0.005
    topics = dict(b.node.get_topic_names_and_types())
    assert '/servo_bench/joint_states' in topics
    assert '/joint_states' not in topics and '/tf' not in topics

    # rf_hip is mounted the other way round in the virtual map.
    assert b.move('rf_hip', 0.2, 1) == GoalStatus.STATUS_SUCCEEDED
    b.until(lambda: abs(b.joints['rf_hip'] - 0.2) < 0.01, 5, 'rf_hip at 0.2 rad')
    assert all(abs(v) < 0.005 for n, v in b.joints.items() if n != 'rf_hip')

    limit = JOINTS['rf_hip']['soft_upper']
    b.move('rf_hip', limit + 0.5, 4)
    b.spin_for(1.0)
    assert abs(b.joints['rf_hip'] - limit) < 0.005


def test_after_a_fault_the_old_motion_does_not_resume(bench):
    """The bus dies during a move. ros2_control leaves the trajectory controller active, so the
    servo system itself must not follow the old trajectory once the hardware is activated again.
    """
    b = bench('virtual_fail_after_s:=10.0')

    def states():
        parts = b.call(ListHardwareComponents, 'list_hardware_components').component
        return [p.state.label for p in parts]
    b.wait_active()
    b.start_move('rf_hip', 0.5, 30)  # still running long after the fault
    b.until(lambda: states() == ['unconfigured'], 40, 'the hardware to stop')
    # The log passes through ros2 launch, so its line can arrive after the service's answer.
    b.until(lambda: 'FAULT, torque off: reading the servos failed 3 times in a row'
            in b.log.read_text(), 10, 'the fault in the log')

    active = State(id=State.PRIMARY_STATE_ACTIVE, label='active')
    assert b.call(SetHardwareComponentState, 'set_hardware_component_state',
                  name='SpiderXServoSystem', target_state=active).ok
    b.spin_for(0.3)
    held = b.joints['rf_hip']
    assert 0.0 < held < 0.4  # it stopped partway
    b.spin_for(2.0)          # the old trajectory would move it by 0.03 rad in this time
    assert abs(b.joints['rf_hip'] - held) < 0.004

    name = ['leg_trajectory_controller']
    strict = SwitchController.Request.STRICT
    assert b.call(SwitchController, 'switch_controller', deactivate_controllers=name,
                  strictness=strict).ok
    assert b.call(SwitchController, 'switch_controller', activate_controllers=name,
                  strictness=strict).ok
    assert abs(b.joints['rf_hip'] - held) < 0.004
    assert b.move('rf_hip', 0.0, 1) == GoalStatus.STATUS_SUCCEEDED  # a fresh start follows
    b.until(lambda: abs(b.joints['rf_hip']) < 0.01, 5, 'rf_hip back at zero')


@pytest.mark.parametrize('controller_type, message', [
    (None, "controller_type 'None' has no driver in this build"),
    ('virtual', 'servo_id is not filled in'),
])
def test_an_unfilled_template_is_refused(bench, tmp_path, controller_type, message):
    servo_map = load(TEMPLATE)
    assert servo_map['hardware']['controller_type'] is None
    servo_map['hardware']['controller_type'] = controller_type
    path = tmp_path / 'servo_map.yaml'
    path.write_text(yaml.safe_dump(servo_map))
    b = bench(f'servo_map:={path}')
    b.until(lambda: 'REFUSED' in b.log.read_text(), 40, 'REFUSED')
    assert message in b.log.read_text()
    assert 'Active: holding' not in b.log.read_text()
