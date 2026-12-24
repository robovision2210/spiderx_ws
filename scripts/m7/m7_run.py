#!/usr/bin/env python3
"""SpiderX M7/M8/M9 simulation run driver and recorder (SIMULATION ONLY).

Drives the M5.5 locomotion node (started with --turning, and with --steering for steering:=true,
by spiderx_bringup fortress_m7_odometry.launch.py and the launches that include it) and records
what the leg odometry, the EKF, SLAM or AMCL, Nav2 and the simulator report, for
scripts/m7/score_m7.py.

  Both modes first wait until the locomotion node sees the controller, joint states and pose.
  drive  (M7c, M8): settle, arm, a scripted plan of whole gait cycles on /cmd_vel at 10 Hz (wall),
         ended at a cycle boundary, disarm; then, with --save-map, the SLAM map is saved
         (nav2_map_server map_saver_cli).
  nav    (M9): settle, wait for AMCL, the map -> odom transform and Nav2, arm, send NavigateToPose
         goals in the map frame one after another (Nav2 /cmd_vel_nav -> m7_nav_cmd_adapter ->
         /cmd_vel; this driver publishes no command), stop, disarm.

Plan switching (drive): a segment's command is replaced while the last phase of its last cycle is
in flight, so the node finishes that cycle and takes the next family, or stops, at the cycle
boundary (the node changes family and level only there).

Simulator ground truth (/spiderx/sim/world_poses) is recorded for evaluation and the live stops
only; it is never an input of the odometry, the EKF, SLAM, AMCL or Nav2. Its per-pose stamps are
zero (the Gazebo pose bridge), so it is stamped with the latest /clock on receipt.

Live stops (estop service, then exit 2): FAULTED; tilt > 0.10 rad or z < 0.045 m in 2 consecutive
ground-truth samples; travel > --max-travel-m from the arm pose; a command rejection while armed
(drive); the locomotion status older than 5 s (wall); the wall cap. SIGINT/SIGTERM: stop, disarm,
exit 4.

Usage: m7_run.py --mode drive|nav --out DIR [--plan w3,t3,...] [--save-map]
       [--goal X,Y[,YAW] ...] [--wall-cap-s S]
Exit: 0 complete, 1 a navigation goal did not succeed, 2 live stop, 3 driver error, 4 interrupted.
"""
import argparse
import json
import math
import os
import signal
import subprocess
import sys
import time

WALK, TURN, ARC = 'walk', 'turn', 'arc'            # m55_command family names
# plan segments: (kind, direction, whole cycles). The kind is a family or, for curves (steering),
# one of ARC_KINDS: the widest or the tightest curve to a side. Consecutive segments change kind.
ARC_KINDS = {'l': 'arc_left', 'r': 'arc_right', 'L': 'arc_left_tight', 'R': 'arc_right_tight'}
KINDS = {'w': WALK, 't': TURN, **ARC_KINDS}
DRIVE_PLAN = ((WALK, 1, 3), (TURN, 1, 3), (WALK, 1, 3), (TURN, -1, 3), (WALK, 1, 2))
TILT_MAX_RAD, Z_MIN_M = 0.10, 0.045
STATUS_STALE_S = 5.0                               # wall
SETTLE_SIM_S, SETTLE_Z_RANGE_M = 10.0, 0.005
POST_SIM_S = 5.0                                   # recorded after DISARMED
GT_RECORD_PERIOD_S = 0.05                          # sim
IMU_DECIMATION = 5
NAV_READY_WALL_S = 300.0
SUCCEEDED = 4                                      # action_msgs/GoalStatus


def stamp_s(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def family_of(kind):
    return ARC if kind in ARC_KINDS.values() else kind


def arc_levels(arcs):
    """{kind: (speed, signed yaw rate)} of the widest and the tightest curve to each side, from
    the locomotion status (steering.arcs)."""
    out = {}
    for side, sign in (('left', 1), ('right', -1)):
        mine = sorted((a for a in arcs if a['rate_rad_s'] * sign > 0),
                      key=lambda a: abs(a['yaw_rad']) / a['stride_m'])
        if mine:
            for kind, a in ((f'arc_{side}', mine[0]), (f'arc_{side}_tight', mine[-1])):
                out[kind] = (a['speed_m_s'], a['rate_rad_s'])
    return out


def validate_plan(plan):
    for (kind, sign, n) in plan:
        if kind not in KINDS.values() or sign not in (1, -1) or not (isinstance(n, int) and n >= 1):
            raise ValueError(f'bad plan segment {(kind, sign, n)}')
    for a, b in zip(plan, plan[1:]):
        if a[0] == b[0]:
            raise ValueError('consecutive plan segments must change kind')
    return tuple(plan)


def last_phase_in_flight(status, family, sign, counter, target, n_phases):
    """True while the last phase of the segment's last cycle is in flight."""
    g = status.get('goal')
    if g is None or counter != target - sign:
        return False
    last_from = n_phases - 1 if sign > 0 else 1
    return (g.get('b_from') == last_from and g.get('direction') == sign
            and g.get('family', WALK) == family)


def parse_plan(text):
    """'w3,t3,w3,t-3,w2' -> ((walk, 1, 3), (turn, 1, 3), ...): w = walk, t = turn, l and r = walk
    along the widest left or right curve, L and R = the tightest (the curves need steering); a
    negative count runs that many cycles in reverse (backwards; turning clockwise)."""
    out = []
    for tok in text.split(','):
        tok = tok.strip()
        if len(tok) < 2 or tok[0] not in KINDS:
            raise argparse.ArgumentTypeError(f'bad plan token {tok!r}')
        try:
            k = int(tok[1:])
        except ValueError:
            raise argparse.ArgumentTypeError(f'bad plan token {tok!r}') from None
        if k == 0:
            raise argparse.ArgumentTypeError(f'bad plan token {tok!r}')
        out.append((KINDS[tok[0]], 1 if k > 0 else -1, abs(k)))
    try:
        return validate_plan(out)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(str(exc)) from None


def node_ready(status):
    """True once the locomotion node itself reports what `arm` needs: the joint trajectory action
    server found, and joint states and the body pose arriving."""
    mon = status.get('monitors') or {}
    return bool((mon.get('graph') or {}).get('action_server_present')) and \
        mon.get('joint_states_age_s') is not None and mon.get('body_pose_age_s') is not None


def parse_goal(text):
    parts = [float(v) for v in text.split(',')]
    if len(parts) not in (2, 3) or not all(math.isfinite(v) for v in parts):
        raise argparse.ArgumentTypeError(f'goal must be X,Y[,YAW]: {text!r}')
    return tuple(parts)


class Recorder:
    def __init__(self, out):
        self.out = out
        self.files = {}

    def write(self, stream, rec):
        f = self.files.get(stream)
        if f is None:
            f = self.files[stream] = open(os.path.join(self.out, f'{stream}.jsonl'), 'a',
                                          buffering=1)
        f.write(json.dumps(rec, sort_keys=True) + '\n')

    def close(self):
        for f in self.files.values():
            f.close()


class Driver:
    def __init__(self, args):
        import rclpy
        import tf2_ros
        from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
        from nav_msgs.msg import Odometry, Path
        from sensor_msgs.msg import Imu
        from std_msgs.msg import String
        from std_srvs.srv import Trigger
        from tf2_msgs.msg import TFMessage
        from spiderx_controller import m55_contract as c55
        from spiderx_controller import m55_locomotion as loc
        from spiderx_controller import m55_rclpy as m55r
        self.rclpy, self.Twist, self.m55r = rclpy, Twist, m55r
        self.args = args
        self.mode = args.mode
        self.rec = Recorder(args.out)
        self.cfg = loc.load_config()
        self.plan = validate_plan(args.plan or DRIVE_PLAN)
        self.goals = list(args.goal or [])
        self.t0_wall = time.monotonic()
        self.done = None
        self.interrupted = False
        self.phase = 'wait_status'
        self.status = None
        self.status_wall = None
        self.status_key = None
        self.status_rec_wall = 0.0
        self.gt = None
        self.clock_s = None
        self.gt_window = []
        self.gt_last_rec = -1e9
        self.gt_bad = 0
        self.bad_samples = 0
        self.arm_gt = None
        self.arm_rejections = None
        self.arm_wall = None
        self.levels = None
        self.arcs = {}                                  # {arc kind: (speed, signed yaw rate)}
        self.seg_i, self.seg_c0 = 0, None
        self.calls = {}
        self.goal_i, self.goal_handle, self.goal_pending = 0, None, False
        self.goal_results = []
        self.nav_ready_since = None
        self.amcl_seen = False
        self.post_until = None
        self.map_saved = None
        self.imu_n = 0
        self.counts = {}
        self.node = rclpy.create_node('spiderx_m7_run')
        n = self.node
        n.create_subscription(String, c55.STATUS_TOPIC, self._on_status, 10)
        n.create_subscription(TFMessage, self.cfg.monitor.pose_topic, self._on_gt, 10)
        from rclpy.qos import qos_profile_sensor_data
        from rosgraph_msgs.msg import Clock
        n.create_subscription(Clock, '/clock', self._on_clock, qos_profile_sensor_data)
        n.create_subscription(Odometry, '/spiderx/leg_odometry',
                              lambda m: self._on_odom('leg_odom', m), 50)
        n.create_subscription(Odometry, '/odometry/filtered', lambda m: self._on_odom('ekf', m),
                              50)
        n.create_subscription(Imu, '/imu/data', self._on_imu, 50)
        n.create_subscription(Twist, '/cmd_vel', lambda m: self._on_twist('cmd_vel', m), 20)
        if self.mode == 'nav':
            n.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._on_amcl, 10)
            n.create_subscription(Twist, '/cmd_vel_nav',
                                  lambda m: self._on_twist('cmd_vel_nav', m), 20)
            n.create_subscription(String, '/spiderx/nav_adapter/status', self._on_adapter, 10)
            n.create_subscription(Path, '/plan', self._on_plan, 10)
            from nav2_msgs.action import NavigateToPose
            from rclpy.action import ActionClient
            self.NavigateToPose = NavigateToPose
            self.nav = ActionClient(n, NavigateToPose, 'navigate_to_pose')
        self.cmd_pub = n.create_publisher(Twist, '/cmd_vel', 10) if self.mode == 'drive' else None
        self.clients = {name: n.create_client(Trigger, f'{c55.SERVICE_PREFIX}/{name}')
                        for name in ('arm', 'stop', 'disarm', 'estop')}
        self.Trigger = Trigger
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, n)
        n.create_timer(0.1, self._tick)
        n.create_timer(0.5, self._sample_tf)
        self.event('start', mode=self.mode, plan=[list(s) for s in self.plan],
                   goals=[list(g) for g in self.goals], argv=sys.argv[1:])

    # ------------------------------------------------------------------ recording
    def event(self, kind, **kw):
        gt = None if self.gt is None else {'t': self.gt[0], **self.gt[1]}
        self.rec.write('events', {'wall_s': time.monotonic() - self.t0_wall, 'event': kind,
                                  'phase': self.phase, 'gt': gt, **kw})

    def _count(self, key):
        self.counts[key] = self.counts.get(key, 0) + 1

    def _on_status(self, msg):
        try:
            st = json.loads(msg.data)
        except ValueError:
            self._count('status_unparsed')
            return
        self.status, self.status_wall = st, time.monotonic()
        g = st.get('goal') or {}
        tr = st.get('turning') or {}
        sg = st.get('steering') or {}
        key = (st.get('state'), st.get('boundary'), st.get('level'), st.get('cycles'),
               tr.get('turn_cycles'), sg.get('arc_cycles'), tr.get('family'), g.get('b_from'),
               g.get('family'),
               json.dumps(st.get('command_rejections'), sort_keys=True),
               json.dumps(st.get('intent'), sort_keys=True), tuple(st.get('faults') or ()))
        wall = time.monotonic()
        if key != self.status_key or wall - self.status_rec_wall >= 2.0:
            self.status_key, self.status_rec_wall = key, wall
            mon = st.get('monitors') or {}
            steer = {} if not sg else {'arc_cycles': sg.get('arc_cycles'),
                                       'planned_pose': sg.get('planned_pose')}
            self.rec.write('status', {
                **steer,
                'wall_s': wall - self.t0_wall, 'sim_s': mon.get('sim_time_s'),
                'state': st.get('state'), 'mode': st.get('mode'),
                'dispatch_gate': st.get('dispatch_gate'), 'boundary': st.get('boundary'),
                'level': st.get('level'), 'cycles': st.get('cycles'),
                'turn_cycles': tr.get('turn_cycles'), 'family': tr.get('family'),
                'planned_yaw_rad': tr.get('planned_yaw_rad'),
                'planned_xy_m': st.get('planned_displacement_xy_m'),
                'phases_completed': st.get('phases_completed'), 'goal': st.get('goal'),
                'intent': st.get('intent'), 'rejections': st.get('command_rejections'),
                'accepted': st.get('commands_accepted'), 'faults': st.get('faults'),
                'last_refusal': st.get('last_refusal')})

    def _on_clock(self, msg):
        self.clock_s = stamp_s(msg.clock)

    def _on_gt(self, msg):
        codes, pose = self.m55r.body_pose_sample(msg.transforms, self.cfg)
        if pose is None:
            self.gt_bad += 1
            return
        # the Gazebo pose bridge leaves the per-pose stamps at zero: the latest /clock instead
        t = stamp_s(msg.transforms[0].header.stamp) or self.clock_s
        if t is None:
            self._count('gt_before_clock')
            return
        p = {'x': pose['xy'][0], 'y': pose['xy'][1], 'z': pose['z'], 'yaw': pose['yaw'],
             'roll': pose['roll'], 'pitch': pose['pitch'], 'tilt': pose['tilt']}
        self.gt = (t, p)
        if t - self.gt_last_rec >= GT_RECORD_PERIOD_S:
            self.gt_last_rec = t
            self.rec.write('gt', {'t': t, **p})
        self.gt_window = [s for s in self.gt_window if s[0] >= t - SETTLE_SIM_S] + [(t, p)]
        if self.phase not in ('wait_status', 'node_ready', 'settle'):
            bad = p['tilt'] > TILT_MAX_RAD or p['z'] < Z_MIN_M
            self.bad_samples = self.bad_samples + 1 if bad else 0
            if self.bad_samples >= 2:
                self.live_stop('tilt_or_height', tilt=p['tilt'], z=p['z'])
            elif self.arm_gt is not None:
                d = math.hypot(p['x'] - self.arm_gt['x'], p['y'] - self.arm_gt['y'])
                if d > self.args.max_travel_m:
                    self.live_stop('travel', travel_m=d)

    def _on_odom(self, stream, m):
        p, tw = m.pose.pose, m.twist.twist
        self.rec.write(stream, {'t': stamp_s(m.header.stamp), 'frame': m.header.frame_id,
                                'child': m.child_frame_id, 'x': p.position.x,
                                'y': p.position.y, 'yaw': yaw_of(p.orientation),
                                'vx': tw.linear.x, 'vy': tw.linear.y, 'wz': tw.angular.z})

    def _on_imu(self, m):
        self.imu_n += 1
        if self.imu_n % IMU_DECIMATION == 0:
            w = m.angular_velocity
            self.rec.write('imu', {'t': stamp_s(m.header.stamp), 'frame': m.header.frame_id,
                                   'wx': w.x, 'wy': w.y, 'wz': w.z})

    def _on_twist(self, stream, m):
        self.rec.write(stream, {'wall_s': time.monotonic() - self.t0_wall, 'vx': m.linear.x,
                                'vy': m.linear.y, 'wz': m.angular.z})

    def _on_amcl(self, m):
        self.amcl_seen = True
        p = m.pose.pose
        self.rec.write('amcl', {'t': stamp_s(m.header.stamp), 'x': p.position.x,
                                'y': p.position.y, 'yaw': yaw_of(p.orientation),
                                'cov_xx': m.pose.covariance[0], 'cov_yy': m.pose.covariance[7],
                                'cov_aa': m.pose.covariance[35]})

    def _on_adapter(self, m):
        self.rec.write('adapter', {'wall_s': time.monotonic() - self.t0_wall, 'status': m.data})

    def _on_plan(self, m):
        pts = [(q.pose.position.x, q.pose.position.y) for q in m.poses]
        length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))
        self.rec.write('plan', {'t': stamp_s(m.header.stamp), 'frame': m.header.frame_id,
                                'n': len(pts), 'length_m': length,
                                'first': pts[0] if pts else None,
                                'last': pts[-1] if pts else None})

    def _sample_tf(self):
        from rclpy.time import Time
        out = {'wall_s': time.monotonic() - self.t0_wall}
        for name, (target, source) in (('odom_fp', ('odom', 'base_footprint')),
                                       ('map_fp', ('map', 'base_footprint')),
                                       ('map_odom', ('map', 'odom'))):
            try:
                tf = self.tf_buffer.lookup_transform(target, source, Time())
            except Exception:                     # not (yet) available: recorded as absent
                continue
            tr = tf.transform
            out[name] = {'t': stamp_s(tf.header.stamp), 'x': tr.translation.x,
                         'y': tr.translation.y, 'yaw': yaw_of(tr.rotation)}
        if len(out) > 1:
            self.rec.write('tf', out)

    # ------------------------------------------------------------------ services
    def call(self, name):
        fut = self.clients[name].call_async(self.Trigger.Request())
        self.calls[name] = fut
        self.event('request', name=name)
        return fut

    def result(self, name):
        fut = self.calls.get(name)
        if fut is None or not fut.done():
            return None
        r = fut.result()
        return (bool(r.success), r.message) if r is not None else (False, 'no response')

    def live_stop(self, reason, **kw):
        if self.done is not None:
            return
        if self.cmd_pub is not None:
            self.cmd_pub.publish(self.Twist())
        if self.clients['estop'].service_is_ready():
            self.call('estop')
        self.event('live_stop', reason=reason, **kw)
        self.finish(2, reason)

    def finish(self, code, reason):
        if self.done is None:
            self.done = (code, reason)
            self.event('finish', code=code, reason=reason)

    # ------------------------------------------------------------------ the plan
    def _counter(self, family):
        st = self.status
        if family == ARC:
            return (st.get('steering') or {}).get('arc_cycles')
        return st.get('cycles') if family == WALK else (st.get('turning') or {}).get(
            'turn_cycles')

    def _command(self, kind, sign):
        tw = self.Twist()
        if family_of(kind) == ARC:
            speed, rate = self.arcs[kind]
            tw.linear.x, tw.angular.z = sign * speed, sign * rate
        elif kind == WALK:
            tw.linear.x = sign * self.levels['walk']
        else:
            tw.angular.z = sign * self.levels['turn']
        return tw

    def _tick(self):
        if self.done is not None:
            return
        wall = time.monotonic()
        if wall - self.t0_wall > self.args.wall_cap_s:
            return self.live_stop('wall_cap', wall_s=wall - self.t0_wall)
        if self.interrupted:
            return self._interrupt()
        st = self.status
        if st is not None and self.phase != 'wait_status' and \
                wall - self.status_wall > STATUS_STALE_S:
            return self.live_stop('status_stale', age_s=wall - self.status_wall)
        if st is not None and st.get('state') == 'FAULTED':
            return self.live_stop('faulted', faults=st.get('faults'))
        getattr(self, '_phase_' + self.phase)(st)

    def _phase_wait_status(self, st):
        if st is None or st.get('state') != 'DISARMED' or 'turning' not in st:
            return
        i = self.args.level
        self.levels = {'walk': st['levels_m_s'][i], 'turn': st['turning']['rates_rad_s'][i],
                       'n_phases': st['phases_per_cycle']}
        self.event('levels', levels=self.levels, all_walk=st['levels_m_s'],
                   all_turn=st['turning']['rates_rad_s'], mode_reported=st.get('mode'),
                   dispatch_gate=st.get('dispatch_gate'))
        if 'steering' in st:
            self.arcs = arc_levels(st['steering']['arcs'])
            self.event('arcs', arcs={k: list(v) for k, v in self.arcs.items()},
                       all_arcs=st['steering']['arcs'])
        missing = sorted({k for k, _, _ in self.plan if family_of(k) == ARC and
                          k not in self.arcs}) if self.mode == 'drive' else []
        if missing:
            return self.finish(3, f'the locomotion node has no {missing} (steering:=true?)')
        self.phase = 'node_ready'

    def _phase_node_ready(self, st):
        if node_ready(st):
            self.event('node_ready', monitors=st.get('monitors'))
            self.gt_window = []              # settle with the locomotion node up
            self.phase = 'settle'

    def _phase_settle(self, st):
        w = self.gt_window
        if len(w) < 2 or w[-1][0] - w[0][0] < SETTLE_SIM_S - 0.2:
            return
        zs = [p['z'] for _, p in w]
        if max(zs) - min(zs) > SETTLE_Z_RANGE_M or min(zs) < Z_MIN_M or \
                max(p['tilt'] for _, p in w) > TILT_MAX_RAD:
            return
        self.event('settled', z_range_m=max(zs) - min(zs), samples=len(w))
        self.phase = 'nav_ready' if self.mode == 'nav' else 'arm'

    def _phase_nav_ready(self, st):
        from rclpy.time import Time
        if self.nav_ready_since is None:
            self.nav_ready_since = time.monotonic()
        ok = self.nav.server_is_ready() and self.amcl_seen and \
            self.tf_buffer.can_transform('map', 'base_footprint', Time())
        if ok:
            self.event('nav_ready')
            self.phase = 'arm'
        elif time.monotonic() - self.nav_ready_since > NAV_READY_WALL_S:
            self.event('nav_not_ready', server=self.nav.server_is_ready(), amcl=self.amcl_seen)
            self.finish(3, 'nav_not_ready')

    def _phase_arm(self, st):
        if not self.clients['arm'].service_is_ready():
            return
        self.call('arm')
        self.phase = 'arming'

    def _phase_arming(self, st):
        r = self.result('arm')
        if r is None:
            return
        self.event('arm_response', success=r[0], message=r[1])
        if not r[0]:
            return self.finish(3, 'arm_refused')
        if self.cmd_pub is not None:
            self.cmd_pub.publish(self.Twist())          # holds the lease from the arm on
        self.arm_wall = time.monotonic()
        self.arm_gt = None if self.gt is None else dict(self.gt[1])
        self.arm_rejections = None                      # taken from the first armed status
        self.phase = 'run_drive' if self.mode == 'drive' else 'run_nav'

    def _phase_run_drive(self, st):
        rej = json.dumps(st.get('command_rejections'), sort_keys=True)
        if self.arm_rejections is None:
            if self.status_wall <= self.arm_wall or st.get('state') == 'DISARMED':
                self.cmd_pub.publish(self.Twist())
                return
            self.arm_rejections = rej
            self.event('armed_status', state=st.get('state'), rejections=st.get(
                'command_rejections'))
        elif rej != self.arm_rejections:
            return self.live_stop('command_rejected', rejections=st.get('command_rejections'))
        kind, sign, n = self.plan[self.seg_i]
        fam = family_of(kind)
        counter = self._counter(fam)
        if self.seg_c0 is None:
            self.seg_c0 = counter
            self.event('segment_start', index=self.seg_i, family=fam, segment=kind, direction=sign,
                       cycles=n, counter=counter)
        self.cmd_pub.publish(self._command(kind, sign))
        target = self.seg_c0 + sign * n
        if last_phase_in_flight(st, fam, sign, counter, target, self.levels['n_phases']):
            self.event('segment_last_phase', index=self.seg_i, counter=counter)
            self.seg_i, self.seg_c0 = self.seg_i + 1, None
            if self.seg_i < len(self.plan) and family_of(self.plan[self.seg_i][0]) == fam:
                # the next curve shares this counter, which reaches `target` only when the phase
                # in flight ends
                self.seg_c0 = target
                nk, ns, nn = self.plan[self.seg_i]
                self.event('segment_start', index=self.seg_i, family=fam, segment=nk, direction=ns,
                           cycles=nn, counter=target)
            if self.seg_i == len(self.plan):
                self.cmd_pub.publish(self.Twist())
                self.phase = 'stopping'

    def _phase_run_nav(self, st):
        if self.goal_pending or self.goal_handle is not None:
            return
        if self.goal_i >= len(self.goals):
            self.call('stop')
            self.phase = 'stopping'
            return
        x, y, *rest = self.goals[self.goal_i]
        yaw = rest[0] if rest else 0.0
        goal = self.NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        self.goal_pending = True
        self.goal_sent_wall = time.monotonic()
        self.event('goal_sent', index=self.goal_i, x=x, y=y, yaw=yaw)
        fut = self.nav.send_goal_async(goal)
        fut.add_done_callback(self._on_goal_response)

    def _on_goal_response(self, fut):
        handle = fut.result()
        self.goal_pending = False
        if handle is None or not handle.accepted:
            self.event('goal_rejected', index=self.goal_i)
            self.goal_results.append({'index': self.goal_i, 'status': 'rejected'})
            self.goal_i += 1
            return
        self.goal_handle = handle
        self.event('goal_accepted', index=self.goal_i)
        handle.get_result_async().add_done_callback(self._on_goal_result)

    def _on_goal_result(self, fut):
        res = fut.result()
        status = None if res is None else res.status
        self.goal_results.append({'index': self.goal_i, 'status': status,
                                  'wall_s': time.monotonic() - self.goal_sent_wall})
        self.event('goal_result', index=self.goal_i, status=status,
                   succeeded=status == SUCCEEDED)
        self.goal_handle = None
        self.goal_i += 1

    def _phase_stopping(self, st):
        if self.cmd_pub is not None:
            self.cmd_pub.publish(self.Twist())
        if st.get('state') == 'READY' and st.get('goal') is None:
            self.event('ready_at_end', boundary=st.get('boundary'))
            self.call('disarm')
            self.phase = 'disarming'

    def _phase_disarming(self, st):
        if st.get('state') == 'DISARMED':
            self.event('disarmed', disarm=self.result('disarm'))
            self.post_until = None if self.gt is None else self.gt[0] + POST_SIM_S
            self.phase = 'post'

    def _phase_post(self, st):
        if self.gt is not None and self.post_until is not None and self.gt[0] < self.post_until:
            return
        if self.args.save_map:
            self.map_saved = self.save_map()
        if self.mode == 'nav' and not all(r.get('status') == SUCCEEDED
                                          for r in self.goal_results):
            return self.finish(1, 'goal_not_succeeded')
        self.finish(0, 'complete')

    def save_map(self):
        base = os.path.join(self.args.out, 'map')
        # --free 0.196: map_server reloads the saved unknown pixels (205) as unknown; with the
        # default 0.25 they would load as free (occupancy 1 - 205/255 = 0.196 < 0.25)
        cmd = ['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', base,
               '--occ', '0.65', '--free', '0.196', '--ros-args', '-p', 'use_sim_time:=true']
        try:
            p = subprocess.run(cmd, capture_output=True, text=True, timeout=90)
            code, tail = p.returncode, (p.stdout + p.stderr)[-2000:]
        except subprocess.TimeoutExpired:
            code, tail = None, 'timeout'
        ok = code == 0 and os.path.exists(base + '.yaml') and os.path.exists(base + '.pgm')
        self.event('map_saved', ok=ok, returncode=code, output_tail=tail)
        return ok

    def _interrupt(self):
        if self.cmd_pub is not None:
            self.cmd_pub.publish(self.Twist())
        if 'stop' not in self.calls and self.clients['stop'].service_is_ready():
            self.call('stop')
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        self.event('interrupted')
        self.finish(4, 'interrupted')

    def summary(self):
        return {'schema': 'spiderx.m7.run/1', 'mode': self.mode, 'done': list(self.done),
                'plan': [list(s) for s in self.plan] if self.mode == 'drive' else None,
                'segments_completed': self.seg_i if self.mode == 'drive' else None,
                'goals': [list(g) for g in self.goals], 'goal_results': self.goal_results,
                'levels': self.levels, 'arm_gt': self.arm_gt, 'gt_bad_samples': self.gt_bad,
                'map_saved': self.map_saved, 'counts': self.counts,
                'wall_s': time.monotonic() - self.t0_wall,
                'non_claims': ['simulation only', 'not hardware', 'not human operation']}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--mode', choices=('drive', 'nav'), required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--save-map', action='store_true')
    ap.add_argument('--goal', action='append', type=parse_goal,
                    help='map-frame goal X,Y[,YAW] (nav; repeat for a sequence)')
    ap.add_argument('--plan', type=parse_plan, default=None,
                    help="drive plan, e.g. 'w3,t3,w3,t-3,w2' (the default); l r L R: curves "
                         '(steering:=true)')
    ap.add_argument('--level', type=int, default=-1, help='level index (default: fastest)')
    ap.add_argument('--max-travel-m', type=float, default=1.0)
    ap.add_argument('--wall-cap-s', type=float, default=90 * 60.0)
    args = ap.parse_args(argv)
    if args.mode == 'nav' and not args.goal:
        ap.error('--mode nav needs at least one --goal')
    os.makedirs(args.out, exist_ok=True)
    import rclpy
    rclpy.init()
    drv = Driver(args)

    def _sig(signum, frame):
        drv.interrupted = True
    signal.signal(signal.SIGINT, _sig)
    signal.signal(signal.SIGTERM, _sig)
    try:
        while drv.done is None:
            rclpy.spin_once(drv.node, timeout_sec=0.05)
        end = time.monotonic() + 2.0                 # let the last requests go out
        while time.monotonic() < end:
            rclpy.spin_once(drv.node, timeout_sec=0.05)
    except Exception as exc:                         # driver error: stop, record, exit 3
        drv.event('driver_error', error=repr(exc))
        drv.done = (3, 'driver_error')
    with open(os.path.join(args.out, 'summary.json'), 'w') as f:
        json.dump(drv.summary(), f, indent=1, sort_keys=True)
    drv.rec.close()
    code = drv.done[0]
    drv.node.destroy_node()
    rclpy.try_shutdown()
    return code


if __name__ == '__main__':
    sys.exit(main())
