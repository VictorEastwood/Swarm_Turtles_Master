"""Local five-domain end-to-end regression. No serial ports or real robots required."""

import contextlib
import math
import os
from pathlib import Path
import signal
import shutil
import sqlite3
import subprocess
import tempfile
import time

import rclpy
from rclpy.context import Context
from rclpy.qos import qos_profile_sensor_data
from robot_interfaces.msg import CurrentRelativePoseArray, RobotDistance, TurtleObservation
import yaml

IDS = range(1, 6)
OFFSETS = [0j, 3+1j, -2+3j, 1-4j, -4-2j]
START = 2**32-3000


def rotation(angle):
    return complex(math.cos(angle), math.sin(angle))


def position(i, t):
    return OFFSETS[i-1] + complex(math.sin(1.1*i*t), math.cos((0.6*i+0.18)*t))


def packet(i, step):
    t = step * 0.04
    stamp = (START + 40*step) % 2**32
    msg = TurtleObservation(id=i, domain_id=80+i, system_time=stamp, has_odom=True)
    msg.odom.header.stamp.sec = stamp//1000
    msg.odom.header.stamp.nanosec = (stamp % 1000)*1000000
    p = position(i, t)
    local = (p - OFFSETS[i-1]) * rotation(-0.3*(i-1))
    pose = msg.odom.pose.pose
    pose.position.x, pose.position.y = local.real, local.imag
    pose.position.z = float(i*100)  # Must not enter the planar solve.
    pose.orientation.z = math.sin(t*0.1)
    pose.orientation.w = math.cos(t*0.1)
    msg.distances = [RobotDistance(id=j, dis=abs(p-position(j, t))) for j in IDS if i != j]
    # Deliberately unrelated RTK coordinates. The estimator must ignore these.
    msg.has_rtk = msg.rtk_fixed = True
    msg.fix_type = 6
    msg.latitude_deg, msg.longitude_deg = float(i), float(i+10)
    return msg


def run(root):
    db = root/'logger.db'
    config = root/'fleet.yaml'
    config.write_text(yaml.safe_dump({
        '/**': {'ros__parameters': {'source_domains': [80+i for i in IDS],
                                    'robot_ids': list(IDS), 'reference_robot_id': 1}},
        'initial_relative_pose_solver': {'ros__parameters': {
            'first_solve_delay_ms': 3000, 'solve_period_ms': 1000}},
    }))
    os.environ.update(ROS_LOCALHOST_ONLY='1', ROS_LOG_DIR=str(root),
                      QT_QPA_PLATFORM='offscreen', ROS_DOMAIN_ID='80')
    process = subprocess.Popen(
        ['ros2', 'launch', 'swarm_robot_bringup', 'master_launch.py',
         'config:='+str(config), 'db_path:='+str(db), 'master_domain:=80'],
        start_new_session=True)
    contexts, nodes, publishers, messages, seen = [], [], [], [], set()
    try:
        rclpy.init()
        monitor = rclpy.create_node('monitor')
        nodes.append(monitor)
        monitor.create_subscription(CurrentRelativePoseArray,
                                    '/current_relative_poses', messages.append, 20)
        monitor.create_subscription(TurtleObservation, '/master/observation',
                                    lambda m: seen.add(m.id), qos_profile_sensor_data)
        for i in IDS:
            context = Context()
            context.init(domain_id=80+i)
            contexts.append(context)
            node = rclpy.create_node('edge_'+str(i), context=context)
            nodes.append(node)
            publishers.append(node.create_publisher(TurtleObservation, '/turtle/observation', 50))

        def spin_until(deadline):
            while time.monotonic() < deadline:
                assert process.poll() is None, 'Master exited'
                rclpy.spin_once(monitor, timeout_sec=0.005)

        deadline = time.monotonic()+12
        while not (messages and all(p.get_subscription_count() for p in publishers)):
            assert time.monotonic() < deadline, 'Missing master nodes'
            spin_until(time.monotonic()+0.05)
        publishers[0].publish(packet(2, 0))  # Wrong domain and UWB ID must be rejected.
        start = time.monotonic()
        for step in range(200):
            for i in IDS:
                publishers[i-1].publish(packet(i, step))
            spin_until(start+(step+1)*0.04)
        spin_until(time.monotonic()+0.3)
        assert any(name == 'live_global_trajectory_node'
                   for name, _ in monitor.get_node_names_and_namespaces())
        assert monitor.count_subscribers('/master/observation') >= 2
        assert seen == set(IDS)
        latest = messages[-1]
        assert latest.id == 1 and latest.solution_id
        assert {p.id for p in latest.poses if p.status == p.VALID} == {2, 3, 4, 5}, latest
        errors, angles = [], []
        for peer in latest.poses:
            t = ((peer.system_time-START) % 2**32)/1000
            assert 7.5 <= t < 8
            expected = (position(peer.id, t)-position(1, t))*rotation(-t*0.2)
            p, q = peer.pose.position, peer.pose.orientation
            assert p.z == 0.0 and q.x == q.y == 0.0
            errors.append(abs(complex(p.x, p.y)-expected))
            angles.append(abs(math.remainder(2*math.atan2(q.z, q.w)-0.3*(peer.id-1), 2*math.pi)))
        print('Max error (m/rad)', max(errors), max(angles), flush=True)
        assert max(errors) < 0.01 and max(angles) < 0.005
        spin_until(time.monotonic()+1.1)
        assert len(messages[-1].poses) == 4 and all(
            p.status == p.STALE for p in messages[-1].poses)
        with contextlib.closing(sqlite3.connect('file:'+str(db)+'?mode=ro', uri=True)) as con:
            counts = con.execute('SELECT domain_id,robot_id,count(*) FROM observations '
                                 'GROUP BY domain_id,robot_id ORDER BY robot_id').fetchall()
            print('Recorded rows', counts, flush=True)
            assert counts == [(80+i, i, 200) for i in IDS]
            assert con.execute('SELECT count(*) FROM ranges').fetchone()[0] == 4000
            assert con.execute('PRAGMA integrity_check').fetchone()[0] == 'ok'
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(8)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGTERM)
                process.wait(4)
        for node in reversed(nodes):
            node.destroy_node()
        for context in contexts:
            context.try_shutdown()
        rclpy.try_shutdown()

    # Verify that no companion -wal file is needed after a normal shutdown.
    archived = root/'archived.db'
    shutil.copyfile(db, archived)
    with contextlib.closing(sqlite3.connect('file:'+str(archived)+'?immutable=1', uri=True)) as con:
        assert con.execute('SELECT count(*) FROM observations').fetchone()[0] == 1000
        assert con.execute('SELECT count(*) FROM ranges').fetchone()[0] == 4000
        assert con.execute('PRAGMA integrity_check').fetchone()[0] == 'ok'



if __name__ == '__main__':
    with tempfile.TemporaryDirectory() as directory:
        run(Path(directory))
