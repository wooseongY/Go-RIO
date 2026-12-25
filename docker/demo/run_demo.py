#!/usr/bin/env python3
"""Plays public recordings of the paper into Go-RIO, headless, and compares the ATE with Tables I and III."""
import json
import os
import re
import statistics
import subprocess
import sys
import tempfile
import time

import rosbag
import rospy
from nav_msgs.msg import Odometry
from nodelet.srv import NodeletList
from std_msgs.msg import String

HERE = os.path.dirname(os.path.abspath(__file__))
DATA = os.environ.get('DATA', '/data')
OUT = os.environ.get('OUT') or tempfile.mkdtemp(prefix='gorio_')
RUNS = int(os.environ.get('RUNS', '1'))
RATE = os.environ.get('RATE', '1')                      # 1 is the authors' rate
LAUNCH_ARGS = os.environ.get('LAUNCH_ARGS', '').split()  # more launch arguments, for experiments
STRICT = os.environ.get('STRICT') == '1'                # exit code 0 only if all five criteria are tested and met
# ROS unloads the nodelets when a heartbeat is late by more than 4 s, which can happen on a busy computer.
BOND_TIMEOUT = os.environ.get('BOND_TIMEOUT') == '1'    # 1 keeps this ROS default
EVO_PYTHON = '/opt/evo-venv/bin/python'

SEQUENCES = {
    'cp': dict(launch='ntu_cp.launch', bag='cp_2022-02-26.bag', gt='gt_odom.txt',
               radar='/radar_enhanced_pcl', imu='/vectornav/imu', limit=1.049),
    'URBAN_A0': dict(launch='msc_urban.launch', bag='URBAN_A0.bag', gt='RTK_GPS.txt',
                     radar='/oculii_radar/point_cloud', imu='/imu/data', limit=2.636),
}
# FULL: as released. NO_GP: without the GP preintegration edge. NO_FILTER: second build that keeps under-ground points.
VARIANTS = {'FULL': ('/catkin_ws', []), 'NO_GP': ('/catkin_ws', ['enable_preintegration:=false']),
            'NO_FILTER': ('/catkin_ws_nofilter', [])}
PAPER = {('cp', 'FULL'): 0.699, ('cp', 'NO_FILTER'): 1.307, ('cp', 'NO_GP'): 2.029,
         ('URBAN_A0', 'FULL'): 1.757, ('URBAN_A0', 'NO_FILTER'): 2.163, ('URBAN_A0', 'NO_GP'): 12.412}


def wait_for(condition, timeout, step=0.5):
    end = time.time() + timeout
    while time.time() < end:
        if condition():
            return True
        time.sleep(step)
    return False


def nodelets_loaded():
    try:
        return len(rospy.ServiceProxy('/radarslam_nodelet_manager/list', NodeletList)().nodelets) == 3
    except rospy.ServiceException:
        return False


def read(path):
    with open(path, errors='replace') as src:
        return src.read()


def backend_frames(log):
    """Frames the back-end has taken, from the statistics it prints on the "time" command."""
    # Two lines carry the count; the nodelets print at the same time, so one of them can be garbled.
    found = re.findall(r'Cloud intake (?:lag|backlog): .* n=(\d+)', read(log))
    return int(found[-1]) if found else 0


def run_once(seq, variant, index):
    conf = SEQUENCES[seq]
    workspace, args = VARIANTS[variant]
    name = os.path.join(OUT, '%s_%s_%d' % (seq, variant, index))
    bag_file, log_file = os.path.join(DATA, conf['bag']), name + '.log'
    with rosbag.Bag(bag_file) as bag:
        frames = bag.get_message_count(conf['radar'])
    poses = []

    def on_odom(msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        poses.append((msg.header.stamp.to_sec(), p.x, p.y, p.z, q.x, q.y, q.z, q.w))

    sub = rospy.Subscriber('/odom', Odometry, on_odom, queue_size=5000)
    command = rospy.Publisher('/command', String, queue_size=5)
    script = 'source "$0/devel/setup.bash" && exec roslaunch --wait "$@"'
    with open(log_file, 'w') as log:
        slam = subprocess.Popen(['bash', '-c', script, workspace, '/catkin_ws/headless/' + conf['launch'],
                                 'enable_rviz:=false', 'result_prefix:=' + name] + args + LAUNCH_ARGS,
                                stdout=log, stderr=log)
        try:
            if not wait_for(lambda: nodelets_loaded() and command.get_num_connections() > 0
                            and sub.get_num_connections() > 0, 90):
                raise RuntimeError('nodelets did not start, see ' + log_file)
            began = time.time()
            subprocess.run(['rosbag', 'play', '-q', '-d', '3', '--clock', '--rate=' + RATE, bag_file,
                            '--topics', conf['radar'], conf['imu']], stdout=log, stderr=log, check=True)
            played = time.time() - began
            # The back-end takes at most one frame every 0.1 s of wall time and works off its queue after the bag.
            time.sleep(max(5, began + 0.1 * frames - time.time()))
            taken = -1
            while True:
                size = os.path.getsize(log_file)
                time.sleep(20)
                if os.path.getsize(log_file) != size:
                    continue
                command.publish('time')
                time.sleep(3)
                before, taken = taken, backend_frames(log_file)
                if taken >= len(poses) or taken == before:
                    break
            drained = time.time() - began
            command.publish('output_aftmapped')
            written = wait_for(lambda: os.path.exists(name + '_ns.txt'), 20)
            time.sleep(2)
        finally:
            slam.terminate()
            slam.wait()
            sub.unregister()
            command.unregister()
    with open(name + '_odom.txt', 'w') as dense:
        dense.writelines(' '.join('%.9f' % v for v in p) + '\n' for p in poses)
    result = dict(sequence=seq, variant=variant, run=index, frames=frames, odometry=len(poses), backend=taken,
                  play_s=round(played, 1), drained_s=round(drained, 1), load=os.getloadavg())
    if not written:
        print('[demo] %-8s %-9s run %d: %d frames, %d odometry poses, the nodelets stopped answering, no trajectory'
              % (seq, variant, index, frames, len(poses)), flush=True)
        return result
    gt = os.path.join(DATA, conf['gt'])
    positions = []
    if seq != 'cp':
        subprocess.run([sys.executable, os.path.join(HERE, 'make_gt.py'), gt, name + '_gt.txt'], check=True)
        gt, positions = name + '_gt.txt', ['positions']
    for key, est in (('graph', name + '.txt'), ('front_end', name + '_odom.txt')):
        done = subprocess.run([EVO_PYTHON, os.path.join(HERE, 'evaluate.py'), gt, est] + positions,
                              stdout=subprocess.PIPE, check=True)
        result[key] = json.loads(done.stdout.decode().strip().splitlines()[-1])
    with open(name + '.json', 'w') as out:
        json.dump(result, out, indent=1)
    print('[demo] %-8s %-9s run %d: %d frames, %d odometry poses, %d in the back-end, %d keyframes, ATE %.3f m'
          % (seq, variant, index, frames, len(poses), taken, result['graph']['poses'], result['graph']['ate']),
          flush=True)
    return result


def main():
    sequences = [s for s in os.environ.get('SEQUENCES', 'cp URBAN_A0').split()
                 if os.path.exists(os.path.join(DATA, SEQUENCES[s]['bag']))]
    variants = os.environ.get('VARIANTS', 'FULL').split()
    if not sequences:
        print('[demo] no recording found in %s: run docker/fetch_data.sh and mount the folder at /data' % DATA)
        return 2
    os.makedirs(OUT, exist_ok=True)
    print('[demo] sequences %s, playback rate %s, results in %s' % (' '.join(sequences), RATE, OUT), flush=True)
    core = subprocess.Popen(['roscore'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        time.sleep(4)
        rospy.set_param('/use_sim_time', True)
        rospy.set_param('/bond_disable_heartbeat_timeout', not BOND_TIMEOUT)
        rospy.init_node('gorio_demo', disable_signals=True)
        results = [run_once(s, v, i) for i in range(1, RUNS + 1) for s in sequences for v in variants]
    finally:
        core.terminate()
        core.wait()

    print('\n[demo] median ATE of %d run(s) in m, SE(3) alignment, evo (paper, Tables I and III)' % RUNS)
    median = {}
    for seq in sequences:
        for variant in variants:
            values = [r['graph']['ate'] for r in results
                      if (r['sequence'], r['variant']) == (seq, variant) and 'graph' in r]
            median[seq, variant] = statistics.median(values or [float('nan')])
            print('[demo]   %-8s %-9s %7.3f  (%.3f)  runs: %s' % (
                seq, variant, median[seq, variant], PAPER[seq, variant], ' '.join('%.3f' % v for v in values)))
    # Limits fixed before the first run. None: this run has not the data to test the criterion.
    checks = {'A no frame lost': all(min(r['odometry'], r['backend']) >= 0.99 * r['frames'] for r in results)}
    for key, seq in (('B', 'cp'), ('C', 'URBAN_A0')):
        limit = SEQUENCES[seq]['limit']
        checks['%s %s ATE <= %.3f m' % (key, seq, limit)] = (
            median[seq, 'FULL'] <= limit if (seq, 'FULL') in median else None)
    for key, text, other in (('D', 'GP integration helps', 'NO_GP'), ('E', 'ground filter helps', 'NO_FILTER')):
        checks['%s %s on both sequences' % (key, text)] = (
            all(median[s, 'FULL'] < median[s, other] for s in SEQUENCES)
            if all((s, v) in median for s in SEQUENCES for v in ('FULL', other)) else None)
    print()
    for key, value in checks.items():
        print('[demo] criterion %s: %s' % (key, {True: 'ok', False: 'FAIL', None: 'not tested in this run'}[value]))
    if STRICT:
        good = all(value is True for value in checks.values())
    else:                                                # B to E, as far as tested; A is only reported
        good = all('graph' in r for r in results) and not any(
            value is False for key, value in checks.items() if not key.startswith('A'))
    print('[demo] exit code %d; 0 means that %s' % (not good, 'all five criteria are tested and met' if STRICT else
                                                    'every run gave a trajectory and no tested criterion of B to E failed'))
    return 0 if good else 1


if __name__ == '__main__':
    sys.exit(main())
