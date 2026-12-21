#!/usr/bin/env python3
"""Headless CognitiveDrone data-collection demo (driver around the upstream scripts).

Uses the unmodified upstream classes from catkin_ws/src/drone_sim/scripts:
  SpawnerModels.recording_json() with SpawnerCamera -> records spline trajectories
      (images + 4D actions + poses) to <home>/ardupilot_docker/recorded_dataset/...
  SpawnerModels.recording_json() with BenchCamera   -> closed-loop goal reaching that
      logs SUCCESS/FAIL to <home>/ardupilot_docker/goal_reaching_log.csv
for the first N tasks of each selected <Category>/<Type> task JSON.

Environment:
  DEMO_TASKS   comma list of "<Category>/<Type>:N"
  DEMO_WORKDIR directory for the truncated task JSONs (required)
  DEMO_BENCH   1 (default) to also run the BenchCamera loop, 0 to skip it
"""
import json
import os
import sys
import time

import rosgraph
import rospy
from gazebo_msgs.srv import GetModelState

HOME = os.path.expanduser('~')
REPO = os.path.join(HOME, 'ardupilot_docker')
DATA = os.path.join(REPO, 'model_for_data_collection')
SCRIPTS = os.path.join(REPO, 'catkin_ws', 'src', 'drone_sim', 'scripts')
DEFAULT_TASKS = ('Human Recognition/Celebrities:2,Human Recognition/Patterns:2,'
                 'Reasoning/Animals:2,Reasoning/Logos:2,Reasoning/Letters:2,Reasoning/Digits:2')


def parse_tasks(spec):
    tasks = []
    for item in spec.split(','):
        item = item.strip()
        if not item:
            continue
        name, _, count = item.rpartition(':')
        cat, _, typ = name.partition('/')
        tasks.append((cat, typ, int(count)))
    return tasks


def prepare_workdir(workdir, tasks):
    """Category/Type symlinks to the bundled models plus truncated Type.json files."""
    for cat, typ, count in tasks:
        os.makedirs(os.path.join(workdir, cat), exist_ok=True)
        link = os.path.join(workdir, cat, typ)
        if not os.path.islink(link):
            os.symlink(os.path.join(DATA, cat, typ), link)
        with open(os.path.join(DATA, cat, typ + '.json'), encoding='utf-8') as f:
            entries = json.load(f)[:count]
        with open(os.path.join(workdir, cat, typ + '.json'), 'w', encoding='utf-8') as f:
            json.dump(entries, f, indent=2)


def wait_for_master(timeout):
    deadline = time.time() + timeout
    while not rosgraph.is_master_online():
        if time.time() > deadline:
            raise RuntimeError('ROS master did not start')
        time.sleep(1.0)


def wait_for_drone(timeout):
    rospy.wait_for_service('/gazebo/get_model_state', timeout=timeout)
    get_state = rospy.ServiceProxy('/gazebo/get_model_state', GetModelState)
    deadline = time.time() + timeout
    while time.time() < deadline:
        if get_state('iris_demo', 'world').success:
            return
        time.sleep(1.0)
    raise RuntimeError('model iris_demo did not appear in Gazebo')


def main():
    tasks = parse_tasks(os.environ.get('DEMO_TASKS', DEFAULT_TASKS))
    workdir = os.environ['DEMO_WORKDIR']
    run_bench = os.environ.get('DEMO_BENCH', '1') == '1'
    prepare_workdir(workdir, tasks)
    wait_for_master(60)

    # spawn_model.py reads these parameters at import time.
    rospy.set_param('/DATA_SET_TO_RECORD_PATH', workdir)
    rospy.set_param('/CATEGORY', tasks[0][0])
    rospy.set_param('/TYPE', tasks[0][1])
    rospy.set_param('/IS_MATH', False)
    sys.path.insert(0, SCRIPTS)
    import spawn_model  # noqa: E402  (upstream module, needs the parameters above)

    rospy.init_node('collect_demo', anonymous=True)
    wait_for_drone(120)
    spawner = spawn_model.SpawnerModels()
    recorder = spawn_model.SpawnerCamera(init_point=spawner.init_pose)
    bench = spawn_model.BenchCamera(init_point=spawner.init_pose)
    gates = spawn_model.SpawnerGates(path=spawn_model.MODELS_PATH,
                                     bg_path=spawn_model.BACKGROUND_PATH, pose=[-5, 5])
    rospy.sleep(2.0)  # let the first camera frames arrive

    for cat, typ, count in tasks:
        t0 = time.time()
        print('[demo] recording %d task(s) of %s/%s' % (count, cat, typ), flush=True)
        spawner.count = 1
        spawner.recording_json(gates, recorder, cat, typ)
        if run_bench:
            print('[demo] benchmark loop on %s/%s' % (cat, typ), flush=True)
            spawner.count = 1
            spawner.recording_json(gates, bench, cat, typ)
        print('[demo] %s/%s done in %.0f s wall' % (cat, typ, time.time() - t0), flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
