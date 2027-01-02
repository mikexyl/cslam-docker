#!/usr/bin/env python3
"""Write an SB-SLAM launch-argument file for MAES from a paper run's experiment_setup.yaml.

    make_launch_args.py <experiment_setup.yaml> <out.args>

The output holds the run's resolved_launch_arguments, one `name:=value` per line, for
`ros2 launch ... $(grep -v '^#' <out.args>)`. Left out:
  - arguments the MAES system config sets per robot (bags, rate, shutdown timer, router,
    Rerun host, recording id);
  - the names of the VIO and loop-closure parameter sets, which are printed: they go to the system
    config's options (vio_params, loop_params), and the sets to vio_params/ and loop_closure_params/;
  - arguments the launch no longer declares (vio_mode, enable_dcs), with the run's values
    noted in the header;
  - empty values, which ros2 launch rejects.
Model paths are rewritten to /sb_slam_models, where the system config mounts the paper
runs' TensorRT engines.
"""
import os
import sys

import yaml

PER_ROBOT = ('play_bags', 'bag_rate', 'bag_playback_duration', 'start_zenoh_router',
             'rerun_host', 'rerun_recording_id')
PARAMETER_SETS = ('vio_dataset_name', 'distributed_dataset_name')
REMOVED = ('vio_mode', 'enable_dcs')
MODEL_DIRS = ('/home/mikexyl/workspaces/sb_slam_ros2/src/xfeat-cpp/onnx_model',
              '/home/mikexyl/workspaces/sb_slam_ros2_ws/src/xfeat-cpp/onnx_model')


def main(src, out):
    setup = yaml.safe_load(open(src))
    args = {k: str(v) for k, v in setup['resolved_launch_arguments'].items()}
    removed = {k: args.pop(k) for k in REMOVED if k in args}
    for k in PER_ROBOT:
        args.pop(k, None)
    for k in PARAMETER_SETS:
        print(f'{k}: {args.pop(k, None)}')
    empty = sorted(k for k, v in args.items() if v == '')
    for k in empty:
        del args[k]
    for k, v in args.items():
        if k.startswith('models.'):
            base = next((d for d in MODEL_DIRS if v.startswith(d + '/')), None)
            if base is None:
                sys.exit(f'{k}: {v} is not under a known model directory')
            args[k] = '/sb_slam_models/' + os.path.relpath(v, base)
    run = os.path.join(*os.path.normpath(os.path.abspath(src)).split(os.sep)[-3:-1])
    with open(out, 'w') as f:
        f.write(f'# SB-SLAM launch arguments for MAES, one `name:=value` per line.\n'
                f'# Written by make_launch_args.py from the paper run {run}\n'
                f'# ({setup["launch_file"]}).\n'
                f'# Not here: per-robot arguments the system config sets ({", ".join(PER_ROBOT)}),\n'
                f'# empty values ({", ".join(empty) or "none"}),\n'
                f'# and arguments the launch no longer has '
                f'({", ".join(f"{k}={v}" for k, v in removed.items()) or "none"}).\n'
                f'# The launch defaults have changed since this run, so every other value is passed.\n')
        for k, v in args.items():
            f.write(f'{k}:={v}\n')
    print(f'{out}: {len(args)} arguments')


if __name__ == '__main__':
    main(*sys.argv[1:])
