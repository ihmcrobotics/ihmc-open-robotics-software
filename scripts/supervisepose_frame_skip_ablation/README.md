# SupervisePose frame-skip ablation

Compares pose tracking with failure recovery off (`foundationpose`) and on (`supervisepose`) when the 12 recorded
sequences are played at 2 fps. Evaluation only: this branch is not meant to be merged into develop.

The code is on `feature/supervisepose_evaluation` in three repositories:

- `ihmc-open-robotics-software`: `SupervisePoseFrameSkipAblation`, `SupervisePoseEvaluationListener`, and this folder
- `alex`: `AlexSupervisePoseFrameSkipAblation`
- `unitree-h1`: `H1SupervisePoseFrameSkipAblation`

## Files

- `run_ablation.sh <alex|h1> <sequence> <foundationpose|supervisepose>`: one run
- `run_all.sh`: all 24 runs, skipping those already done (`RERUN=1` repeats them)
- `run_missing.sh`: retries the sequences listed in it that have no summary yet
- `make_table.py [results folder]`: prints the table and writes `frame_skip_ablation_results.csv`
- `match_svo.py`: matches the labeled frames to frame numbers in the SVO recordings; its data paths are for one machine
- `printcp.gradle`: Gradle init script that adds a `printRuntimeClasspath` task
- `results/`: summary and event log of each run, and the CSV

## Before running

The run scripts read the Java classpath from `alex.cp` and `unitree-h1.cp` in this folder. They are specific to one
machine, so they are not committed. Create them with the `printRuntimeClasspath` task, passing `printcp.gradle` as an
init script and this folder's absolute path as `-DcpOut`. The SupervisePose Docker nodes must be running on ROS domain 166.

New runs are written to `~/supervisepose_frame_skip_ablation`.
