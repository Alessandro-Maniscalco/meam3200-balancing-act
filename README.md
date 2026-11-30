# MEAM 3200 Balancing Act
Goal: Reproduce the PID simulations and record Team 4’s bench trials.

Choose **Code → Download ZIP**, extract it, and open `hardware` in desktop MATLAB. Start with the [original course bench script](hardware/BEAM_BALANCE.m) if the TA wants the course workflow. The [USB-first lab instructions](gavin_instructions.md) cover the optional recording runner.

| Need | Open or run |
| --- | --- |
| Evidence to show at the lab | [Task 1 report](Task_1_Report.pdf) and [instructor test output](simulation/results/pid_test.txt) |
| MATLAB simulations | In `simulation`, run `run_deliverable2` with Control System Toolbox. The first rerun downloads the two protected course files from the pinned upstream repo. `part2_simulation` shows the live animation. |
| Bench test without the rig | In `hardware`, run `test_recording`. It checks sample persistence, gain metadata, completion status, plotting, and input limits with synthetic data. |
| Record and review lab trials | In `hardware`, run `run_bench` and then `plot_runs` after shutdown. Runner logs stay in local `hardware/logs`. The original script writes `balancing_run_log.xlsx` in the current folder. Copy or rename that file after each trial. |
| Videos | [Simulation replay](media/01_simulation_replay.mp4) and [bench walkthrough](media/02_bench_walkthrough.mp4) |

[Original course bench script](hardware/BEAM_BALANCE.m) is restored as supplied at the pinned course revision. It selects COM4 and proceeds from calibration to motor output. Use it with the TA present. `run_bench` uses the separate `BEAM_BALANCE_bench.m` and offers USB-only calibration.

## Course requirements

Complete Task 1 before attending the lab. Task 2 needs an initial hardware trial and two tuned gain sets, with measured plots and a comparison to simulation. Bring the Task 1 report and collect the data described in the handoff. The official PDF is attached to the course assignment. [Canvas assignment and PDF](https://canvas.upenn.edu/courses/1950488/assignments/15079746) · [Lab signup](https://forms.gle/x3HedJMoYkcnrBLu8) · [Pinned course code](https://github.com/penn-figueroa-lab/meam3200-project/tree/95e065bf4047d0f12dfd9ecb45c791eac2a19ab8)

The hardware folder expects the course-wired Nano, IMU and ESC. Follow the course power sequence and the TA’s bench instructions. The [original Arduino sketch](hardware/nano_matlab/nano_matlab.ino) is included as supplied. The optional watchdog sketch is for TA-approved use. Regression tests cover recording in MATLAB and compilation for Arduino Nano. On-rig calibration and the powered trials happen at the lab.
