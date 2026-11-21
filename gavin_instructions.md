# Gavin’s lab instructions
Goal: Run the physical beam tests and save the results for our report.

I finished Task 1, including the MATLAB code, the instructor tests, and all nine simulations. Sign up as **Team 4** and bring the [Task 1 report](Task_1_Report.pdf). [Lab signup](https://forms.gle/x3HedJMoYkcnrBLu8)

1. **Check the setup with the TA.** Download and unzip the repo. Open `hardware` in desktop MATLAB with motor power off. Run `run_bench`, select the Arduino port, and choose `usb`. Hold the beam level to calibrate, then gently raise the motor end. Use `plot_runs` to check the angle and rate while lifting. Enter a sign of `-1` for either sensor that reads backwards, and `+1` otherwise.
2. **Get the starting gains.** Ask the TA for the local conversion in **µs of throttle pulse per amp** near level. Run `gains = convert_gains(usPerA)` using that value. If it’s unavailable or the result is out of range, ask the TA to approve conservative PWM gains. Confirm both throttle limits with the TA.
3. **Do a 2-second checkout.** Run `run_bench`, choose `lab`, and label the run `checkout`. Enter the verified sensor signs, gains in `[Kp Ki Kd]` order, and approved throttle settings. Have the TA present at the power switch. Check that the motor corrects in the right direction and that MATLAB prints the saved CSV path. Stop and cut motor power if motion or telemetry becomes unsafe.
4. **Record three different gain sets.** Run `run_bench` separately for `trial1`, `trial2`, and `trial3`. Enter what changed and why when prompted. Start with the approved gains and change one gain at a time with the TA. Keep the starting angle and disturbance comparable. Each run automatically saves its samples and gains. Repeat the best setting if there’s time.
5. **Send the evidence.** After shutdown, run `plot_runs`. Check `hardware/logs/run_summary.csv` for three **complete, powered trials with distinct gains**, excluding the checkout. Note the disturbance time, what you saw, and why you changed each gain. Zip and send me `hardware/logs` with the CSVs, JSON settings, plots, summary, and notes. [Notes template](hardware/RUN_NOTES.md)

**Background.** We’re keeping a seesaw level using a propeller on one end. **Kp** reacts to how far the beam is from level, **Ki** builds a correction if it stays tilted, and **Kd** helps damp the swing.

| Simulation setting | Kp | Ki | Kd | What it was chosen for |
| --- | ---: | ---: | ---: | --- |
| Fast | 0.787 | 0.626 | 0.247 | Fastest response. Stayed within 1° after about 4 seconds in the clean run. |
| Low overshoot | 0.549 | 0.300 | 0.251 | Went least past the target in the linear test. |
| Balanced | 0.571 | 0.325 | 0.250 | Traded some speed for less overshoot. |

We tested each setting with a clean signal, a force disturbance, and sensor noise. All three reached a stop under the same force sequence. The lab uses **separate hardware gains** and measures swing, recovery, and how close the beam settles to level. [Simulation replay](media/01_simulation_replay.mp4)
