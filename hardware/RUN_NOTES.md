# Bench notes
Goal: Record what changed between trials and how the real beam responded.

Save a copy of these notes inside `logs`. The CSV has samples, and the matching JSON has gains, limits, sensor signs, reason and completion status. Add the settings the rig cannot measure automatically.

- **Setup**: board and firmware, supply voltage and current limit, baseline and upper pulse, local conversion and how it was obtained.
- **Trial 1**: CSV basename, starting angle, disturbance time and size, peak swing, recovery time, final tilt.
- **Trial 2**: same observations, plus the changed gain and why.
- **Trial 3**: same observations, plus which setting worked best and why.
- **Compare to simulation**: what looked different and whether clipping, vibration, delay or sensor noise could explain it.

Keep partial runs and mark why they stopped. If measuring motor current separately, include its timestamps and units so it can be aligned with the CSV. The course Arduino sends IMU data, so the current column is NaN when no current measurement is available.
