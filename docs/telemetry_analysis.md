# Offline joint telemetry analysis

This standalone Python 3 tool summarizes measured position feedback from a JSON
trace. It runs without ROS, Gazebo, hardware, a GUI or third-party Python
packages, including on low-powered machines. It can be reused for other
rotary-joint simulations that export the same small schema.

From the checkout root:

```bash
python3 scripts/analyze_joint_trace.py docs/media/stm32-joint-feedback.json
python3 scripts/analyze_joint_trace.py docs/media/stm32-joint-feedback.json --format json
python3 -m unittest discover -s tests -p 'test_joint_trace.py' -v
```

The committed data comes from the virtual STM32 integration run
[46489065781](https://github.com/nlmehmet/ros2-robot-arm/actions/runs/46489065781).
It has 60 samples covering 2.95 seconds at a mean sample rate of 20 Hz.
Joint 6 spans 0.249754 rad (about 14.31 degrees). These are properties of
that captured trace, not a new simulation run.

## Input contract

Save an object in UTF-8 JSON. The following is a **synthetic schema example**
(not evidence of robot behavior):

```json
{
  "columns": ["time_s", "shoulder_rad", "wrist_rad"],
  "samples": [[0.0, 0.0, 0.0], [0.1, 0.02, -0.01], [0.3, 0.01, -0.02]]
}
```

- Name the first column `time_s` (time in seconds). Follow it with one or
  more uniquely named rotary joint columns ending in `_rad`.
- The part before `_rad` must start with an ASCII letter or underscore.
  Each subsequent character must be an ASCII letter, a digit (`0`–`9`)
  or an underscore. For example, use `wrist_2_rad` in place of `wrist-2_rad`.
- At least two rows of finite numeric values are required. Timestamps must
  be nonnegative and strictly increasing. Booleans and numeric strings are
  rejected; missing, duplicate or out-of-order samples are not silently repaired.
- Optional metadata such as the capture source, commit and CI run may be
  included; preserve it when sharing traces. Analysis does not authenticate it.

## Interpret the metrics

- **Range**: maximum minus minimum measured angle.
- **Net change**: final minus initial angle.
- **Sampled travel**: sum of absolute changes between successive samples.
- **Maximum sampled speed**: largest absolute finite-difference slope
  between successive observations, not instantaneous velocity.
- **Mean sample rate**: interval count divided by elapsed time. Median and
  maximum interval help identify irregular sampling.

A reversal may yield small net change and substantial sampled travel. Sampling
may miss motion between observations. The script does not unwrap angles,
interpolate gaps, infer command tracking error, assess physical hardware,
or certify safety. Use unwrapped rotary positions when that interpretation
is required. Prismatic joint data in meters is outside this schema.

## Learning exercise

Run the bundled trace, then change the synthetic example to include a
reversal and a stationary joint. Predict the range, net change and sampled
travel before running the analyzer. Compare your result with the unit tests.

For a new measured capture use the existing virtual STM32 regression and its
`ROBOT_ARM_CAPTURE_TRACE=1` output as described in
[simulation telemetry demonstration](simulation_demo.md). Save only the JSON
object after the `DEMO_TRACE_JSON` marker from a successful test and retain
capture conditions. Do not pass a whole log or invent missing data.

Report reproducibility issues and new use cases via
[GitHub issues](https://github.com/nlmehmet/ros2-robot-arm/issues).
