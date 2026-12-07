# PD simulation control

The default Runner uses the Tianji public PD damping formula:

```
Kd = 1.5 * (1 + damping_parameter) * torque_max / velocity_max_rad_s
```

The angular velocity limit is converted from degrees/s to radians/s before computing Kd. The result is in N m s/rad. This replaces the previous per-joint effective-inertia damping approximation. The reference is the SDK README's [PD feedforward mode](https://github.com/cynthia-you/TJ_FX_ROBOT_CONTRL_SDK/blob/a0f8c1134895a1b3ab2a5621bb93ae4ba0634990/README.md#L283).

The Runner first applies its existing position limits and command step limits. It sends these position targets unchanged. A separate copy passes through a first-order low-pass filter; finite differences of the filtered copy give the reference velocity. Both position and velocity targets are supplied to the PhysX force drive. The velocity estimator uses simulation time, not rendering or inference wall time.

The filter time constant defaults to one control interval (1/30 second), configured by `inputs:targetVelocityFilterSeconds` in the scene. This filter and its time constant are implementation choices, not documented vendor firmware behavior. The estimator starts at the current position target, and the Runner clears arm velocity targets when a rollout exits.

The old per-axis command delay and interpolation have been removed. `--arm-mode position` remains a compatibility alias using the same PD drive. It does not emulate an independent hardware position servo. Opening the USD directly uses static position references with zero target velocity; the Runner updates velocity references during policy execution.

Existing stiffness, gravity compensation, payload modeling, drive force limits and command step limits are retained. The scaling torque used in the Kd formula does not impose a new limit on the sum of PD and gravity-compensation torque. This is a simulation implementation of the public damping definition, not a complete reproduction of vendor firmware or motor electronics.

Run the numerical checks in a Python environment with NumPy:

```bash
python -m unittest discover -s tests -p test_pi05_pd.py -v
```
