    # AUV 6-DOF Control & Thruster Allocation Pipeline

    Flowchart converting guidance setpoints and filtered odometry into thruster PWM commands through error
    computation, 6-DOF PD control, thruster allocation, and signal conditioning.

    > **Diagram exceeds terminal width (193 > 117 cols)**
    > Displayed as code block. Widen terminal to view inline.

    ```mermaid
    flowchart TD
        setpoint(["/guidance/setpoint"])
        odom(["/odometry/filtered"])
        error_comp["1. Error Computation (Target - Measured)"]
        pd_ctrl["2. 6-DOF PD Controller"]
        wrench["wrench = [Fx, Fy, Fz, Mx, My, Mz]"]
        allocation["3. Thruster Allocation (pinv(B) @ wrench)"]
        thrusters["[T1, T2, ..., TN]"]
        conditioning["4. Saturation + Conditioning (Trim, Deadband, Limits, Ramp)"]
        pwm(["PWM µs"])

        setpoint --> error_comp
        odom --> error_comp
        error_comp --> pd_ctrl
        pd_ctrl --> wrench
        wrench --> allocation
        allocation --> thrusters
        thrusters --> conditioning
        conditioning --> pwm
