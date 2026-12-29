Overview:
A custom C++ GazeboSimSystemInterface based 'pmsm_hardware_interface' plugin is built that models behaviour of a PMSM motor with:
-Inverter speed saturation (max_wheel_vel)
-Minimum duty-cycle deadband (deadband_vel)
-First-order lag (tau_pmsm)
-Quadrature encoder tick quantization (4*encoder_ppr) feeding closed loop odometry in diff_drive_controller

Plots:
The 'plots' folder has plots of few runs:

1. cmd_vs_actual_vel.png: Shows the commanded linear vehicle speed in orange (/linear/x is set to 0.5 m/s i.e. 10 rad/s @ 0.05m wheel radius). The drooping line is PlotJuggler interpolation and actual command was sent only once at beginning. The wheel velocities (/velocity) show that:
a. there is a lag at start and stop due to the modeled first-order filter.
b. ripple due to quantization of encoder.
c. steady-state tracking of velocity around 9.8-10 rad/s which hovers around commanded velocity of 10 rad/s.

Many such similar behaviours can be added for the motor to match real world characteristics.

