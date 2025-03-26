
To add everything into MATLAB path, run init.m, this also add CASADI to the path.
# For Shrinking Horizon MPC
1. Run SHMPC_init.m
2. Open ./models/safe_landing_SHMPC.slx
3. Run the Simulink model

# For Tracking MPC
1. Run MPC_init.m
2. Open ./models/safe_landing_MPC.slx
3. Run the Simulink model

# For PD Control
1. Run PD_init.m
2. Open ./models/quadrotor_PD_control.slx
3. Run the Simulink model

# Important Functions
- quadrotor_dynamics.m -> dynamics model of our quadrotor
- quadrotor_simulate.m -> simulate the quadrotor trajectory either with rk4, rk2, fe
- quadrotor_plot,_animate,data_plot.m -> plots, animates, shows the quadrotor trajectories
- thrust2u.m and u2thrust.m -> transforms between thrust and force/moment
- in ./functions/FHOCP are bounds and cost function for each operating mode
- dynamics_con.m -> generate the equality constraints for eforcing the dynamics, either works with rk4, rk2, fe, and collocation
- ./subsystems/MPC.m is the MATLAB system block code for implementing SH-MPC and MPC.
