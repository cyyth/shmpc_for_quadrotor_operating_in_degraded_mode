function x_step = quadrotor_step(t, x, u, d, dt, theta, mode, method)
%QUADROTOR_STEP Compute the next state of a quadrotor using numerical integration.
%   x_step = QUADROTOR_STEP(t, x, u, d, dt, theta, mode, method) calculates the
%   next state of a quadrotor based on its current state x, input u, disturbance d,
%   time step dt, system parameters theta, and operation mode. The method
%   specifies the numerical integration technique to use:
%   - "forward-euler": First-order Euler method.
%   - "rk2": Second-order Runge-Kutta method.
%   - "rk4": Fourth-order Runge-Kutta method.
%
%   Inputs:
%       t      - Current time (scalar)
%       x      - Current state vector (Nx1)
%       u      - Control input vector (Mx1)
%       d      - Disturbance vector (Px1)
%       dt     - Time step (scalar)
%       theta  - System parameters (struct or vector)
%       mode   - Operation mode ("zxy", "quaternion", "zxy_simplified")
%       method - Integration method ("forward-euler", "rk2", "rk4")
%
%   Output:
%       x_step - State increment computed by the chosen integration method.
%
%   Example usage:
%       x_step = quadrotor_step(t, x, u, d, dt, theta, "zxy", "rk4");

switch lower(method)
    case "forward-euler"
        dx = quadrotor_dynamics(t+dt, x, u, d, theta, mode);
        x_step = dt.*dx;
    case "rk2"
        xmid = x + 0.5.*dt.*quadrotor_dynamics(t+0.5*dt, x, u, d, theta, mode);
        x_step = dt.*quadrotor_dynamics(t+dt, xmid, u, d, theta, mode);
    case "rk4"
        k1 = quadrotor_dynamics(t, x, u, d, theta, mode);
        k2 = quadrotor_dynamics(t+0.5*dt, x + 0.5.*dt.*k1, u, d, theta, mode);
        k3 = quadrotor_dynamics(t+0.5*dt, x + 0.5.*dt.*k2, u, d, theta, mode);
        k4 = quadrotor_dynamics(t+dt, x + dt.*k3, u, d, theta, mode);
        x_step = (dt/6).*(k1 + 2.*k2 + 2.*k3 + k4);
    otherwise 
        error(method+" integrating method does not exist!");
end

