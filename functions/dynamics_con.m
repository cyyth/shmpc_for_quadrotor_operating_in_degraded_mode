function [c, ceq] = dynamics_con(X, U, T, x0, dvec, theta, mode, method)
%DYNAMICS_CON Dynamic constraints for quadrotor trajectory optimization.
%   [c, ceq] = DYNAMICS_CON(X, U, T, x0, dvec, theta, mode, method) computes dynamic
%   constraints for a quadrotor trajectory. If the method is "collocation", it uses direct
%   collocation to compute the constraints. Otherwise, it calls dyn_int_con for other methods
%   (e.g., "forward-euler", "rk2", "rk4").
%
%   Inputs:
%       X      - State trajectory (n x N).
%       U      - Control inputs (m x N-1).
%       T      - Total time.
%       x0     - Initial state (n x 1).
%       dvec   - Disturbances (p x N-1).
%       theta  - System parameters.
%       mode   - Operation mode ("zxy", "quaternion", "zxy_simplified").
%       method - Integration method ("collocation", "forward-euler", "rk2", "rk4").
%
%   Outputs:
%       c      - Inequality constraints (empty).
%       ceq    - Equality constraints (n x (N-1)).
%
%   Example usage:
%       [c, ceq] = dynamics_con(X, U, T, x0, dvec, theta, "zxy", "collocation");

    switch lower(method)
        case "collocation"
            [c, ceq, ~] = dircolcon(X, U, T, @(t,x,u)quadrotor_dynamics(t,x,u,dvec(:,1),theta,mode), x0);
        otherwise
            [c, ceq] = dyn_int_con(X, U, T, x0, dvec, theta, mode, method);
    end
end