function [c, ceq] = dyn_int_con(X, U, T, x0, dvec, theta, mode, method)
%DYN_INT_CON Dynamic integral constraints for the quadrotor system.
%   [c, ceq] = DYN_INT_CON(X, U, T, x0, dvec, theta, mode, method) computes the
%   dynamic integral constraints for a trajectory optimization problem of a quadrotor.
%   The function calculates the difference between the actual and predicted state transitions
%   over the time steps, ensuring the states follow the system dynamics.
%
%   Inputs:
%       X      - State trajectory matrix (n x N) where n is the state dimension and N is the number of time steps.
%       U      - Control input matrix (m x N-1) where m is the number of control inputs.
%       T      - Total time for the trajectory.
%       x0     - Initial state vector (n x 1).
%       dvec   - Disturbance vector matrix (p x N-1).
%       theta  - System parameters (struct or vector).
%       mode   - Operation mode ("zxy", "quaternion", "zxy_simplified").
%       method - Integration method ("forward-euler", "rk2", "rk4").
%
%   Outputs:
%       c      - Inequality constraints (empty array for this function).
%       ceq    - Equality constraints (n x (N-1)) enforcing the system dynamics.
%
%   Example usage:
%       [c, ceq] = dyn_int_con(X, U, T, x0, dvec, theta, "zxy", "rk4");

    n = length(x0);
    N = size(X,2)+1;
    
    if class(X) == "casadi.MX"
        ceq = casadi.MX(n, N-1);
        c = casadi.MX();
    else
        ceq = zeros(n, N-1);
        c = [];
    end

    dt = T/(N-1);
    
    % difference
    X = [x0 X];
    diffX = X(:,2:end)-X(:,1:end-1); % (this also handle initial constraint)
    x_step = quadrotor_step(0, X(:,1:N-1), U(:,1:N-1), dvec(:,1:N-1), dt, theta, mode, method);
    ceq = x_step-diffX;
    
    if class(X) ~= "casadi.MX"
        ceq = reshape(ceq, [], 1);
    end
end

