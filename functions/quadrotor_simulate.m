function X = quadrotor_simulate(tvec, x0, uvec, dvec, theta, mode, method)
%SIMULATE Summary of this function goes here
%   Detailed explanation goes here

    dt = tvec(2)-tvec(1);
    N = length(tvec);
    
    [n, m] = idx_from_mode(mode);
    
    X = zeros(n, N);
    X(:, 1) = x0;
    
    for k = 1:N-1
        x_step = quadrotor_step(tvec(k), X(:,k), uvec(:,k), dvec(:,k), dt, theta, mode, method);
        X(:,k+1) = X(:,k) + x_step;
    end
end