function [X,U,T] = rand_XU(x0, N, theta, mode)
%RAND_XU Summary of this function goes here
%   Detailed explanation goes here
[n,m] = idx_from_mode(mode);
X = NaN;
x_max = 100;
if N < 12
    U = zeros(m,N-1);
    X = zeros(n, N-1);
    T = 2+rand;
end
while sum(isinf(X) | isnan(X), 'all') > 0 || abs(max(X,[],'all')) > x_max
    U = [0.1 0.1 0.1 0.1]'.*rand(m, N-1);
    % x0vec = rand(n,N);
    T = 2+rand;
    X = quadrotor_simulate(linspace(0,T,N), x0, U, zeros(3,N), theta, mode, "rk4");
    X = X(:,2:end);
end
end

