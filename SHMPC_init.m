clc; clear; close all;

% Set up all the path
init;

% Set whether the script should animate the trajectory or/and graph
animate = 1;
graph = 0;

% Load the quadrotor's parameters (theta)
load("./parameters/param_ASCTEC_HUMMINGBIRD.mat");

% compute n, m, and indices (not a structure bc codegen compat.)
[n, m, p_id, pd_id, Th_id, O_id] = idx_from_mode("zxy_simplified");

% Mission settings
method = "rk4"; % Integration method
mode = "zxy_simplified";
N = 50;
freq_min = 10; % Hz

% Initial condition
x0 = zeros(12, 1);
x0(p_id) = [0 0 2]'; % m
x0(Th_id) = [0 0 0]'; %rad
x0(pd_id) = [0 0 0]'; % m/s
x0(O_id) = [0 0 0]'; % rad/s

% Landing goal
xref = zeros(12,1);
xref(p_id) = [-1 -2 0]';% Try to land at x,y,z = (x,y,0)

% Extra parameters
% no model disturbance
dvec = repmat([0 0 0]', 1, N);
fmode = 1; % propeller no. 1 failed

% Weights
Q = diag([2 2 2 4 4 2])*N;
R = 1e-5;
% S = diag([0 0 0 0 0 1/theta(4)]);
V = 30;
ms_it = 1; % No. of multistarts
S = diag([10 800]);

% Setup the cost and the bound
cost_f = @(X,U,T)safe_landing_cost(X, U, T, x0, Q, R, S, V);
bound_f = @()safe_landing_bound(n, m, N, x0, xref, fmode);
dyn_f = @(X,U,T)dynamics_con(X,thrust2u(U,theta),T,x0,dvec,theta,mode,method);

% Generate random initial decision variable point
fvalopt = inf;
for i = 1:ms_it
    flag = 0;
    while flag ~= 1
        [X0,U0,T0] = rand_XU(x0, N, theta, mode);
        [Xki, Uki, Tki, fvali, flag] = FHOCP_step(0.*X0, U0, [1, T0, 1/freq_min*N], N, ...
            cost_f, bound_f, dyn_f);
    end
    disp("Multistart iter: "+i)

    if fvali < fvalopt
        fvalopt = fvali;
        Xk = Xki;
        Uk = Uki;
        Tk = Tki;
    end
end
disp("Trajectory optimized with f* = "+fvali);
disp("v_z(N) = "+Xk(9, end));
disp("psi(N) = "+Xk(end, end));

% Plot and/or animate the trajectory
Xopt = [x0 Xk];
tvec = linspace(0,Tk,N);
if animate
    quadrotor_animate(Xopt, theta, tvec, ...
        "Safe Landing (SHMPC)", [70, 20])
end
if graph
    quadrotor_data_plot(linspace(0,Tk,N), Xopt, Uk, ...
        ": Safe Landing (SHMPC)");
end

% Compute the sampling time
tau = Tk/(N-1);
disp("Optimal sampling time tau = "+tau);