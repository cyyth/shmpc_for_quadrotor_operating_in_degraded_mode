function [Xk, Uk, Tk, fval, flag] = FHOCP_step(Xkm1, Ukm1, Tkm1, N, cost_f, bound_f, dyn_f)
    %FHOCP_STEP Summary of this function goes here
    %   Detailed explanation goes here
    %% Setup
    opti = casadi.Opti();

    % find n and m
    n = size(Xkm1, 1);
    m = size(Ukm1, 1);
    
    % Declare the optimization variable
    u = opti.variable(m, N-1); %[1-N]
    x = opti.variable(n, N-1); %[2-N+1]

    % Additionally set up variables if T should also be optimized
    OPT_T = length(Tkm1) > 1;
    if OPT_T
        % This optimize also the time (useful for determining the trajectory duration)
        % if Tkm1 > 1 => Tkm1 = [T_min, T_guess, T_max]
        T_min = Tkm1(1);
        T_guess = Tkm1(2);
        T_max = Tkm1(3);
        T = opti.variable(1);
        opti.subject_to(T_min <= T <= T_max);
        opti.set_initial(T, T_guess);
    else
        % just a place holder for some function
        T = Tkm1;
    end
    
    %% Set the bound
    [x_min, x_max, u_min, u_max] = bound_f();
    opti.subject_to(u_min <= u <= u_max);
    opti.subject_to(x_min <= x <= x_max);
    

    %% Impose dynamics constraints
    tic;
    [~, ceq] = dyn_f(x,u,T);
    opti.subject_to(ceq == 0);
    toc
    %% Set the initial guess
    opti.set_initial(x, Xkm1);
    opti.set_initial(u, Ukm1);
    
    %% Setup the nlp
    opti.minimize(cost_f(x,u,T));
    
    % Options of the optimization problem
    prob_opts = struct;
    prob_opts.expand = true;
    prob_opts.ipopt.print_level = 0;    % Disable printing
    prob_opts.print_time = true;       % Do not print the timestamp

    % Options of the solver
    ip_opts = struct;
    ip_opts.print_level = 5;            % Disable printing
    ip_opts.max_iter = 300;             % Maximum iterations
    ip_opts.tol = 1e-8;
    % Set the solver
    opti.solver('ipopt', prob_opts, ip_opts)

    % Initialize the flag
    flag = 0;

    % Solve the optimization problem
    sol = opti.solve_limited(); % Use solve_limited to avoid errors being thrown

    %% Output
    % Check if the solution was successful
    stats = opti.stats();
    if stats.success
        % set the initial flag
        flag = 1;
        % Extract the optimal control action
        Uk = sol.value(u);
        Xk = sol.value(x);
        % check if optimal T is also needed
        if OPT_T
            Tk = sol.value(T);
        else
            Tk = T; % set it to zero
        end
        % evaluate the cost
        fval = cost_f(Xk,Uk,Tk);
    else
        warning("Infeasible problem");
        flag = 0;
        Uk = NaN;
        Xk = NaN;
        Tk = NaN;
        fval = NaN;
    end
end