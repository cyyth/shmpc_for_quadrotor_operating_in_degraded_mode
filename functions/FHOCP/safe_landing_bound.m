function [x_min, x_max, u_min, u_max] = safe_landing_bound(n, m, N, x0, xref, fmode)
    %% Bound
    % Add bounds to decision variables
    mtp = 0.75; % maximum tilt percent
    u_min = [0 0 0 0]' .* ones(m, N-1);
    u_max = [5 5 5 5]' .* ones(m, N-1); % one propeller broken
    x_min = -inf .* ones(n, N-1);
    x_min(1:2,:) = -inf; % no limit on x, y
    x_min(3,:) = xref(3); % ground limit
    x_min(4:5,:) = -mtp*pi/2; % limit on pitch and roll
    x_min(6:end,:) = -inf; % no limit on velocities and yaw'

    % Modelling 1 propeller borken according to the fault mode by limiting
    % the u_max at the index fmode
    if fmode ~= 0
        u_max(fmode,:) = 0;
    end
    
    x_max = inf .* ones(n, N-1);
    x_max(1:2,:) = inf; % no limit on x, y
    x_max(3,:) = 1.3*x0(3); % prohibit going up again
    x_max(3,:) = inf;
    x_max(4:5,:) = mtp*pi/2; % limit on pitch and roll
    x_max(6:end,:) = inf; % no limit on velocities and yaw
    
    % Allowable terminal constraints' error
    allow_land = 0.5;% m
    eps_r = [allow_land/2 allow_land/2 1e-2]'; % for x, y, z
    eps_Th = [0.2 0.2 inf]'; % For phi, theta ~+-5 deg
    eps_dr = [0.05 0.05 1]'; % for vx, vy, vz
    eps_O = [0.2 0.2 inf]'; % for p, q, r
    allow_error = [eps_r; eps_Th; eps_dr; eps_O];

    % pad xref with 0 the only important part is x,y,z
    x_min(:, end) = [xref ; zeros(n-length(xref),1)]-allow_error;
    x_max(:, end) = [xref ; zeros(n-length(xref),1)]+allow_error;
end
