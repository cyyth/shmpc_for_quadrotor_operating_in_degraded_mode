function [x_min, x_max, u_min, u_max] = tracking_bound(n, m, N, fmode)
    %% Bound
    % Add bounds to decision variables
    mtp = 0.75; % maximum tilt percent
    u_min = [0 0 0 0]' .* ones(m, N-1);
    u_max = [5 5 5 5]' .* ones(m, N-1);
    x_min = -inf .* ones(n, N-1);
    x_min(1:2,:) = -inf; % no limit on x, y
    % x_min(3,:) = xg; % ground limit
    x_min(4:5,:) = -mtp*pi/2; % limit on pitch and roll
    x_min(6:end,:) = -inf; % no limit on velocities and yaw'

    % Modelling 1 propeller borken according to the fault mode by limiting
    % the u_max at the index fmode
    if fmode ~= 0
        u_max(fmode,:) = 0;
    end
    
    x_max = inf .* ones(n, N-1);
    x_max(1:2,:) = inf; % no limit on x, y
    x_max(3,:) = inf;
    x_max(4:5,:) = mtp*pi/2; % limit on pitch and roll
    x_max(6:end,:) = inf; % no limit on velocities and yaw
end
