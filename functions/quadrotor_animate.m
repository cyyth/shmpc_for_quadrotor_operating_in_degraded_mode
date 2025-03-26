function quadrotor_animate(x, theta, tvec, title_text, plot_view)
    % Input:
    % x: A Nx12 matrix, where each row is a 12-state vector at a time step
    %         [x, y, z, phi, theta, psi, xdot, ydot, zdot, p, q, r]
    % theta: the parameter vector of the quadrotor
    % tvec: A 1xN time vector with timestamps for each state
    % title_text: the title of the plot
    
    % Transpose the state matrix for convenience
    x = x';
    r = x(:, 1:3);  % x, y, z positions

    % Extract the orientation (quaternion or Euler angles)
    if size(x,2) == 13
        % Quaternion representation
        Theta = x(:, 4:7);
    else
        % Euler angles (roll, pitch, yaw)
        Theta = x(:, 4:6);
    end

    % Extract quadcopter arm length
    arm_length = theta(5);

    % Set up the figure
    figure;
    hold on;
    grid on;
    axis equal;
    xlabel('X [m]');
    ylabel('Y [m]');
    zlabel('Z [m]');
    tt = title(title_text+" t = "+tvec(1)+" s");
    view(plot_view);

    % Set axis limits based on trajectory
    buffer = 0.5; % Buffer around trajectory
    xlim([min(r(:,1)) - buffer, max(r(:,1)) + buffer]);
    ylim([min(r(:,2)) - buffer, max(r(:,2)) + buffer]);
    zlim([min(r(:,3)) - buffer, max(r(:,3)) + buffer]);

    % Plot the full trajectory
    plot3(r(:,1), r(:,2), r(:,3), 'k--', 'LineWidth', 1.5);

    % Initialize handles for the quadcopter parts
    armX_handle = plot3(nan, nan, nan, 'r-', 'LineWidth', 2); % +X direction
    armY_handle = plot3(nan, nan, nan, 'b-', 'LineWidth', 2); % +Y direction
    quad_handle = plot3(nan, nan, nan, 'ko', 'MarkerSize', 4, 'MarkerFaceColor', 'k'); % Position marker

    % Animation loop
    N = size(x, 1);
    for k = 1:N
        % Get the current position and orientation
        rk = r(k, :);
        if length(Theta(k,:)) == 3
            Rk = eul2rotm([Theta(k, 3), Theta(k, 1), Theta(k, 2)], 'ZXY');  % ZXY Euler rotation
        else
            Rk = quat2rotm(Theta(k,:));
        end

        % Calculate the end points of the quadcopter arms
        armX_pos = Rk * [arm_length; 0; 0];   % +X direction
        armX_neg = Rk * [-arm_length; 0; 0]; % -X direction
        armY_pos = Rk * [0; arm_length; 0];   % +Y direction
        armY_neg = Rk * [0; -arm_length; 0]; % -Y direction

        % Update the arm positions
        set(armX_handle, 'XData', [rk(1), rk(1) + armX_pos(1), rk(1) + armX_neg(1)], ...
                         'YData', [rk(2), rk(2) + armX_pos(2), rk(2) + armX_neg(2)], ...
                         'ZData', [rk(3), rk(3) + armX_pos(3), rk(3) + armX_neg(3)]);
        set(armY_handle, 'XData', [rk(1), rk(1) + armY_pos(1), rk(1) + armY_neg(1)], ...
                         'YData', [rk(2), rk(2) + armY_pos(2), rk(2) + armY_neg(2)], ...
                         'ZData', [rk(3), rk(3) + armY_pos(3), rk(3) + armY_neg(3)]);

        % Update the current position marker
        set(quad_handle, 'XData', rk(1), 'YData', rk(2), 'ZData', rk(3));
        
        set(tt, String=title_text+" t = "+tvec(k)+" s");

        % Pause for real-time simulation based on the time vector
        if k < N
            pause(tvec(k+1) - tvec(k)); % Wait for the time difference
        end

        % Update the figure
        drawnow;
    end

    hold off;
end
