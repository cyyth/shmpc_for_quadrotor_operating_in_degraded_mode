function quadrotor_plot(x, theta, title_text)
    % Input:
    % x: A Nx12 matrix, where each row is a 12-state vector at a time step
    %         [x, y, z, phi, theta, psi, xdot, ydot, zdot, p, q, r]
    % theta: the parameter vector of the quadrotor
    % title: the title of the plot
    % 
    
    x = x';
    r = x(:, 1:3);          % x, y, z positions
    if size(x,2) == 13
        % Extract quaternion from the state vector
        Theta = x(:, 4:7);
    else
        % Extract position and Euler angles
        Theta = x(:, 4:6);        % Roll angle
    end

    % Extract the arm length
    arm_length = theta(5);

    % Set up the figure
    hold on;
    grid on;
    axis equal;
    xlabel('X [m]');
    ylabel('Y [m]');
    zlabel('Z [m]');
    title(title_text);
    
    % Plot the trajectory of the quadcopter
    plot3(r(:,1), r(:,2), r(:,3), 'k--', 'LineWidth', 1.5);
    
    % Quadcopter parameters for visualization
    N = size(x, 1);
    
    % Draw the quadcopter orientation at each time step
    for k = [1:1:N N]
        % Get the current position and orientation
        rk = r(k, :);
        if length(Theta(k,:)) == 3
            Rk = eul2rotm([Theta(k, 3), Theta(k, 1), Theta(k, 2)], 'ZXY');  % ZXY Euler rotation
        else
            Rk = quat2rotm(Theta(k,:));
        end
        % Calculate the end points of the quadcopter arms
        armX_pos = Rk * [arm_length; 0; 0];   % +X direction
        armX_neg = Rk * [-arm_length; 0; 0];  % -X direction
        armY_pos = Rk * [0; arm_length; 0];   % +Y direction
        armY_neg = Rk * [0; -arm_length; 0];  % -Y direction
        
        % Plot the quadcopter body
         % +X direction arm in red
        plot3([rk(1), rk(1) + armX_pos(1)], ...
              [rk(2), rk(2) + armX_pos(2)], ...
              [rk(3), rk(3) + armX_pos(3)], 'r-', 'LineWidth', 2); 
        % Other arms in blue
        plot3([rk(1), rk(1) + armX_neg(1)], ...
              [rk(2), rk(2) + armX_neg(2)], ...
              [rk(3), rk(3) + armX_neg(3)], 'b-', 'LineWidth', 2); 
        plot3([rk(1), rk(1) + armY_pos(1)], ...
              [rk(2), rk(2) + armY_pos(2)], ...
              [rk(3), rk(3) + armY_pos(3)], 'b-', 'LineWidth', 2); 
        plot3([rk(1), rk(1) + armY_neg(1)], ...
              [rk(2), rk(2) + armY_neg(2)], ...
              [rk(3), rk(3) + armY_neg(3)], 'b-', 'LineWidth', 2); 
        
        % Plot current position
        plot3(rk(1), rk(2), rk(3), 'ko', 'MarkerSize', 4, 'MarkerFaceColor', 'k');
    end
    
    legend({'Trajectory', 'Orientation'});
    view([30, 12])
    hold off;
end