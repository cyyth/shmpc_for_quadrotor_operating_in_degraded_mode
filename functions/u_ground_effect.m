function Fg = u_ground_effect(X, F, theta)
%GROUND_EFFECT Summary of this function goes here
%   Detailed explanation goes here
    % Unpack parameters from thetaffect
    
    % % Get current height from state vector x (assuming x(3) is height)
    z = X(3,:);
    % 
    d = 0.2; % prop diameter
    tol = 0.3; % m
    
    % z(find(z<tol)) = tol;

    % % Ensure we do not divide by zero or negative height values
    r = repmat((1 - (d / 4 ./ max(z,tol)).^2), [4,1]);
    Fg = F  ./ r;
end

