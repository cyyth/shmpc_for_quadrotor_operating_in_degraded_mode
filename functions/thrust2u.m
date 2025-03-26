function u = thrust2u(F, theta)
%THRUST2U Summary of this function goes here
%   Detailed explanation goes here
    gamma = theta(6)/theta(7); % kM/kF
    uF = sum(F, 1);
    uM = [0 theta(5) 0 -theta(5) ; -theta(5) 0 theta(5) 0; gamma -gamma gamma -gamma]*F;
    u = [uF ; uM]; % (Sum of) force, and moment vector (4x1) 
end

