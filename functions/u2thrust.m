function F = u2thrust(u, theta)
%U2THRUST Summary of this function goes here
%   Detailed explanation goes here
    gamma = theta(6)/theta(7); % kM/kF
    G = [1 1 1 1; 0 theta(5) 0 -theta(5) ; -theta(5) 0 theta(5) 0; gamma -gamma gamma -gamma];
    F = G\u;
end

