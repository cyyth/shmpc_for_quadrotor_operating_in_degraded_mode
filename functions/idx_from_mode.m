function [n,m, r_idx, rd_idx, Theta_idx, Omega_idx] = idx_from_mode(mode)
%IDX_FROM_MODE Summary of this function goes here
%   Detailed explanation goes here
lmode = lower(mode);
if lmode == "zxy_simplified" || lmode == "zxy"
    n = 12;
    r_idx = [1 2 3]; rd_idx = [7 8 9];
    Theta_idx = [4 5 6]; Omega_idx = [10 11 12];
elseif lmode == "quaternion"
    n = 13;
    r_idx = [1 2 3]; rd_idx = [8 9 10];
    Theta_idx = [4 5 6 7]; Omega_idx = [11 12 13];
end
m = 4;
end

