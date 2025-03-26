function w = xu2w(X, U, extras)
%XU2W Summary of this function goes here
%   Detailed explanation goes here

w = [reshape(X, [], 1) ; reshape(U, [], 1) ; extras];
end

