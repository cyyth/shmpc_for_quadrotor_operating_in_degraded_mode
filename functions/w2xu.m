function [X, U, extras] = w2xu(w, N, n, o)
%W_TO_XU Summary of this function goes here
%   Detailed explanation goes here
Xvec = w(1:(N-1)*n);
Uvec = w((N-1)*n+1:length(w)-o);
X = reshape(Xvec, n, N-1);
U = reshape(Uvec, [], N-1);
extras = w(length(w)-o+1:end);
end

