function [J] = tracking_cost(X, U, T, x0, Xref, Q, R, V)
    J = 0;
    X = [x0 X];
    N = size(X, 2);
    dt = T/N;
    %% Cost function
    % Running cost on acceleration
    Xerr = (Xref-X);
    J = J + sum(diag(Xerr'*Q*Xerr))/N; % this is faster

    % Running cost on hovering
    VV = (V.*diag([0 0 0 1 1 0 zeros(1, 6)]));
    J = J + sum(diag(X'*VV*X))/N;

    % Control action cost
    sumU = sum(U, 1);
    J = J + R/N*(sumU*sumU');
end
