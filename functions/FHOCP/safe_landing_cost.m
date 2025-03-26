function [J] = safe_landing_cost(X, U, T, x0, Q, R, S, V)
    J = 0;
    X = [x0 X];
    N = size(X, 2);
    dt = T/N;
    %% Cost function
    % Running cost on acceleration
    diffX = (X(7:end,2:end)-X(7:end,1:end-1));
    J = J + sum(diag(diffX'*Q*diffX))/N; % this is faster

    % Running cost on hovering
    VV = (V.*diag([0 0 0 1 1 0 zeros(1, 6)]));
    J = J + sum(diag(X'*VV*X))/N;

    % Control action cost
    % sumU = sum(U, 1);
    % J = J + R*(sumU*sumU');

    % Terminal cost
    tc = 3;
    for i = 1:tc
        % J = J+X(7:end,end-i+1)'*S*X(7:end,end-i+1); % minimize last couple of terminal cost
        J = J+X([9 12],end-i+1)'*S*X([9 12],end-i+1)/tc; % minimize last couple of terminal cost
    end
end
