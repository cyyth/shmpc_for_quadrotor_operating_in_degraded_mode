function [c, ceq, coeff] = dircolcon(X, U, T, func, x0)
    %#codegen
    % [X, U, T] = w2xu(w, N, n, m, o);
    m = size(U,1); n = length(x0);
    X = [x0 X];
    U = [U zeros(m,1)];
    N = length(X);

    h = T/(N-1); % dt

    % tvec_k = linspace(0, T, N);
    % tvec_kp1 = linspace(h/2, T-h/2, N-1);
    
%     if length(ovr_write_first) == 4
%         x(:,1) = ovr_write_first;
%     end
    
    % Compute all the derivatives
    F_k = zeros(size(X));
    for i = 1:N
        F_k(:,i) = func(h*(i-1), X(:,i), U(:,i));
    end
    
    X_k = X(:, 1:N-1)';
    X_kp1 = X(:, 2:N)';
    V_k = F_k(:, 1:N-1)';
    V_kp1 = F_k(:, 2:N)';
    
    %find polynomial coefficients
    c0 = X_k;
    c1 = V_k;
    c23 = kron([3/(h^2) -1/h ; -2/(h^3) 1/(h^2)], eye(N-1))*[X_kp1-X_k-V_k*h ; V_kp1-V_k];
    c2 = c23(1:N-1,:);
    c3 = c23(N:end,:);
    
    % Cubic spline coefficient in pages for later
    coeff = cat(3, c0, c1, c2, c3);
    
    % X based from cubic spline
    X_ck = (c0 + c1*(.5*h) + c2*(.5*h)^2 + c3*(.5*h)^3)';
    % figure;
    % plot(tvec_k,X(6,:)','-o');
    % hold on;
    % plot(tvec_kp1,X_ck(6,:)', '-o');

    % U based from linear-piecewise eq.
    U_k = U(:, 1:N-1);
    U_kp1 = U(:, 2:N);
    U_ck = .5.*(U_k+U_kp1);

    % Matching the spline
    V_ck_s = zeros(n, N-1);
    for i = 1:N-1
        V_ck_s(:,i) = func(h*(i-1)+h/2, X_ck(:,i), U_ck(:,i));
    end


    %evaluate with polynomial
    V_ck_p = (c1 + 2*c2*(.5*h) + 3*c3*(.5*h)^2)';
    % V_ck_s
    % V_ck_p-V_ck_s

    % constraints
    c = [];
    ceq = reshape(V_ck_p-V_ck_s, [], 1);
    % ceq = []
    % c = []
    % coeff = [];
end

