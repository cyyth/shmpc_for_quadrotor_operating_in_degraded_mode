function omega = u2omega(u, theta)
%THRUST2U Summary of this function goes here
%   Detailed explanation goes here
    %{
    G = [1 1 1 1;
        0 -theta(5) 0 theta(5);
        -theta(5) 0 theta(5) 0;
        -theta(6)/theta(7) theta(6)/theta(7) -theta(6)/theta(7) theta(6)/theta(7)];

    F = G\u;

    omega1 = sqrt(F(1)/theta(7));
    omega2 = sqrt(F(2)/theta(7));
    omega3 = sqrt(F(3)/theta(7));
    omega4 = sqrt(F(4)/theta(7));
    %}


    omega1 = sqrt(u(1)/theta(7));
    omega2 = sqrt(u(2)/theta(7));
    omega3 = sqrt(u(2)/theta(7));
    omega4 = sqrt(u(2)/theta(7));

    omega1 = sqrt(max(u(1)/theta(7), 0));
    omega2 = sqrt(max(u(2)/theta(7), 0));
    omega3 = sqrt(max(u(3)/theta(7), 0));
    omega4 = sqrt(max(u(4)/theta(7), 0));

    omega = [omega1;omega2;omega3;omega4];
    
end

