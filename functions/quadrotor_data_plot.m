function quadrotor_data_plot(tvec, X, U, subtitle_text)
    if size(X,1) == 12
        r_idx = [1 2 3]; rd_idx = [7 8 9];
        Theta_idx = [4 5 6]; Omega_idx = [10 11 12];
    elseif size(X, 1) == 13
        r_idx = [1 2 3]; rd_idx = [8 9 10];
        Theta_idx = [4 5 6 7]; Omega_idx = [11 12 13];
    end
    N = length(tvec);

    MK = "none"; MKu = "none";
    %% Linear Position/Velocity
    figure;
    subplot(2, 1, 1);
    plot(tvec, X(r_idx, :), "Marker", MK); grid on;
    title("Position"+subtitle_text, "Interpreter", "latex");
    legend({"$r_x$","$r_y$","$r_z$"}, "Interpreter", "latex");
    xlabel("Time [$s$]", "Interpreter","latex");
    ylabel("Position [$m$]", "Interpreter","latex");

    subplot(2, 1, 2);
    plot(tvec, X(rd_idx, :), "Marker", MK); grid on;
    title("Velocity"+subtitle_text, "Interpreter", "latex");
    legend({"$\dot{r}_x$","$\dot{r}_y$","$\dot{r}_z$"}, "Interpreter", "latex");
    xlabel("Time [$s$]", "Interpreter","latex");
    ylabel("Velocity [$ms^{-1}$]", "Interpreter","latex");

    %% Angular Position/Velocity
    figure;
    subplot(2, 1, 1);
    try
        plot(tvec, quat2zxy(X(Theta_idx, :)')', "Marker", MK); grid on;
    catch
        plot(tvec, X(Theta_idx, :), "Marker", MK); grid on;
    end
    title("Angular Position"+subtitle_text, "Interpreter", "latex");
    legend({"$\phi$","$\theta$","$\psi$"}, "Interpreter", "latex");
    xlabel("Time [$s$]", "Interpreter","latex");
    ylabel("Angular position [$rad$]", "Interpreter","latex");

    subplot(2, 1, 2);
    plot(tvec, X(Omega_idx, :), "Marker", MK); grid on;
    title("Angular Velocity"+subtitle_text, "Interpreter", "latex");
    legend({"$p$","$q$","$r$"}, "Interpreter", "latex");
    xlabel("Time [$s$]", "Interpreter","latex");
    ylabel("Angular Velocity [$rads^{-1}$]", "Interpreter","latex");
    
    %% Control Input
    figure;
    subplot(2, 1, 1);
    plot(tvec(1:N-1), U, "Marker", MKu); grid on;
    title("Thrust"+subtitle_text, "Interpreter", "latex");
    legend({"$F_1$","$F_2$","$F_3$","$F_4$"}, "Interpreter", "latex");
    xlabel("Time [$s$]", "Interpreter","latex");
    ylabel("Thrust [$N$]", "Interpreter","latex");

    subplot(2, 1, 2);
    plot(tvec(1:N-1), thrust2u(U, ones(12,1)), "Marker", MKu); grid on;
    title("$u_F$ and $u_M$"+subtitle_text, "Interpreter", "latex");
    legend({"$u_F$","$u_{M,x}$","$u_{M,y}$","$u_{M,z}$"}, "Interpreter", "latex");
    xlabel("Time [$s$]", "Interpreter","latex");
    ylabel("Force, Moment [$N$, $Nm$]", "Interpreter","latex");

end

