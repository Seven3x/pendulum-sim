function demo_cart_pendulum_fuzzy_compare()
% demo_cart_pendulum_fuzzy_compare
% 不依赖 Simulink，对比截图 LQR 与双环 fuzzy 的闭环响应。

    model = cart_pendulum_physical_model('useControlPkg', false);
    A = model.acc_input.A;
    B = model.acc_input.B;
    K = model.lqr.K(:).';

    x_ref = 0.02;
    a_sat = 2.0;
    x0 = [0; 0; deg2rad(4); 0];
    tspan = [0 10];

    [t_lqr, x_lqr] = ode45(@(t, x) rhs_lqr(t, x, A, B, K, x_ref, a_sat), tspan, x0);
    [t_fz, x_fz] = ode45(@(t, x) rhs_fuzzy(t, x, A, B, x_ref, a_sat), tspan, x0);

    a_lqr = zeros(size(t_lqr));
    for k = 1:numel(t_lqr)
        ex = x_ref - x_lqr(k, 1);
        a_lqr(k) = lqr_accel(ex, x_lqr(k, 2), x_lqr(k, 3), x_lqr(k, 4), K, a_sat);
    end

    a_fz = zeros(size(t_fz));
    theta_ref_fz = zeros(size(t_fz));
    for k = 1:numel(t_fz)
        ex = x_ref - x_fz(k, 1);
        [a_fz(k), dbg] = cart_pendulum_fuzzy_controller(ex, -x_fz(k, 2), -x_fz(k, 3), -x_fz(k, 4), a_sat);
        theta_ref_fz(k) = dbg.theta_ref;
    end

    figure('Name', 'LQR vs Fuzzy');
    subplot(4,1,1);
    plot(t_lqr, x_lqr(:,1), 'LineWidth', 1.2); hold on;
    plot(t_fz, x_fz(:,1), '--', 'LineWidth', 1.2); grid on;
    ylabel('x (m)'); legend('LQR', 'Fuzzy');

    subplot(4,1,2);
    plot(t_lqr, rad2deg(x_lqr(:,3)), 'LineWidth', 1.2); hold on;
    plot(t_fz, rad2deg(x_fz(:,3)), '--', 'LineWidth', 1.2); grid on;
    ylabel('\theta small (deg)');

    subplot(4,1,3);
    plot(t_lqr, a_lqr, 'LineWidth', 1.2); hold on;
    plot(t_fz, a_fz, '--', 'LineWidth', 1.2); grid on;
    ylabel('a_{cmd}');

    subplot(4,1,4);
    plot(t_fz, rad2deg(theta_ref_fz), 'LineWidth', 1.2); grid on;
    ylabel('\theta_{ref} (deg)');
    xlabel('t (s)');
end

function dx = rhs_lqr(~, x, A, B, K, x_ref, a_sat)
    ex = x_ref - x(1);
    a = lqr_accel(ex, x(2), x(3), x(4), K, a_sat);
    dx = A * x + B * a;
end

function dx = rhs_fuzzy(~, x, A, B, x_ref, a_sat)
    ex = x_ref - x(1);
    a = cart_pendulum_fuzzy_controller(ex, -x(2), -x(3), -x(4), a_sat);
    dx = A * x + B * a;
end

function a = lqr_accel(ex, xdot, theta_small, thetadot, K, a_sat)
    z = [ex; -xdot; -theta_small; -thetadot];
    a = sat(K * z, a_sat);
end

function y = sat(u, lim)
    y = min(max(u, -lim), lim);
end
