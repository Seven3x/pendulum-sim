function demo_cart_pendulum_local_sim()
% demo_cart_pendulum_local_sim
% 不依赖 Simulink，直接用 ode45 在 MATLAB 里跑一个最小闭环示例。
% 控制律先用截图里的 LQR：a = -K*[e_x; x_dot; phi; phi_dot]

    model = cart_pendulum_physical_model('useControlPkg', false);
    A = model.acc_input.A;
    B = model.acc_input.B;
    K = model.lqr.K(:).';

    x_ref = 0.02;
    a_sat = 2.0;

    x0 = [0; 0; deg2rad(10); 0];
    tspan = [0 10];

    [t, x] = ode45(@(t,x) closed_loop_rhs(t, x, A, B, K, x_ref, a_sat), tspan, x0);

    a = zeros(size(t));
    for i = 1:numel(t)
        ex = x_ref - x(i,1);
        z = [ex; -x(i,2); -x(i,3); -x(i,4)];
        a(i) = sat(K * z, a_sat);
    end
    theta_abs = pi + x(:,3);

    figure('Name','cart pendulum local sim');
    subplot(3,1,1); plot(t, x(:,1), 'LineWidth', 1.2); grid on; ylabel('x (m)');
    subplot(3,1,2); plot(t, theta_abs, 'LineWidth', 1.2); grid on; ylabel('\theta_{abs} (rad)');
    subplot(3,1,3); plot(t, a, 'LineWidth', 1.2); grid on; ylabel('a_{cmd}'); xlabel('t (s)');
end

function dx = closed_loop_rhs(~, x, A, B, K, x_ref, a_sat)
    ex = x_ref - x(1);
    z = [ex; -x(2); -x(3); -x(4)];
    a = sat(K * z, a_sat);
    dx = A * x + B * a;
end

function y = sat(u, lim)
    y = min(max(u, -lim), lim);
end
