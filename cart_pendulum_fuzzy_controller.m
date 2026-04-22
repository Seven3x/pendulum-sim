function [a_cmd, debug] = cart_pendulum_fuzzy_controller(e_x, de_x, e_theta_eq, de_theta_eq, a_sat)
% cart_pendulum_fuzzy_controller
% 双环模糊控制器：
% 1) 外环根据位置误差生成小角度参考 theta_ref
% 2) 内环根据摆角误差生成加速度命令 a_cmd
%
% 输入约定与当前 Simulink 框架保持一致：
%   e_x        = x_ref - x
%   de_x       = -x_dot
%   e_theta_eq = -theta_small
%   de_theta_eq= -theta_dot
%
% 注意：
%   theta_small 是相对直立平衡点的小角度偏差，因此真实内环误差为：
%   e_theta_inner = theta_ref - theta_small = theta_ref + e_theta_eq

    if nargin < 5 || isempty(a_sat)
        a_sat = 2.0;
    end

    p = default_params(a_sat);

    % 外环：以很保守的方式重新接回。
    % 目标不是立刻做强位置跟踪，而是在不破坏稳摆的前提下缓慢回位。
    ex_n = sat(e_x / p.x_err_scale, 1.0);
    dex_n = sat(de_x / p.x_rate_scale, 1.0);
    theta_ref_unit = fuzzy_pd_core(ex_n, dex_n, p.outer_rule_table, p.output_singletons);
    % 外环极性单独控制。当前数据表明位置环方向与回位目标相反，
    % 因此这里对参考倾角做一次极性翻转。
    theta_ref = p.theta_ref_polarity * p.theta_ref_max * theta_ref_unit;
    if abs(e_x) < p.x_deadzone && abs(de_x) < p.x_rate_deadzone
        theta_ref = 0.0;
    end

    % 内环：摆角误差 -> 加速度命令
    e_theta_inner = theta_ref + e_theta_eq;
    etheta_n = sat(e_theta_inner / p.theta_err_scale, 1.0);
    detheta_n = sat(de_theta_eq / p.theta_rate_scale, 1.0);
    a_unit = fuzzy_pd_core(etheta_n, detheta_n, p.inner_rule_table, p.output_singletons);
    a_cmd = sat(p.accel_polarity * p.accel_gain * a_unit, a_sat);

    if nargout > 1
        debug = struct( ...
            'theta_ref', theta_ref, ...
            'e_theta_inner', e_theta_inner, ...
            'ex_n', ex_n, ...
            'dex_n', dex_n, ...
            'etheta_n', etheta_n, ...
            'detheta_n', detheta_n, ...
            'a_unit', a_unit);
    end
end

function p = default_params(a_sat)
    % 当前仓库里，这组外环参数是已验证的更优基线：
    % 能维持稳摆，同时 10 s 内的位置回归明显好于更激进的版本。
    p.x_err_scale = 0.30;
    p.x_rate_scale = 1.00;
    p.x_deadzone = 0.003;
    p.x_rate_deadzone = 0.03;
    p.theta_err_scale = deg2rad(4.0);
    p.theta_rate_scale = deg2rad(35.0);

    % 位置环只允许给一个很小的参考摆角，避免重新把系统推入失稳。
    p.theta_ref_max = deg2rad(1.20);
    p.theta_ref_polarity = -1.0;
    p.accel_gain = a_sat;
    p.accel_polarity = 1.0;

    % 7 个语言变量：NB NM NS Z PS PM PB
    p.output_singletons = [-1.0 -0.66 -0.33 0 0.33 0.66 1.0];

    % 行: error, 列: derror
    % 外环偏保守，只生成有限的倾角参考。
    p.outer_rule_table = [...
        -1.00 -1.00 -0.66 -0.66 -0.33  0.00  0.00;
        -1.00 -0.66 -0.66 -0.33 -0.33  0.00  0.33;
        -0.66 -0.66 -0.33 -0.33  0.00  0.33  0.66;
        -0.66 -0.33 -0.33  0.00  0.33  0.33  0.66;
        -0.66 -0.33  0.00  0.33  0.33  0.66  0.66;
        -0.33  0.00  0.33  0.33  0.66  0.66  1.00;
         0.00  0.00  0.33  0.66  0.66  1.00  1.00];

    % 内环更激进，优先把摆角拉回直立点。
    p.inner_rule_table = [...
        -1.00 -1.00 -1.00 -0.66 -0.33  0.00  0.00;
        -1.00 -1.00 -0.66 -0.66 -0.33  0.00  0.33;
        -1.00 -0.66 -0.66 -0.33  0.00  0.33  0.66;
        -0.66 -0.66 -0.33  0.00  0.33  0.66  0.66;
        -0.66 -0.33  0.00  0.33  0.66  0.66  1.00;
        -0.33  0.00  0.33  0.66  0.66  1.00  1.00;
         0.00  0.00  0.33  0.66  1.00  1.00  1.00];
end

function y = fuzzy_pd_core(e_n, de_n, rule_table, output_singletons)
    mu_e = seven_memberships(e_n);
    mu_de = seven_memberships(de_n);

    w_sum = 0.0;
    wy_sum = 0.0;
    for i = 1:7
        for j = 1:7
            w = mu_e(i) * mu_de(j);
            if w <= 0
                continue;
            end
            y_ij = rule_table(i, j);
            w_sum = w_sum + w;
            wy_sum = wy_sum + w * y_ij;
        end
    end

    if w_sum < 1e-12
        y = 0.0;
    else
        y = wy_sum / w_sum;
    end

    % 再投影一次，避免数值偏出定义域。
    y = sat(y, max(abs(output_singletons)));
end

function mu = seven_memberships(x)
    centers = [-1.0 -0.66 -0.33 0 0.33 0.66 1.0];
    width = 0.34;
    mu = max(1.0 - abs(x - centers) / width, 0.0);
end

function y = sat(u, lim)
    y = min(max(u, -lim), lim);
end
