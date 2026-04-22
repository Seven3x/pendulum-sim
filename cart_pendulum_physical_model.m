function model = cart_pendulum_physical_model(varargin)
% cart_pendulum_physical_model
% 返回该倒立摆的小车-摆杆模型。
%
% 用法：
%   model = cart_pendulum_physical_model();
%   model = cart_pendulum_physical_model('useControlPkg',true);
%
% 输出字段：
%   model.acc_input  - 以小车加速度 a 为输入的状态空间模型（最适合你本地先调 fuzzy）
%   model.force_input- 以外界作用力/等效输入 u 为输入的状态空间模型（更接近照片里的“实际系统模型”）
%   model.tf         - 传递函数集合
%   model.lqr        - 从试验台截图抄录的 LQR 增益
%   model.info       - 说明
%
% 状态定义：
%   x = [cart_pos; cart_vel; phi; phi_dot]
% 其中 phi 是“相对直立平衡点的小角度偏差”，即：
%   theta_abs = pi + phi

    p = inputParser;
    addParameter(p, 'useControlPkg', true, @(x)islogical(x) || isnumeric(x));
    parse(p, varargin{:});
    useControlPkg = logical(p.Results.useControlPkg);

    % -------- 1) 试验台/控制器常用：以小车加速度为输入 --------
    A_acc = [0, 1,   0, 0; ...
             0, 0,   0, 0; ...
             0, 0,   0, 1; ...
             0, 0, 29.4, 0];
    B_acc = [0; 1; 0; 3];
    C_y   = [1 0 0 0; ...
             0 0 1 0];
    D_y   = [0; 0];

    % 完整状态输出版
    C_acc_state = eye(4);
    D_acc_state = zeros(4,1);

    % -------- 2) 照片中的“实际系统模型”：以外界作用力为输入 --------
    A_force = [0,          1,         0,      0; ...
               0, -0.0883167,  0.629317,      0; ...
               0,          0,         0,      1; ...
               0,  -0.235655,   27.8285,      0];
    B_force = [0; 0.883167; 0; 2.35655];
    C_force = [1 0 0 0; ...
               0 0 1 0];
    D_force = [0; 0];

    % -------- 3) 传递函数（按照片） --------
    % Phi(s)/X(s) = 0.02725 s^2 / (0.0102125 s^2 - 0.26705)
    num_phi_x = [0.02725 0 0];
    den_phi_x = [0.0102125 0 -0.26705];

    % Phi(s)/V(s) = 0.02725 / (0.0102125 s^2 - 0.26705)
    num_phi_v = 0.02725;
    den_phi_v = [0.0102125 0 -0.26705];

    % 从力输入状态空间自动得到 Phi/U, X/U
    if useControlPkg && license('test', 'control_toolbox')
        ss_acc_state = ss(A_acc, B_acc, C_acc_state, D_acc_state);
        ss_acc_y     = ss(A_acc, B_acc, C_y, D_y);
        ss_force_y   = ss(A_force, B_force, C_force, D_force);
        tf_phi_x     = tf(num_phi_x, den_phi_x);
        tf_phi_v     = tf(num_phi_v, den_phi_v);
        tf_force     = tf(ss_force_y);
    else
        ss_acc_state = struct('A', A_acc, 'B', B_acc, 'C', C_acc_state, 'D', D_acc_state);
        ss_acc_y     = struct('A', A_acc, 'B', B_acc, 'C', C_y, 'D', D_y);
        ss_force_y   = struct('A', A_force, 'B', B_force, 'C', C_force, 'D', D_force);
        tf_phi_x     = struct('num', num_phi_x, 'den', den_phi_x);
        tf_phi_v     = struct('num', num_phi_v, 'den', den_phi_v);
        tf_force     = [];
    end

    % -------- 4) LQR 增益（截图抄录） --------
    lqr.K = [-31.623, -20.151, 72.718, 13.155];
    lqr.K_named = struct('Kx', -31.623, 'Kxd', -20.151, 'Ka', 72.718, 'Kad', 13.155);

    % -------- 5) 打包输出 --------
    model.acc_input.A = A_acc;
    model.acc_input.B = B_acc;
    model.acc_input.C = C_y;
    model.acc_input.D = D_y;
    model.acc_input.ss_state = ss_acc_state;
    model.acc_input.ss_output = ss_acc_y;

    model.force_input.A = A_force;
    model.force_input.B = B_force;
    model.force_input.C = C_force;
    model.force_input.D = D_force;
    model.force_input.ss_output = ss_force_y;

    model.tf.phi_over_x = tf_phi_x;
    model.tf.phi_over_v = tf_phi_v;
    model.tf.from_force = tf_force;

    model.lqr = lqr;
    model.info.state_definition = '[x; x_dot; phi; phi_dot], theta_abs = pi + phi';
    model.info.recommendation = ['若你是为了在本地先调 fuzzy，并且后面接口要对接试验台上的 Acc 输入，' ...
                                 '优先用 model.acc_input。若你要尽量贴近照片里的“实际系统模型”，' ...
                                 '可同时参考 model.force_input 与 model.tf。'];
end
