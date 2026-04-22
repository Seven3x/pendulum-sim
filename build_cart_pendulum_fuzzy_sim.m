function build_cart_pendulum_fuzzy_sim()
% build_cart_pendulum_fuzzy_sim
% ------------------------------------------------------------
% 根据试验台图片中的参数，在本地自动生成一个可用于
% 调试 Fuzzy 控制器的 Simulink 模型：
%
%   cart_pendulum_fuzzy_sim.slx
%
% 说明：
% 1) 这里优先使用“以小车加速度为输入”的状态空间模型，
%    因为它最接近你当前试验台上的控制链路：
%       Controller -> Acc -> Real Control
% 2) 同时也把力输入模型/传函写进 base workspace，便于后续核对。
% ------------------------------------------------------------

    mdl = 'cart_pendulum_fuzzy_sim';

    % 如果模型已经打开，先关闭
    if bdIsLoaded(mdl)
        close_system(mdl, 0);
    end

    % 删除旧模型文件，避免缓存问题
    if exist([mdl '.slx'], 'file')
        delete([mdl '.slx']);
    end

    % ====== 参数区 ======
    % 力输入模型（来自图片）
    A_force = [0,          1,         0,      0;
               0, -0.0883167,  0.629317,      0;
               0,          0,         0,      1;
               0,  -0.235655,   27.8285,      0];
    B_force = [0; 0.883167; 0; 2.35655];
    C_force = [1 0 0 0;
               0 0 1 0];
    D_force = [0; 0];

    % 加速度输入模型（来自图片）
    A_acc = [0, 1,   0, 0;
             0, 0,   0, 0;
             0, 0,   0, 1;
             0, 0, 29.4, 0];
    B_acc = [0; 1; 0; 3];
    C_acc_state = eye(4);
    D_acc_state = zeros(4,1);

    % 传递函数（来自图片）
    % Phi(s)/X(s) = 0.02725 s^2 / (0.0102125 s^2 - 0.26705)
    num_phi_x = [0.02725 0 0];
    den_phi_x = [0.0102125 0 -0.26705];

    % Phi(s)/V(s) = 0.02725 / (0.0102125 s^2 - 0.26705)
    num_phi_v = 0.02725;
    den_phi_v = [0.0102125 0 -0.26705];

    % 基线 LQR 增益（按截图录入）
    Kx   = -31.623;
    Kxd  = -20.151;
    Ka   =  72.718;
    Kad  =  13.155;

    % 其它仿真参数
    x_ref_step = 0.02;              % m
    x_ref_step_time = 1.0;          % s
    angle_ref = pi;                 % 与试验台一致：直立点绝对角度参考为 pi
    a_sat = 2.0;                    % 加速度限幅，可自行改
    disturb_amp = 0.0;              % 顶层扰动叠加，默认关闭
    disturb_freq = 1.0;             % rad/s
    theta0_deg = 3.0;               % 初始角度扰动（相对直立平衡点）
    theta0 = deg2rad(theta0_deg);   % rad

    % 放入 base workspace，便于调试/查看
    assignin('base', 'A_force', A_force);
    assignin('base', 'B_force', B_force);
    assignin('base', 'C_force', C_force);
    assignin('base', 'D_force', D_force);

    assignin('base', 'A_acc', A_acc);
    assignin('base', 'B_acc', B_acc);
    assignin('base', 'C_acc_state', C_acc_state);
    assignin('base', 'D_acc_state', D_acc_state);

    assignin('base', 'num_phi_x', num_phi_x);
    assignin('base', 'den_phi_x', den_phi_x);
    assignin('base', 'num_phi_v', num_phi_v);
    assignin('base', 'den_phi_v', den_phi_v);

    assignin('base', 'Kx', Kx);
    assignin('base', 'Kxd', Kxd);
    assignin('base', 'Ka', Ka);
    assignin('base', 'Kad', Kad);

    assignin('base', 'x_ref_step', x_ref_step);
    assignin('base', 'x_ref_step_time', x_ref_step_time);
    assignin('base', 'angle_ref', angle_ref);
    assignin('base', 'a_sat', a_sat);
    assignin('base', 'disturb_amp', disturb_amp);
    assignin('base', 'disturb_freq', disturb_freq);
    assignin('base', 'theta0', theta0);

    % ====== 新建模型 ======
    new_system(mdl);
    open_system(mdl);

    set_param(mdl, ...
        'Solver', 'ode45', ...
        'StopTime', '10', ...
        'SaveOutput', 'on', ...
        'SignalLogging', 'on', ...
        'SignalLoggingName', 'logsout');

    % ====== 顶层块布局 ======
    % Pos Ref
    add_block('simulink/Sources/Step', [mdl '/Step_x_ref'], ...
        'Position', [40 80 100 110], ...
        'Time', 'x_ref_step_time', ...
        'Before', '0', ...
        'After', 'x_ref_step');

    % Angle Ref = pi
    add_block('simulink/Sources/Constant', [mdl '/Angle_Ref'], ...
        'Position', [40 150 100 180], ...
        'Value', 'angle_ref');

    % Controller 子系统
    add_block('simulink/Ports & Subsystems/Subsystem', [mdl '/Controller'], ...
        'Position', [180 35 560 270]);

    % Plant 子系统
    add_block('simulink/Ports & Subsystems/Subsystem', [mdl '/Plant_Accel_Input'], ...
        'Position', [700 35 980 220]);

    % 与实验台顶层一致：控制器输出与扰动相加后再送入 Plant/Real Control
    add_block('simulink/Sources/Sine Wave', [mdl '/Sine_Disturbance'], ...
        'Position', [595 120 655 150], ...
        'Amplitude', 'disturb_amp', ...
        'Frequency', 'disturb_freq');

    add_block('simulink/Math Operations/Sum', [mdl '/Sum_Acc'], ...
        'Position', [645 72 665 148], ...
        'Inputs', '++');

    % 监视输出 Mux
    add_block('simulink/Signal Routing/Mux', [mdl '/Mux_Scope'], ...
        'Position', [1030 70 1035 200], ...
        'Inputs', '4');

    add_block('simulink/Sinks/Scope', [mdl '/Scope_Main'], ...
        'Position', [1080 65 1240 205]);

    % To Workspace
    add_block('simulink/Sinks/To Workspace', [mdl '/ToWs_x'], ...
        'Position', [1080 230 1170 260], ...
        'VariableName', 'x_out', ...
        'SaveFormat', 'StructureWithTime');

    add_block('simulink/Sinks/To Workspace', [mdl '/ToWs_theta_abs'], ...
        'Position', [1080 270 1170 300], ...
        'VariableName', 'theta_abs_out', ...
        'SaveFormat', 'StructureWithTime');

    add_block('simulink/Sinks/To Workspace', [mdl '/ToWs_a_cmd'], ...
        'Position', [1080 310 1170 340], ...
        'VariableName', 'a_cmd_out', ...
        'SaveFormat', 'StructureWithTime');

    % ====== 构建 Plant 子系统 ======
    build_plant_subsystem(mdl);

    % ====== 构建 Controller 子系统 ======
    build_controller_subsystem(mdl);

    % ====== 连接 Controller 和 Plant ======
    add_line(mdl, 'Step_x_ref/1', 'Controller/1', 'autorouting', 'on');
    add_line(mdl, 'Angle_Ref/1', 'Controller/2', 'autorouting', 'on');

    add_line(mdl, 'Controller/1', 'Sum_Acc/1', 'autorouting', 'on');
    add_line(mdl, 'Sine_Disturbance/1', 'Sum_Acc/2', 'autorouting', 'on');
    add_line(mdl, 'Sum_Acc/1', 'Plant_Accel_Input/1', 'autorouting', 'on');

    % Plant outward interface: Pos / Angle
    add_line(mdl, 'Plant_Accel_Input/1', 'Controller/3', 'autorouting', 'on');  % Pos
    add_line(mdl, 'Plant_Accel_Input/2', 'Controller/4', 'autorouting', 'on');  % Angle abs

    add_line(mdl, 'Plant_Accel_Input/1', 'Mux_Scope/1', 'autorouting', 'on');   % Pos
    add_line(mdl, 'Plant_Accel_Input/2', 'Mux_Scope/2', 'autorouting', 'on');   % Angle abs
    add_line(mdl, 'Controller/2',        'Mux_Scope/3', 'autorouting', 'on');   % e_theta_wrap
    add_line(mdl, 'Sum_Acc/1',           'Mux_Scope/4', 'autorouting', 'on');   % Acc

    add_line(mdl, 'Mux_Scope/1', 'Scope_Main/1', 'autorouting', 'on');
    add_line(mdl, 'Plant_Accel_Input/1', 'ToWs_x/1', 'autorouting', 'on');
    add_line(mdl, 'Plant_Accel_Input/2', 'ToWs_theta_abs/1', 'autorouting', 'on');
    add_line(mdl, 'Sum_Acc/1', 'ToWs_a_cmd/1', 'autorouting', 'on');

    % ====== 保存并打开 ======
    save_system(mdl);
    open_system(mdl);

    disp('已生成模型: cart_pendulum_fuzzy_sim.slx');
    disp('默认仍使用 LQR 分支；模型接口已对齐到 Pos Ref / Angle Ref / Pos / Angle / Acc。');
end


function build_plant_subsystem(mdl)
    plant = [mdl '/Plant_Accel_Input'];

    % 清空默认内容
    Simulink.SubSystem.deleteContents(plant);

    % Inport
    add_block('simulink/Sources/In1', [plant '/a_cmd'], ...
        'Position', [35 88 65 102]);

    % State-Space: 内部仍使用加速度输入状态空间 [x xdot theta_small thetadot]^T
    add_block('simulink/Continuous/State-Space', [plant '/StateSpace_Accel'], ...
        'Position', [110 60 280 130], ...
        'A', 'A_acc', ...
        'B', 'B_acc', ...
        'C', 'C_acc_state', ...
        'D', 'D_acc_state', ...
        'X0', '[0;0;theta0;0]');

    add_block('simulink/Signal Routing/Demux', [plant '/Demux_state'], ...
        'Position', [330 58 335 132], ...
        'Outputs', '4');

    % theta_abs = theta_small + pi
    add_block('simulink/Math Operations/Bias', [plant '/Add_pi'], ...
        'Position', [390 140 455 170], ...
        'Bias', 'pi');

    % 对外接口与试验台一致：输出 Pos 和 Angle(abs)
    add_block('simulink/Sinks/Out1', [plant '/Pos'], ...
        'Position', [520 70 550 84]);
    add_block('simulink/Sinks/Out1', [plant '/Angle'], ...
        'Position', [520 150 550 164]);

    add_line(plant, 'a_cmd/1', 'StateSpace_Accel/1', 'autorouting', 'on');
    add_line(plant, 'StateSpace_Accel/1', 'Demux_state/1', 'autorouting', 'on');

    add_line(plant, 'Demux_state/1', 'Pos/1', 'autorouting', 'on');
    add_line(plant, 'Demux_state/3', 'Add_pi/1', 'autorouting', 'on');
    add_line(plant, 'Add_pi/1', 'Angle/1', 'autorouting', 'on');
end


function build_controller_subsystem(mdl)
    ctrl = [mdl '/Controller'];

    % 清空默认内容
    Simulink.SubSystem.deleteContents(ctrl);

    % ====== Inports ======
    add_block('simulink/Sources/In1', [ctrl '/Pos_Ref'], ...
        'Position', [30 30 60 44]);
    add_block('simulink/Sources/In1', [ctrl '/Angle_Ref'], ...
        'Position', [30 70 60 84]);
    add_block('simulink/Sources/In1', [ctrl '/Pos'], ...
        'Position', [30 110 60 124]);
    add_block('simulink/Sources/In1', [ctrl '/Angle'], ...
        'Position', [30 150 60 164]);

    % 位置误差 e_x = Pos Ref - Pos
    add_block('simulink/Math Operations/Sum', [ctrl '/Sum_e_pos'], ...
        'Position', [100 28 120 86], ...
        'Inputs', '+-');

    add_block('simulink/Continuous/Derivative', [ctrl '/Derivative_e_pos'], ...
        'Position', [150 25 200 55]);

    % 角度误差 e_theta_raw = Angle Ref - Angle
    add_block('simulink/Math Operations/Sum', [ctrl '/Sum_e_angle_raw'], ...
        'Position', [100 128 120 186], ...
        'Inputs', '+-');

    add_block('simulink/User-Defined Functions/Interpreted MATLAB Fcn', ...
        [ctrl '/WrapToPi'], ...
        'Position', [150 135 250 165], ...
        'MATLABFcn', 'atan2(sin(u),cos(u))');

    add_block('simulink/Continuous/Derivative', [ctrl '/Derivative_e_angle'], ...
        'Position', [280 135 330 165]);

    % ====== LQR 分支 ======
    add_block('simulink/Signal Routing/Mux', [ctrl '/Mux_LQR'], ...
        'Position', [360 55 365 185], ...
        'Inputs', '4');

    add_block('simulink/Math Operations/Gain', [ctrl '/LQR_from_screenshot'], ...
        'Position', [405 95 505 145], ...
        'Gain', '[Kx Kxd Ka Kad]', ...
        'Multiplication', 'Matrix(K*u)');

    % ====== Fuzzy 分支 ======
    add_block('simulink/Ports & Subsystems/Subsystem', [ctrl '/Fuzzy_Controller'], ...
        'Position', [405 170 565 260]);

    build_fuzzy_stub(ctrl);

    % ====== 手动切换 ======
    add_block('simulink/Signal Routing/Manual Switch', [ctrl '/Switch_LQR_Fuzzy'], ...
        'Position', [615 130 645 160]);

    % 限幅
    add_block('simulink/Discontinuities/Saturation', [ctrl '/Saturation_a'], ...
        'Position', [690 128 755 162], ...
        'UpperLimit', 'a_sat', ...
        'LowerLimit', '-a_sat');

    % Outports
    add_block('simulink/Sinks/Out1', [ctrl '/a_cmd'], ...
        'Position', [810 138 840 152]);
    add_block('simulink/Sinks/Out1', [ctrl '/e_theta_wrap'], ...
        'Position', [810 208 840 222]);

    % ====== 连接线 ======
    add_line(ctrl, 'Pos_Ref/1', 'Sum_e_pos/1', 'autorouting', 'on');
    add_line(ctrl, 'Pos/1',     'Sum_e_pos/2', 'autorouting', 'on');
    add_line(ctrl, 'Sum_e_pos/1', 'Derivative_e_pos/1', 'autorouting', 'on');

    add_line(ctrl, 'Angle_Ref/1', 'Sum_e_angle_raw/1', 'autorouting', 'on');
    add_line(ctrl, 'Angle/1',     'Sum_e_angle_raw/2', 'autorouting', 'on');
    add_line(ctrl, 'Sum_e_angle_raw/1', 'WrapToPi/1', 'autorouting', 'on');
    add_line(ctrl, 'WrapToPi/1', 'Derivative_e_angle/1', 'autorouting', 'on');

    add_line(ctrl, 'Sum_e_pos/1',         'Mux_LQR/1', 'autorouting', 'on');
    add_line(ctrl, 'Derivative_e_pos/1',  'Mux_LQR/2', 'autorouting', 'on');
    add_line(ctrl, 'WrapToPi/1',          'Mux_LQR/3', 'autorouting', 'on');
    add_line(ctrl, 'Derivative_e_angle/1','Mux_LQR/4', 'autorouting', 'on');

    add_line(ctrl, 'Mux_LQR/1', 'LQR_from_screenshot/1', 'autorouting', 'on');

    % 同样把四个误差信号送入 Fuzzy 分支
    add_line(ctrl, 'Sum_e_pos/1',         'Fuzzy_Controller/1', 'autorouting', 'on');
    add_line(ctrl, 'Derivative_e_pos/1',  'Fuzzy_Controller/2', 'autorouting', 'on');
    add_line(ctrl, 'WrapToPi/1',          'Fuzzy_Controller/3', 'autorouting', 'on');
    add_line(ctrl, 'Derivative_e_angle/1','Fuzzy_Controller/4', 'autorouting', 'on');

    % 手动切换：默认上端/下端取决于点击状态，生成后请手动确认
    add_line(ctrl, 'LQR_from_screenshot/1', 'Switch_LQR_Fuzzy/1', 'autorouting', 'on');
    add_line(ctrl, 'Fuzzy_Controller/1',    'Switch_LQR_Fuzzy/2', 'autorouting', 'on');

    add_line(ctrl, 'Switch_LQR_Fuzzy/1', 'Saturation_a/1', 'autorouting', 'on');
    add_line(ctrl, 'Saturation_a/1', 'a_cmd/1', 'autorouting', 'on');
    add_line(ctrl, 'WrapToPi/1', 'e_theta_wrap/1', 'autorouting', 'on');
end


function build_fuzzy_stub(ctrl)
    fuzzy = [ctrl '/Fuzzy_Controller'];

    % 清空默认内容
    Simulink.SubSystem.deleteContents(fuzzy);

    % Inports
    add_block('simulink/Sources/In1', [fuzzy '/e_x'], ...
        'Position', [30 30 60 44]);
    add_block('simulink/Sources/In1', [fuzzy '/de_x'], ...
        'Position', [30 70 60 84]);
    add_block('simulink/Sources/In1', [fuzzy '/e_theta'], ...
        'Position', [30 110 60 124]);
    add_block('simulink/Sources/In1', [fuzzy '/de_theta'], ...
        'Position', [30 150 60 164]);

    add_block('simulink/Signal Routing/Mux', [fuzzy '/Mux_fuzzy_input'], ...
        'Position', [100 47 105 157], ...
        'Inputs', '4');

    % 这里用 Interpreted MATLAB Fcn 先把控制器真正接入模型。
    % 后续若需要部署到实验台实时执行，可再替换为 MATLAB Function / FIS 模块。
    add_block('simulink/User-Defined Functions/Interpreted MATLAB Fcn', ...
        [fuzzy '/InterpretedFuzzyController'], ...
        'Position', [145 85 280 115], ...
        'MATLABFcn', 'cart_pendulum_fuzzy_controller(u(1),u(2),u(3),u(4),a_sat)');

    add_block('simulink/Sinks/Out1', [fuzzy '/a_cmd'], ...
        'Position', [320 92 350 106]);

    add_line(fuzzy, 'e_x/1', 'Mux_fuzzy_input/1', 'autorouting', 'on');
    add_line(fuzzy, 'de_x/1', 'Mux_fuzzy_input/2', 'autorouting', 'on');
    add_line(fuzzy, 'e_theta/1', 'Mux_fuzzy_input/3', 'autorouting', 'on');
    add_line(fuzzy, 'de_theta/1', 'Mux_fuzzy_input/4', 'autorouting', 'on');
    add_line(fuzzy, 'Mux_fuzzy_input/1', 'InterpretedFuzzyController/1', 'autorouting', 'on');
    add_line(fuzzy, 'InterpretedFuzzyController/1', 'a_cmd/1', 'autorouting', 'on');
end
