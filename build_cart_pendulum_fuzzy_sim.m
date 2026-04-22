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
    a_sat = 2.0;                    % 加速度限幅，可自行改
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
    assignin('base', 'a_sat', a_sat);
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
    % x_ref
    add_block('simulink/Sources/Step', [mdl '/Step_x_ref'], ...
        'Position', [40 80 100 110], ...
        'Time', 'x_ref_step_time', ...
        'Before', '0', ...
        'After', 'x_ref_step');

    % Controller 子系统
    add_block('simulink/Ports & Subsystems/Subsystem', [mdl '/Controller'], ...
        'Position', [180 35 520 240]);

    % Plant 子系统
    add_block('simulink/Ports & Subsystems/Subsystem', [mdl '/Plant_Accel_Input'], ...
        'Position', [620 35 920 250]);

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

    % ====== 连接 Controller 和 Plant ======
    add_line(mdl, 'Step_x_ref/1', 'Controller/1', 'autorouting', 'on');
    add_line(mdl, 'Controller/1', 'Plant_Accel_Input/1', 'autorouting', 'on');

    % Plant outputs: x / xdot / theta_small / thetadot / theta_abs
    add_line(mdl, 'Plant_Accel_Input/1', 'Controller/2', 'autorouting', 'on');  % x
    add_line(mdl, 'Plant_Accel_Input/2', 'Controller/3', 'autorouting', 'on');  % xdot
    add_line(mdl, 'Plant_Accel_Input/3', 'Controller/4', 'autorouting', 'on');  % theta_small
    add_line(mdl, 'Plant_Accel_Input/4', 'Controller/5', 'autorouting', 'on');  % thetadot

    add_line(mdl, 'Plant_Accel_Input/1', 'Mux_Scope/1', 'autorouting', 'on');   % x
    add_line(mdl, 'Plant_Accel_Input/5', 'Mux_Scope/2', 'autorouting', 'on');   % theta_abs
    add_line(mdl, 'Plant_Accel_Input/3', 'Mux_Scope/3', 'autorouting', 'on');   % theta_small
    add_line(mdl, 'Controller/1',        'Mux_Scope/4', 'autorouting', 'on');   % a_cmd

    add_line(mdl, 'Mux_Scope/1', 'Scope_Main/1', 'autorouting', 'on');
    add_line(mdl, 'Plant_Accel_Input/1', 'ToWs_x/1', 'autorouting', 'on');
    add_line(mdl, 'Plant_Accel_Input/5', 'ToWs_theta_abs/1', 'autorouting', 'on');
    add_line(mdl, 'Controller/1', 'ToWs_a_cmd/1', 'autorouting', 'on');

    % ====== 构建 Plant 子系统 ======
    build_plant_subsystem(mdl);

    % ====== 构建 Controller 子系统 ======
    build_controller_subsystem(mdl);

    % ====== 保存并打开 ======
    save_system(mdl);
    open_system(mdl);

    disp('已生成模型: cart_pendulum_fuzzy_sim.slx');
    disp('默认使用 LQR 分支。你可以打开 Controller/Fuzzy_Controller 后替换成自己的模糊控制器。');
end


function build_plant_subsystem(mdl)
    plant = [mdl '/Plant_Accel_Input'];

    % 清空默认内容
    Simulink.SubSystem.deleteContents(plant);

    % Inport
    add_block('simulink/Sources/In1', [plant '/a_cmd'], ...
        'Position', [35 88 65 102]);

    % State-Space: 输出完整状态 [x xdot theta_small thetadot]^T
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

    % Outports
    add_block('simulink/Sinks/Out1', [plant '/x'], ...
        'Position', [520 30 550 44]);
    add_block('simulink/Sinks/Out1', [plant '/xdot'], ...
        'Position', [520 70 550 84]);
    add_block('simulink/Sinks/Out1', [plant '/theta_small'], ...
        'Position', [520 110 550 124]);
    add_block('simulink/Sinks/Out1', [plant '/thetadot'], ...
        'Position', [520 150 550 164]);
    add_block('simulink/Sinks/Out1', [plant '/theta_abs'], ...
        'Position', [520 190 550 204]);

    add_line(plant, 'a_cmd/1', 'StateSpace_Accel/1', 'autorouting', 'on');
    add_line(plant, 'StateSpace_Accel/1', 'Demux_state/1', 'autorouting', 'on');

    add_line(plant, 'Demux_state/1', 'x/1', 'autorouting', 'on');
    add_line(plant, 'Demux_state/2', 'xdot/1', 'autorouting', 'on');
    add_line(plant, 'Demux_state/3', 'theta_small/1', 'autorouting', 'on');
    add_line(plant, 'Demux_state/4', 'thetadot/1', 'autorouting', 'on');

    add_line(plant, 'Demux_state/3', 'Add_pi/1', 'autorouting', 'on');
    add_line(plant, 'Add_pi/1', 'theta_abs/1', 'autorouting', 'on');
end


function build_controller_subsystem(mdl)
    ctrl = [mdl '/Controller'];

    % 清空默认内容
    Simulink.SubSystem.deleteContents(ctrl);

    % ====== Inports ======
    add_block('simulink/Sources/In1', [ctrl '/x_ref'], ...
        'Position', [30 30 60 44]);
    add_block('simulink/Sources/In1', [ctrl '/x'], ...
        'Position', [30 70 60 84]);
    add_block('simulink/Sources/In1', [ctrl '/xdot'], ...
        'Position', [30 110 60 124]);
    add_block('simulink/Sources/In1', [ctrl '/theta_small'], ...
        'Position', [30 150 60 164]);
    add_block('simulink/Sources/In1', [ctrl '/thetadot'], ...
        'Position', [30 190 60 204]);

    % ====== 误差计算 ======
    % ex = x_ref - x
    add_block('simulink/Math Operations/Sum', [ctrl '/Sum_ex'], ...
        'Position', [100 28 120 86], ...
        'Inputs', '+-');

    % de_x = -xdot
    add_block('simulink/Math Operations/Gain', [ctrl '/Gain_dex'], ...
        'Position', [100 105 150 129], ...
        'Gain', '-1');

    % e_theta = -theta_small   (因为 theta_small = phi_abs - pi, 平衡点参考是 0)
    add_block('simulink/Math Operations/Gain', [ctrl '/Gain_etheta'], ...
        'Position', [100 145 150 169], ...
        'Gain', '-1');

    % de_theta = -thetadot
    add_block('simulink/Math Operations/Gain', [ctrl '/Gain_detheta'], ...
        'Position', [100 185 150 209], ...
        'Gain', '-1');

    % ====== LQR 分支 ======
    add_block('simulink/Signal Routing/Mux', [ctrl '/Mux_LQR'], ...
        'Position', [190 55 195 185], ...
        'Inputs', '4');

    add_block('simulink/Math Operations/Gain', [ctrl '/LQR_from_screenshot'], ...
        'Position', [235 95 335 145], ...
        'Gain', '[Kx Kxd Ka Kad]', ...
        'Multiplication', 'Matrix(K*u)');

    % ====== Fuzzy 分支（占位）======
    add_block('simulink/Ports & Subsystems/Subsystem', [ctrl '/Fuzzy_Controller'], ...
        'Position', [235 170 395 260]);

    build_fuzzy_stub(ctrl);

    % ====== 手动切换 ======
    add_block('simulink/Signal Routing/Manual Switch', [ctrl '/Switch_LQR_Fuzzy'], ...
        'Position', [445 130 475 160]);

    % 限幅
    add_block('simulink/Discontinuities/Saturation', [ctrl '/Saturation_a'], ...
        'Position', [520 128 585 162], ...
        'UpperLimit', 'a_sat', ...
        'LowerLimit', '-a_sat');

    % Outport
    add_block('simulink/Sinks/Out1', [ctrl '/a_cmd'], ...
        'Position', [640 138 670 152]);

    % ====== 连接线 ======
    add_line(ctrl, 'x_ref/1', 'Sum_ex/1', 'autorouting', 'on');
    add_line(ctrl, 'x/1',     'Sum_ex/2', 'autorouting', 'on');

    add_line(ctrl, 'xdot/1',       'Gain_dex/1',    'autorouting', 'on');
    add_line(ctrl, 'theta_small/1','Gain_etheta/1', 'autorouting', 'on');
    add_line(ctrl, 'thetadot/1',   'Gain_detheta/1','autorouting', 'on');

    add_line(ctrl, 'Sum_ex/1',       'Mux_LQR/1', 'autorouting', 'on');
    add_line(ctrl, 'Gain_dex/1',     'Mux_LQR/2', 'autorouting', 'on');
    add_line(ctrl, 'Gain_etheta/1',  'Mux_LQR/3', 'autorouting', 'on');
    add_line(ctrl, 'Gain_detheta/1', 'Mux_LQR/4', 'autorouting', 'on');

    add_line(ctrl, 'Mux_LQR/1', 'LQR_from_screenshot/1', 'autorouting', 'on');

    % 同样把四个误差信号送入 Fuzzy 分支
    add_line(ctrl, 'Sum_ex/1',       'Fuzzy_Controller/1', 'autorouting', 'on');
    add_line(ctrl, 'Gain_dex/1',     'Fuzzy_Controller/2', 'autorouting', 'on');
    add_line(ctrl, 'Gain_etheta/1',  'Fuzzy_Controller/3', 'autorouting', 'on');
    add_line(ctrl, 'Gain_detheta/1', 'Fuzzy_Controller/4', 'autorouting', 'on');

    % 手动切换：默认上端/下端取决于点击状态，生成后请手动确认
    add_line(ctrl, 'LQR_from_screenshot/1', 'Switch_LQR_Fuzzy/1', 'autorouting', 'on');
    add_line(ctrl, 'Fuzzy_Controller/1',    'Switch_LQR_Fuzzy/2', 'autorouting', 'on');

    add_line(ctrl, 'Switch_LQR_Fuzzy/1', 'Saturation_a/1', 'autorouting', 'on');
    add_line(ctrl, 'Saturation_a/1', 'a_cmd/1', 'autorouting', 'on');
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

    % 这里先放一个“零输出”占位，方便你后面直接替换成 Fuzzy Logic Controller
    add_block('simulink/Sources/Constant', [fuzzy '/TODO_replace_with_fuzzy'], ...
        'Position', [120 85 190 115], ...
        'Value', '0');

    % 备注
    add_block('simulink/Signal Attributes/Signal Specification', [fuzzy '/Placeholder'], ...
        'Position', [230 85 280 115]);

    add_block('simulink/Sinks/Out1', [fuzzy '/a_cmd'], ...
        'Position', [320 92 350 106]);

    add_line(fuzzy, 'TODO_replace_with_fuzzy/1', 'Placeholder/1', 'autorouting', 'on');
    add_line(fuzzy, 'Placeholder/1', 'a_cmd/1', 'autorouting', 'on');
end
