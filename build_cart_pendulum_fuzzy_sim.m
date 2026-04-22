function build_cart_pendulum_fuzzy_sim()
% build_cart_pendulum_fuzzy_sim
% ------------------------------------------------------------
% 生成一个结构清晰、便于后续替换为实验台控制器的本地 Simulink 模型。
%
% 顶层结构：
%   Pos Ref / Angle Ref
%          -> Error_Preprocess
%          -> Controller_Core
%          -> Acc + Disturbance
%          -> Plant_Interface
%          -> Pos / Angle feedback
%
% 说明：
% 1) 顶层接口尽量贴近试验台文档里的 Pos / Angle / Acc 链路
% 2) 被控对象内部仍使用“加速度输入状态空间模型”
% 3) Fuzzy 分支目前调用 cart_pendulum_fuzzy_controller.m
% ------------------------------------------------------------

    mdl = 'cart_pendulum_fuzzy_sim';

    close_existing_model(mdl);
    assign_base_parameters();

    new_system(mdl);
    open_system(mdl);

    configure_model(mdl);
    build_top_level(mdl);

    save_system(mdl);
    open_system(mdl);

    disp('已生成模型: cart_pendulum_fuzzy_sim.slx');
    disp('顶层结构: Ref -> Error_Preprocess -> Controller_Core -> Sum_Acc -> Plant_Interface');
end

function close_existing_model(mdl)
    if bdIsLoaded(mdl)
        close_system(mdl, 0);
    end
    if exist([mdl '.slx'], 'file')
        delete([mdl '.slx']);
    end
end

function assign_base_parameters()
    % 力输入模型（文档整理）
    A_force = [0,          1,         0,      0;
               0, -0.0883167,  0.629317,      0;
               0,          0,         0,      1;
               0,  -0.235655,   27.8285,      0];
    B_force = [0; 0.883167; 0; 2.35655];
    C_force = [1 0 0 0;
               0 0 1 0];
    D_force = [0; 0];

    % 加速度输入模型（文档整理）
    A_acc = [0, 1,   0, 0;
             0, 0,   0, 0;
             0, 0,   0, 1;
             0, 0, 29.4, 0];
    B_acc = [0; 1; 0; 3];
    C_acc_state = eye(4);
    D_acc_state = zeros(4,1);

    % 文档中给出的辅助传函
    num_phi_x = [0.02725 0 0];
    den_phi_x = [0.0102125 0 -0.26705];
    num_phi_v = 0.02725;
    den_phi_v = [0.0102125 0 -0.26705];

    % 截图抄录的 LQR 参数
    Kx   = -31.623;
    Kxd  = -20.151;
    Ka   =  72.718;
    Kad  =  13.155;

    % 仿真参数
    pos_ref_step = 0.02;
    pos_ref_step_time = 1.0;
    angle_ref = pi;
    a_sat = 2.0;
    disturb_amp = 0.0;
    disturb_freq = 1.0;
    sim_stop_time = 10.0;
    diff_filter_n = 50.0;
    controller_mode = 1;
    theta0_deg = 3.0;
    theta0 = deg2rad(theta0_deg);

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

    assignin('base', 'pos_ref_step', pos_ref_step);
    assignin('base', 'pos_ref_step_time', pos_ref_step_time);
    assignin('base', 'angle_ref', angle_ref);
    assignin('base', 'a_sat', a_sat);
    assignin('base', 'disturb_amp', disturb_amp);
    assignin('base', 'disturb_freq', disturb_freq);
    assignin('base', 'sim_stop_time', sim_stop_time);
    assignin('base', 'diff_filter_n', diff_filter_n);
    assignin('base', 'controller_mode', controller_mode);
    assignin('base', 'theta0', theta0);
end

function configure_model(mdl)
    set_param(mdl, ...
        'Solver', 'ode45', ...
        'StopTime', 'sim_stop_time', ...
        'SaveOutput', 'on', ...
        'SignalLogging', 'on', ...
        'SignalLoggingName', 'logsout');
end

function build_top_level(mdl)
    % References
    add_block('simulink/Sources/Step', [mdl '/Pos_Ref'], ...
        'Position', [40 90 100 120], ...
        'Time', 'pos_ref_step_time', ...
        'Before', '0', ...
        'After', 'pos_ref_step');

    add_block('simulink/Sources/Constant', [mdl '/Angle_Ref'], ...
        'Position', [40 160 100 190], ...
        'Value', 'angle_ref');

    % Main subsystems
    add_block('simulink/Ports & Subsystems/Subsystem', [mdl '/Error_Preprocess'], ...
        'Position', [180 60 560 320]);
    add_block('simulink/Ports & Subsystems/Subsystem', [mdl '/Controller_Core'], ...
        'Position', [590 60 980 300]);
    add_block('simulink/Ports & Subsystems/Subsystem', [mdl '/Plant_Interface'], ...
        'Position', [1100 70 1420 270]);

    build_error_preprocess([mdl '/Error_Preprocess']);
    build_controller_core([mdl '/Controller_Core']);
    build_plant_interface([mdl '/Plant_Interface']);

    % Disturbance and actuator sum
    add_block('simulink/Sources/Sine Wave', [mdl '/Sine_Disturbance'], ...
        'Position', [1000 170 1060 200], ...
        'Amplitude', 'disturb_amp', ...
        'Frequency', 'disturb_freq');
    add_block('simulink/Math Operations/Sum', [mdl '/Sum_Acc'], ...
        'Position', [1040 95 1060 165], ...
        'Inputs', '++');

    % Monitoring
    add_block('simulink/Signal Routing/Mux', [mdl '/Mux_Monitor'], ...
        'Position', [1510 62 1515 238], ...
        'Inputs', '7');
    add_block('simulink/Sinks/Scope', [mdl '/Scope_SystemOverview'], ...
        'Position', [1555 58 1735 242]);

    add_block('simulink/Ports & Subsystems/Subsystem', [mdl '/Debug_Export'], ...
        'Position', [1550 270 1770 470]);
    build_debug_export([mdl '/Debug_Export']);

    % Top-level wiring
    add_line(mdl, 'Pos_Ref/1', 'Error_Preprocess/1', 'autorouting', 'on');
    add_line(mdl, 'Angle_Ref/1', 'Error_Preprocess/2', 'autorouting', 'on');

    add_line(mdl, 'Plant_Interface/1', 'Error_Preprocess/3', 'autorouting', 'on'); % Pos
    add_line(mdl, 'Plant_Interface/2', 'Error_Preprocess/4', 'autorouting', 'on'); % Angle
    add_line(mdl, 'Plant_Interface/3', 'Error_Preprocess/5', 'autorouting', 'on'); % xdot
    add_line(mdl, 'Plant_Interface/4', 'Error_Preprocess/6', 'autorouting', 'on'); % theta_dot

    add_line(mdl, 'Error_Preprocess/1', 'Controller_Core/1', 'autorouting', 'on');
    add_line(mdl, 'Error_Preprocess/2', 'Controller_Core/2', 'autorouting', 'on');
    add_line(mdl, 'Error_Preprocess/3', 'Controller_Core/3', 'autorouting', 'on');
    add_line(mdl, 'Error_Preprocess/4', 'Controller_Core/4', 'autorouting', 'on');

    add_line(mdl, 'Controller_Core/1', 'Sum_Acc/1', 'autorouting', 'on');
    add_line(mdl, 'Sine_Disturbance/1', 'Sum_Acc/2', 'autorouting', 'on');
    add_line(mdl, 'Sum_Acc/1', 'Plant_Interface/1', 'autorouting', 'on');

    add_line(mdl, 'Plant_Interface/1', 'Mux_Monitor/1', 'autorouting', 'on'); % Pos
    add_line(mdl, 'Plant_Interface/2', 'Mux_Monitor/2', 'autorouting', 'on'); % Angle
    add_line(mdl, 'Error_Preprocess/1', 'Mux_Monitor/3', 'autorouting', 'on'); % e_pos
    add_line(mdl, 'Error_Preprocess/3', 'Mux_Monitor/4', 'autorouting', 'on'); % e_angle_wrap
    add_line(mdl, 'Sum_Acc/1', 'Mux_Monitor/5', 'autorouting', 'on'); % selected Acc
    add_line(mdl, 'Controller_Core/2', 'Mux_Monitor/6', 'autorouting', 'on'); % LQR raw
    add_line(mdl, 'Controller_Core/3', 'Mux_Monitor/7', 'autorouting', 'on'); % Fuzzy raw

    add_line(mdl, 'Mux_Monitor/1', 'Scope_SystemOverview/1', 'autorouting', 'on');
    add_line(mdl, 'Plant_Interface/1', 'Debug_Export/1', 'autorouting', 'on'); % Pos
    add_line(mdl, 'Plant_Interface/2', 'Debug_Export/2', 'autorouting', 'on'); % Angle
    add_line(mdl, 'Sum_Acc/1', 'Debug_Export/3', 'autorouting', 'on'); % Acc
    add_line(mdl, 'Error_Preprocess/1', 'Debug_Export/4', 'autorouting', 'on'); % e_pos
    add_line(mdl, 'Error_Preprocess/3', 'Debug_Export/5', 'autorouting', 'on'); % e_angle
    add_line(mdl, 'Controller_Core/2', 'Debug_Export/6', 'autorouting', 'on'); % LQR raw
    add_line(mdl, 'Controller_Core/3', 'Debug_Export/7', 'autorouting', 'on'); % Fuzzy raw
end

function build_error_preprocess(pathstr)
    Simulink.SubSystem.deleteContents(pathstr);

    add_block('simulink/Sources/In1', [pathstr '/Pos_Ref'], ...
        'Position', [30 30 60 44]);
    add_block('simulink/Sources/In1', [pathstr '/Angle_Ref'], ...
        'Position', [30 70 60 84]);
    add_block('simulink/Sources/In1', [pathstr '/Pos'], ...
        'Position', [30 110 60 124]);
    add_block('simulink/Sources/In1', [pathstr '/Angle'], ...
        'Position', [30 150 60 164]);
    add_block('simulink/Sources/In1', [pathstr '/x_dot'], ...
        'Position', [30 190 60 204]);
    add_block('simulink/Sources/In1', [pathstr '/theta_dot'], ...
        'Position', [30 230 60 244]);

    add_block('simulink/Math Operations/Sum', [pathstr '/Sum_e_pos'], ...
        'Position', [100 22 120 82], ...
        'Inputs', '+-');
    add_block('simulink/Math Operations/Gain', [pathstr '/Gain_de_pos'], ...
        'Position', [100 188 155 212], ...
        'Gain', '-1');

    add_block('simulink/Math Operations/Sum', [pathstr '/Sum_e_angle_raw'], ...
        'Position', [100 112 120 172], ...
        'Inputs', '+-');
    add_block('simulink/Math Operations/Trigonometric Function', [pathstr '/Sin_e_angle'], ...
        'Position', [160 105 220 130], ...
        'Operator', 'sin');
    add_block('simulink/Math Operations/Trigonometric Function', [pathstr '/Cos_e_angle'], ...
        'Position', [160 145 220 170], ...
        'Operator', 'cos');
    add_block('simulink/Math Operations/Trigonometric Function', [pathstr '/WrapToPi'], ...
        'Position', [255 122 325 152], ...
        'Operator', 'atan2');
    add_block('simulink/Math Operations/Gain', [pathstr '/Gain_de_angle'], ...
        'Position', [255 228 310 252], ...
        'Gain', '-1');

    add_block('simulink/Sinks/Out1', [pathstr '/e_pos'], ...
        'Position', [500 28 530 42], ...
        'Port', '1');
    add_block('simulink/Sinks/Out1', [pathstr '/de_pos'], ...
        'Position', [500 58 530 72], ...
        'Port', '2');
    add_block('simulink/Sinks/Out1', [pathstr '/e_angle_wrap'], ...
        'Position', [500 128 530 142], ...
        'Port', '3');
    add_block('simulink/Sinks/Out1', [pathstr '/de_angle'], ...
        'Position', [500 158 530 172], ...
        'Port', '4');

    add_line(pathstr, 'Pos_Ref/1', 'Sum_e_pos/1', 'autorouting', 'on');
    add_line(pathstr, 'Pos/1', 'Sum_e_pos/2', 'autorouting', 'on');
    add_line(pathstr, 'x_dot/1', 'Gain_de_pos/1', 'autorouting', 'on');

    add_line(pathstr, 'Angle_Ref/1', 'Sum_e_angle_raw/1', 'autorouting', 'on');
    add_line(pathstr, 'Angle/1', 'Sum_e_angle_raw/2', 'autorouting', 'on');
    add_line(pathstr, 'Sum_e_angle_raw/1', 'Sin_e_angle/1', 'autorouting', 'on');
    add_line(pathstr, 'Sum_e_angle_raw/1', 'Cos_e_angle/1', 'autorouting', 'on');
    add_line(pathstr, 'Sin_e_angle/1', 'WrapToPi/1', 'autorouting', 'on');
    add_line(pathstr, 'Cos_e_angle/1', 'WrapToPi/2', 'autorouting', 'on');
    add_line(pathstr, 'theta_dot/1', 'Gain_de_angle/1', 'autorouting', 'on');

    add_line(pathstr, 'Sum_e_pos/1', 'e_pos/1', 'autorouting', 'on');
    add_line(pathstr, 'Gain_de_pos/1', 'de_pos/1', 'autorouting', 'on');
    add_line(pathstr, 'WrapToPi/1', 'e_angle_wrap/1', 'autorouting', 'on');
    add_line(pathstr, 'Gain_de_angle/1', 'de_angle/1', 'autorouting', 'on');
end

function build_controller_core(pathstr)
    Simulink.SubSystem.deleteContents(pathstr);

    add_block('simulink/Sources/In1', [pathstr '/e_pos'], ...
        'Position', [30 30 60 44]);
    add_block('simulink/Sources/In1', [pathstr '/de_pos'], ...
        'Position', [30 70 60 84]);
    add_block('simulink/Sources/In1', [pathstr '/e_angle'], ...
        'Position', [30 110 60 124]);
    add_block('simulink/Sources/In1', [pathstr '/de_angle'], ...
        'Position', [30 150 60 164]);

    add_block('simulink/Signal Routing/Mux', [pathstr '/Mux_LQR'], ...
        'Position', [100 42 105 158], ...
        'Inputs', '4');
    add_block('simulink/Math Operations/Gain', [pathstr '/LQR_Controller'], ...
        'Position', [145 60 270 110], ...
        'Gain', '[Kx Kxd Ka Kad]', ...
        'Multiplication', 'Matrix(K*u)');

    add_block('simulink/Ports & Subsystems/Subsystem', [pathstr '/Fuzzy_Controller'], ...
        'Position', [145 145 345 255]);
    build_fuzzy_controller_subsystem([pathstr '/Fuzzy_Controller']);

    add_block('simulink/Sources/Constant', [pathstr '/Controller_Mode'], ...
        'Position', [365 65 400 95], ...
        'Value', 'controller_mode');
    add_block('simulink/Signal Routing/Switch', [pathstr '/Switch_LQR_Fuzzy'], ...
        'Position', [430 100 470 150], ...
        'Criteria', 'u2 >= Threshold', ...
        'Threshold', '0.5');
    add_block('simulink/Discontinuities/Saturation', [pathstr '/Saturation_Acc'], ...
        'Position', [520 108 595 142], ...
        'UpperLimit', 'a_sat', ...
        'LowerLimit', '-a_sat');

    add_block('simulink/Sinks/Out1', [pathstr '/Acc_cmd'], ...
        'Position', [680 118 710 132], ...
        'Port', '1');
    add_block('simulink/Sinks/Out1', [pathstr '/Acc_LQR_raw'], ...
        'Position', [680 58 710 72], ...
        'Port', '2');
    add_block('simulink/Sinks/Out1', [pathstr '/Acc_Fuzzy_raw'], ...
        'Position', [680 188 710 202], ...
        'Port', '3');

    add_line(pathstr, 'e_pos/1', 'Mux_LQR/1', 'autorouting', 'on');
    add_line(pathstr, 'de_pos/1', 'Mux_LQR/2', 'autorouting', 'on');
    add_line(pathstr, 'e_angle/1', 'Mux_LQR/3', 'autorouting', 'on');
    add_line(pathstr, 'de_angle/1', 'Mux_LQR/4', 'autorouting', 'on');
    add_line(pathstr, 'Mux_LQR/1', 'LQR_Controller/1', 'autorouting', 'on');

    add_line(pathstr, 'e_pos/1', 'Fuzzy_Controller/1', 'autorouting', 'on');
    add_line(pathstr, 'de_pos/1', 'Fuzzy_Controller/2', 'autorouting', 'on');
    add_line(pathstr, 'e_angle/1', 'Fuzzy_Controller/3', 'autorouting', 'on');
    add_line(pathstr, 'de_angle/1', 'Fuzzy_Controller/4', 'autorouting', 'on');

    add_line(pathstr, 'Fuzzy_Controller/1', 'Switch_LQR_Fuzzy/1', 'autorouting', 'on');
    add_line(pathstr, 'Controller_Mode/1', 'Switch_LQR_Fuzzy/2', 'autorouting', 'on');
    add_line(pathstr, 'LQR_Controller/1', 'Switch_LQR_Fuzzy/3', 'autorouting', 'on');
    add_line(pathstr, 'Switch_LQR_Fuzzy/1', 'Saturation_Acc/1', 'autorouting', 'on');
    add_line(pathstr, 'Saturation_Acc/1', 'Acc_cmd/1', 'autorouting', 'on');
    add_line(pathstr, 'LQR_Controller/1', 'Acc_LQR_raw/1', 'autorouting', 'on');
    add_line(pathstr, 'Fuzzy_Controller/1', 'Acc_Fuzzy_raw/1', 'autorouting', 'on');
end

function build_fuzzy_controller_subsystem(pathstr)
    Simulink.SubSystem.deleteContents(pathstr);

    add_block('simulink/Sources/In1', [pathstr '/e_pos'], ...
        'Position', [30 30 60 44]);
    add_block('simulink/Sources/In1', [pathstr '/de_pos'], ...
        'Position', [30 70 60 84]);
    add_block('simulink/Sources/In1', [pathstr '/e_angle'], ...
        'Position', [30 110 60 124]);
    add_block('simulink/Sources/In1', [pathstr '/de_angle'], ...
        'Position', [30 150 60 164]);

    add_block('simulink/Signal Routing/Mux', [pathstr '/Mux_Fuzzy'], ...
        'Position', [95 45 100 155], ...
        'Inputs', '4');
    add_block('simulink/Signal Attributes/Signal Specification', [pathstr '/Fuzzy_Input_Vector'], ...
        'Position', [115 83 130 117], ...
        'Dimensions', '4');
    add_block('simulink/User-Defined Functions/MATLAB Fcn', [pathstr '/Fuzzy_MATLAB_Fcn'], ...
        'Position', [155 85 300 115], ...
        'MATLABFcn', 'cart_pendulum_fuzzy_controller(u(1),u(2),u(3),u(4),a_sat)');

    add_block('simulink/Sinks/Out1', [pathstr '/Acc_cmd'], ...
        'Position', [310 92 340 106]);

    add_line(pathstr, 'e_pos/1', 'Mux_Fuzzy/1', 'autorouting', 'on');
    add_line(pathstr, 'de_pos/1', 'Mux_Fuzzy/2', 'autorouting', 'on');
    add_line(pathstr, 'e_angle/1', 'Mux_Fuzzy/3', 'autorouting', 'on');
    add_line(pathstr, 'de_angle/1', 'Mux_Fuzzy/4', 'autorouting', 'on');
    add_line(pathstr, 'Mux_Fuzzy/1', 'Fuzzy_Input_Vector/1', 'autorouting', 'on');
    add_line(pathstr, 'Fuzzy_Input_Vector/1', 'Fuzzy_MATLAB_Fcn/1', 'autorouting', 'on');
    add_line(pathstr, 'Fuzzy_MATLAB_Fcn/1', 'Acc_cmd/1', 'autorouting', 'on');
end

function build_plant_interface(pathstr)
    Simulink.SubSystem.deleteContents(pathstr);

    add_block('simulink/Sources/In1', [pathstr '/Acc'], ...
        'Position', [30 90 60 104]);

    add_block('simulink/Continuous/State-Space', [pathstr '/StateSpace_AccelPlant'], ...
        'Position', [110 60 290 130], ...
        'A', 'A_acc', ...
        'B', 'B_acc', ...
        'C', 'C_acc_state', ...
        'D', 'D_acc_state', ...
        'X0', '[0;0;theta0;0]');

    add_block('simulink/Signal Routing/Demux', [pathstr '/Demux_State'], ...
        'Position', [340 58 345 132], ...
        'Outputs', '4');
    add_block('simulink/Math Operations/Bias', [pathstr '/ThetaSmall_to_Angle'], ...
        'Position', [390 105 470 135], ...
        'Bias', 'pi');

    add_block('simulink/Sinks/Out1', [pathstr '/Pos'], ...
        'Position', [530 70 560 84], ...
        'Port', '1');
    add_block('simulink/Sinks/Out1', [pathstr '/Angle'], ...
        'Position', [530 120 560 134], ...
        'Port', '2');
    add_block('simulink/Sinks/Out1', [pathstr '/x_dot'], ...
        'Position', [530 170 560 184], ...
        'Port', '3');
    add_block('simulink/Sinks/Out1', [pathstr '/theta_dot'], ...
        'Position', [530 220 560 234], ...
        'Port', '4');

    add_line(pathstr, 'Acc/1', 'StateSpace_AccelPlant/1', 'autorouting', 'on');
    add_line(pathstr, 'StateSpace_AccelPlant/1', 'Demux_State/1', 'autorouting', 'on');
    add_line(pathstr, 'Demux_State/1', 'Pos/1', 'autorouting', 'on');
    add_line(pathstr, 'Demux_State/2', 'x_dot/1', 'autorouting', 'on');
    add_line(pathstr, 'Demux_State/3', 'ThetaSmall_to_Angle/1', 'autorouting', 'on');
    add_line(pathstr, 'ThetaSmall_to_Angle/1', 'Angle/1', 'autorouting', 'on');
    add_line(pathstr, 'Demux_State/4', 'theta_dot/1', 'autorouting', 'on');
end

function build_debug_export(pathstr)
    Simulink.SubSystem.deleteContents(pathstr);

    add_block('simulink/Sources/In1', [pathstr '/Pos'], ...
        'Position', [25 30 55 44], ...
        'Port', '1');
    add_block('simulink/Sources/In1', [pathstr '/Angle'], ...
        'Position', [25 60 55 74], ...
        'Port', '2');
    add_block('simulink/Sources/In1', [pathstr '/Acc'], ...
        'Position', [25 90 55 104], ...
        'Port', '3');
    add_block('simulink/Sources/In1', [pathstr '/e_pos'], ...
        'Position', [25 120 55 134], ...
        'Port', '4');
    add_block('simulink/Sources/In1', [pathstr '/e_angle'], ...
        'Position', [25 150 55 164], ...
        'Port', '5');
    add_block('simulink/Sources/In1', [pathstr '/Acc_LQR_raw'], ...
        'Position', [25 180 55 194], ...
        'Port', '6');
    add_block('simulink/Sources/In1', [pathstr '/Acc_Fuzzy_raw'], ...
        'Position', [25 210 55 224], ...
        'Port', '7');

    add_debug_to_workspace(pathstr, 'ToWs_Pos', 'dbg_pos', [110 25 220 50]);
    add_debug_to_workspace(pathstr, 'ToWs_Angle', 'dbg_angle', [110 55 220 80]);
    add_debug_to_workspace(pathstr, 'ToWs_Acc', 'dbg_acc', [110 85 220 110]);
    add_debug_to_workspace(pathstr, 'ToWs_e_pos', 'dbg_e_pos', [110 115 220 140]);
    add_debug_to_workspace(pathstr, 'ToWs_e_angle', 'dbg_e_angle', [110 145 220 170]);
    add_debug_to_workspace(pathstr, 'ToWs_Acc_LQR_raw', 'dbg_acc_lqr_raw', [110 175 220 200]);
    add_debug_to_workspace(pathstr, 'ToWs_Acc_Fuzzy_raw', 'dbg_acc_fuzzy_raw', [110 205 220 230]);

    add_line(pathstr, 'Pos/1', 'ToWs_Pos/1', 'autorouting', 'on');
    add_line(pathstr, 'Angle/1', 'ToWs_Angle/1', 'autorouting', 'on');
    add_line(pathstr, 'Acc/1', 'ToWs_Acc/1', 'autorouting', 'on');
    add_line(pathstr, 'e_pos/1', 'ToWs_e_pos/1', 'autorouting', 'on');
    add_line(pathstr, 'e_angle/1', 'ToWs_e_angle/1', 'autorouting', 'on');
    add_line(pathstr, 'Acc_LQR_raw/1', 'ToWs_Acc_LQR_raw/1', 'autorouting', 'on');
    add_line(pathstr, 'Acc_Fuzzy_raw/1', 'ToWs_Acc_Fuzzy_raw/1', 'autorouting', 'on');
end

function add_debug_to_workspace(pathstr, block_name, var_name, position)
    add_block('simulink/Sinks/To Workspace', [pathstr '/' block_name], ...
        'Position', position, ...
        'VariableName', var_name, ...
        'SaveFormat', 'StructureWithTime');
end
