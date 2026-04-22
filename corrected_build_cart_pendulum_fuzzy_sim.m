function corrected_build_cart_pendulum_fuzzy_sim()
% corrected_build_cart_pendulum_fuzzy_sim
% 修正版：先构建子系统端口，再做顶层连线，避免“Controller/2 无效”错误。

    mdl = 'cart_pendulum_fuzzy_sim';

    if bdIsLoaded(mdl)
        close_system(mdl, 0);
    end
    if exist([mdl '.slx'], 'file')
        delete([mdl '.slx']);
    end

    % ===== 参数 =====
    A_force = [0,          1,         0,      0; ...
               0, -0.0883167,  0.629317,      0; ...
               0,          0,         0,      1; ...
               0,  -0.235655,   27.8285,      0];
    B_force = [0; 0.883167; 0; 2.35655];
    C_force = [1 0 0 0; 0 0 1 0];
    D_force = [0; 0];

    A_acc = [0, 1,   0, 0; ...
             0, 0,   0, 0; ...
             0, 0,   0, 1; ...
             0, 0, 29.4, 0];
    B_acc = [0; 1; 0; 3];
    C_acc_state = eye(4);
    D_acc_state = zeros(4,1);

    Kx   = -31.623;
    Kxd  = -20.151;
    Ka   =  72.718;
    Kad  =  13.155;

    x_ref_step = 0.02;
    x_ref_step_time = 1.0;
    a_sat = 2.0;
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
    assignin('base', 'Kx', Kx);
    assignin('base', 'Kxd', Kxd);
    assignin('base', 'Ka', Ka);
    assignin('base', 'Kad', Kad);
    assignin('base', 'x_ref_step', x_ref_step);
    assignin('base', 'x_ref_step_time', x_ref_step_time);
    assignin('base', 'a_sat', a_sat);
    assignin('base', 'theta0', theta0);

    % ===== 新建模型 =====
    new_system(mdl);
    open_system(mdl);

    set_param(mdl, 'Solver', 'ode45', 'StopTime', '10');

    add_block('simulink/Sources/Step', [mdl '/Step_x_ref'], ...
        'Position', [40 80 100 110], 'Time', 'x_ref_step_time', ...
        'Before', '0', 'After', 'x_ref_step');

    add_block('simulink/Ports & Subsystems/Subsystem', [mdl '/Controller'], ...
        'Position', [180 35 520 240]);
    add_block('simulink/Ports & Subsystems/Subsystem', [mdl '/Plant_Accel_Input'], ...
        'Position', [620 35 920 250]);

    % 先构建子系统，确保端口存在
    build_plant_subsystem(mdl);
    build_controller_subsystem(mdl);

    add_block('simulink/Signal Routing/Mux', [mdl '/Mux_Scope'], ...
        'Position', [1030 70 1035 200], 'Inputs', '4');
    add_block('simulink/Sinks/Scope', [mdl '/Scope_Main'], ...
        'Position', [1080 65 1240 205]);

    add_block('simulink/Sinks/To Workspace', [mdl '/ToWs_x'], ...
        'Position', [1080 230 1170 260], 'VariableName', 'x_out', ...
        'SaveFormat', 'StructureWithTime');
    add_block('simulink/Sinks/To Workspace', [mdl '/ToWs_theta_abs'], ...
        'Position', [1080 270 1170 300], 'VariableName', 'theta_abs_out', ...
        'SaveFormat', 'StructureWithTime');
    add_block('simulink/Sinks/To Workspace', [mdl '/ToWs_a_cmd'], ...
        'Position', [1080 310 1170 340], 'VariableName', 'a_cmd_out', ...
        'SaveFormat', 'StructureWithTime');

    % 顶层连线
    add_line(mdl, 'Step_x_ref/1', 'Controller/1', 'autorouting', 'on');
    add_line(mdl, 'Controller/1', 'Plant_Accel_Input/1', 'autorouting', 'on');

    add_line(mdl, 'Plant_Accel_Input/1', 'Controller/2', 'autorouting', 'on');
    add_line(mdl, 'Plant_Accel_Input/2', 'Controller/3', 'autorouting', 'on');
    add_line(mdl, 'Plant_Accel_Input/3', 'Controller/4', 'autorouting', 'on');
    add_line(mdl, 'Plant_Accel_Input/4', 'Controller/5', 'autorouting', 'on');

    add_line(mdl, 'Plant_Accel_Input/1', 'Mux_Scope/1', 'autorouting', 'on');
    add_line(mdl, 'Plant_Accel_Input/5', 'Mux_Scope/2', 'autorouting', 'on');
    add_line(mdl, 'Plant_Accel_Input/3', 'Mux_Scope/3', 'autorouting', 'on');
    add_line(mdl, 'Controller/1', 'Mux_Scope/4', 'autorouting', 'on');

    add_line(mdl, 'Mux_Scope/1', 'Scope_Main/1', 'autorouting', 'on');
    add_line(mdl, 'Plant_Accel_Input/1', 'ToWs_x/1', 'autorouting', 'on');
    add_line(mdl, 'Plant_Accel_Input/5', 'ToWs_theta_abs/1', 'autorouting', 'on');
    add_line(mdl, 'Controller/1', 'ToWs_a_cmd/1', 'autorouting', 'on');

    save_system(mdl);
    open_system(mdl);
    disp('已生成修正版模型: cart_pendulum_fuzzy_sim.slx');
end

function build_plant_subsystem(mdl)
    plant = [mdl '/Plant_Accel_Input'];
    Simulink.SubSystem.deleteContents(plant);

    add_block('simulink/Sources/In1', [plant '/a_cmd'], 'Position', [35 88 65 102]);
    add_block('simulink/Continuous/State-Space', [plant '/StateSpace_Accel'], ...
        'Position', [110 60 280 130], 'A', 'A_acc', 'B', 'B_acc', ...
        'C', 'C_acc_state', 'D', 'D_acc_state', 'X0', '[0;0;theta0;0]');
    add_block('simulink/Signal Routing/Demux', [plant '/Demux_state'], ...
        'Position', [330 58 335 132], 'Outputs', '4');
    add_block('simulink/Math Operations/Bias', [plant '/Add_pi'], ...
        'Position', [390 140 455 170], 'Bias', 'pi');
    add_block('simulink/Sinks/Out1', [plant '/x'], 'Position', [520 30 550 44]);
    add_block('simulink/Sinks/Out1', [plant '/xdot'], 'Position', [520 70 550 84]);
    add_block('simulink/Sinks/Out1', [plant '/theta_small'], 'Position', [520 110 550 124]);
    add_block('simulink/Sinks/Out1', [plant '/thetadot'], 'Position', [520 150 550 164]);
    add_block('simulink/Sinks/Out1', [plant '/theta_abs'], 'Position', [520 190 550 204]);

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
    Simulink.SubSystem.deleteContents(ctrl);

    add_block('simulink/Sources/In1', [ctrl '/x_ref'], 'Position', [30 30 60 44]);
    add_block('simulink/Sources/In1', [ctrl '/x'], 'Position', [30 70 60 84]);
    add_block('simulink/Sources/In1', [ctrl '/xdot'], 'Position', [30 110 60 124]);
    add_block('simulink/Sources/In1', [ctrl '/theta_small'], 'Position', [30 150 60 164]);
    add_block('simulink/Sources/In1', [ctrl '/thetadot'], 'Position', [30 190 60 204]);

    add_block('simulink/Math Operations/Sum', [ctrl '/Sum_ex'], ...
        'Position', [100 28 120 86], 'Inputs', '+-');
    add_block('simulink/Math Operations/Gain', [ctrl '/Gain_dex'], ...
        'Position', [100 105 150 129], 'Gain', '-1');
    add_block('simulink/Math Operations/Gain', [ctrl '/Gain_etheta'], ...
        'Position', [100 145 150 169], 'Gain', '-1');
    add_block('simulink/Math Operations/Gain', [ctrl '/Gain_detheta'], ...
        'Position', [100 185 150 209], 'Gain', '-1');

    add_block('simulink/Signal Routing/Mux', [ctrl '/Mux_LQR'], ...
        'Position', [190 55 195 185], 'Inputs', '4');
    add_block('simulink/Math Operations/Gain', [ctrl '/LQR_from_screenshot'], ...
        'Position', [235 95 335 145], 'Gain', '[Kx Kxd Ka Kad]', ...
        'Multiplication', 'Matrix(K*u)');

    add_block('simulink/Ports & Subsystems/Subsystem', [ctrl '/Fuzzy_Controller'], ...
        'Position', [235 170 395 260]);
    build_fuzzy_stub(ctrl);

    add_block('simulink/Signal Routing/Manual Switch', [ctrl '/Switch_LQR_Fuzzy'], ...
        'Position', [445 130 475 160]);
    add_block('simulink/Discontinuities/Saturation', [ctrl '/Saturation_a'], ...
        'Position', [520 128 585 162], 'UpperLimit', 'a_sat', 'LowerLimit', '-a_sat');
    add_block('simulink/Sinks/Out1', [ctrl '/a_cmd'], 'Position', [640 138 670 152]);

    add_line(ctrl, 'x_ref/1', 'Sum_ex/1', 'autorouting', 'on');
    add_line(ctrl, 'x/1', 'Sum_ex/2', 'autorouting', 'on');
    add_line(ctrl, 'xdot/1', 'Gain_dex/1', 'autorouting', 'on');
    add_line(ctrl, 'theta_small/1', 'Gain_etheta/1', 'autorouting', 'on');
    add_line(ctrl, 'thetadot/1', 'Gain_detheta/1', 'autorouting', 'on');

    add_line(ctrl, 'Sum_ex/1', 'Mux_LQR/1', 'autorouting', 'on');
    add_line(ctrl, 'Gain_dex/1', 'Mux_LQR/2', 'autorouting', 'on');
    add_line(ctrl, 'Gain_etheta/1', 'Mux_LQR/3', 'autorouting', 'on');
    add_line(ctrl, 'Gain_detheta/1', 'Mux_LQR/4', 'autorouting', 'on');
    add_line(ctrl, 'Mux_LQR/1', 'LQR_from_screenshot/1', 'autorouting', 'on');

    add_line(ctrl, 'Sum_ex/1', 'Fuzzy_Controller/1', 'autorouting', 'on');
    add_line(ctrl, 'Gain_dex/1', 'Fuzzy_Controller/2', 'autorouting', 'on');
    add_line(ctrl, 'Gain_etheta/1', 'Fuzzy_Controller/3', 'autorouting', 'on');
    add_line(ctrl, 'Gain_detheta/1', 'Fuzzy_Controller/4', 'autorouting', 'on');

    add_line(ctrl, 'LQR_from_screenshot/1', 'Switch_LQR_Fuzzy/1', 'autorouting', 'on');
    add_line(ctrl, 'Fuzzy_Controller/1', 'Switch_LQR_Fuzzy/2', 'autorouting', 'on');
    add_line(ctrl, 'Switch_LQR_Fuzzy/1', 'Saturation_a/1', 'autorouting', 'on');
    add_line(ctrl, 'Saturation_a/1', 'a_cmd/1', 'autorouting', 'on');
end

function build_fuzzy_stub(ctrl)
    fuzzy = [ctrl '/Fuzzy_Controller'];
    Simulink.SubSystem.deleteContents(fuzzy);
    add_block('simulink/Sources/In1', [fuzzy '/e_x'], 'Position', [30 30 60 44]);
    add_block('simulink/Sources/In1', [fuzzy '/de_x'], 'Position', [30 70 60 84]);
    add_block('simulink/Sources/In1', [fuzzy '/e_theta'], 'Position', [30 110 60 124]);
    add_block('simulink/Sources/In1', [fuzzy '/de_theta'], 'Position', [30 150 60 164]);
    add_block('simulink/Sources/Constant', [fuzzy '/TODO_replace_with_fuzzy'], ...
        'Position', [120 85 190 115], 'Value', '0');
    add_block('simulink/Sinks/Out1', [fuzzy '/a_cmd'], 'Position', [320 92 350 106]);
    add_line(fuzzy, 'TODO_replace_with_fuzzy/1', 'a_cmd/1', 'autorouting', 'on');
end
