function run_cart_pendulum_fuzzy_sim_and_export(varargin)
% run_cart_pendulum_fuzzy_sim_and_export
% 一键完成：
% 1) 生成/刷新 Simulink 模型
% 2) 运行仿真
% 3) 将调试变量保存为 sim_debug_dump.mat
%
% 用法：
%   run_cart_pendulum_fuzzy_sim_and_export
%   run_cart_pendulum_fuzzy_sim_and_export('OutputFile', 'my_dump.mat')

    p = inputParser;
    addParameter(p, 'OutputFile', 'sim_debug_dump.mat', @(x)ischar(x) || isstring(x));
    parse(p, varargin{:});
    output_file = char(p.Results.OutputFile);

    mdl = 'cart_pendulum_fuzzy_sim';

    % 强制清理函数与模型缓存，避免 Simulink 继续使用旧版控制器函数。
    if bdIsLoaded(mdl)
        close_system(mdl, 0);
    end
    clear(mdl);
    clear build_cart_pendulum_fuzzy_sim;
    clear cart_pendulum_fuzzy_controller;
    clear functions;

    build_cart_pendulum_fuzzy_sim();

    % 运行仿真。函数环境下 To Workspace 变量常会进入 simOut，
    % 不能假设它们一定直接写到 base workspace。
    sim_out = sim(mdl, 'ReturnWorkspaceOutputs', 'on');

    required_vars = { ...
        'dbg_pos', ...
        'dbg_angle', ...
        'dbg_acc', ...
        'dbg_e_pos', ...
        'dbg_e_angle', ...
        'dbg_acc_lqr_raw', ...
        'dbg_acc_fuzzy_raw'};

    missing = {};
    for k = 1:numel(required_vars)
        name = required_vars{k};
        value = [];
        found = false;

        if is_simout_var_available(sim_out, name)
            value = sim_out.get(name);
            found = true;
        elseif evalin('base', sprintf('exist(''%s'', ''var'')', name))
            value = evalin('base', name);
            found = true;
        end

        if found
            assignin('base', name, value);
        else
            missing{end+1} = name; %#ok<AGROW>
        end
    end

    if ~isempty(missing)
        error('仿真已运行，但以下调试变量未出现在 base workspace: %s', strjoin(missing, ', '));
    end

    save_cmd = sprintf([ ...
        'save(''%s'', ''dbg_pos'', ''dbg_angle'', ''dbg_acc'', ''dbg_e_pos'', ' ...
        '''dbg_e_angle'', ''dbg_acc_lqr_raw'', ''dbg_acc_fuzzy_raw'')'], ...
        escape_single_quotes(output_file));
    evalin('base', save_cmd);

    fprintf('已运行仿真并导出调试数据: %s\n', output_file);
end

function out = escape_single_quotes(in)
    out = strrep(in, '''', '''''');
end

function tf = is_simout_var_available(sim_out, name)
    tf = false;
    try
        sim_out.get(name);
        tf = true;
    catch
        tf = false;
    end
end
