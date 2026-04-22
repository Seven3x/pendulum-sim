function one_click_export_for_codex()
% one_click_export_for_codex
% 一键完成：
% 1) 生成/刷新 Simulink 模型
% 2) 运行仿真
% 3) 导出 sim_debug_dump.mat
% 4) 在命令行打印摘要
% 5) 生成 sim_debug_summary.txt，便于直接发给 Codex

    output_mat = 'sim_debug_dump.mat';
    output_txt = 'sim_debug_summary.txt';

    run_cart_pendulum_fuzzy_sim_and_export('OutputFile', output_mat);

    vars = { ...
        'dbg_pos', ...
        'dbg_angle', ...
        'dbg_acc', ...
        'dbg_e_pos', ...
        'dbg_e_angle', ...
        'dbg_acc_lqr_raw', ...
        'dbg_acc_fuzzy_raw'};

    fid = fopen(output_txt, 'w');
    if fid < 0
        error('无法创建摘要文件: %s', output_txt);
    end

    cleaner = onCleanup(@() fclose(fid));

    header = sprintf('Debug export summary generated at %s\nMAT file: %s\n\n', ...
        datestr(now, 'yyyy-mm-dd HH:MM:SS'), output_mat);
    fprintf('%s', header);
    fprintf(fid, '%s', header);

    for i = 1:numel(vars)
        name = vars{i};
        if ~evalin('base', sprintf('exist(''%s'', ''var'')', name))
            line = sprintf('MISSING %s\n', name);
            fprintf('%s', line);
            fprintf(fid, '%s', line);
            continue;
        end

        s = evalin('base', name);
        block = format_signal_summary(name, s);
        fprintf('%s', block);
        fprintf(fid, '%s', block);
    end

    footer = sprintf('\n已导出:\n- %s\n- %s\n', output_mat, output_txt);
    fprintf('%s', footer);
    fprintf(fid, '%s', footer);
end

function txt = format_signal_summary(name, s)
    t = s.time(:);
    v = s.signals.values(:);

    n_preview = min(10, numel(v));
    preview = sprintf('%.6g ', v(1:n_preview));
    preview = strtrim(preview);

    txt = sprintf([ ...
        'VAR %s\n' ...
        'len = %d, t0 = %.6g, t1 = %.6g\n' ...
        'min = %.6g, max = %.6g, first = %.6g, last = %.6g\n' ...
        'preview = [%s]\n\n'], ...
        name, numel(t), t(1), t(end), min(v), max(v), v(1), v(end), preview);
end
