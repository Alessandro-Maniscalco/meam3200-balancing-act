function summary = plot_runs(logDir)
% Plot recorded samples and list which powered runs completed.
if nargin < 1
    logDir = fullfile(fileparts(mfilename('fullpath')), 'logs');
end
files = dir(fullfile(logDir, '*.csv'));
files(strcmp({files.name}, 'run_summary.csv')) = [];
assert(~isempty(files), 'No run CSVs in hardware/logs.');
summary = table('Size',[0 11], ...
    'VariableTypes', ["string" "string" "logical" "double" "double" "double" ...
                      "double" "double" "double" "double" "double"], ...
    'VariableNames', ["run" "status" "powered" "Kp" "Ki" "Kd" ...
                      "samples" "peak_error_deg" "final_2s_bias_deg" ...
                      "stay_within_1deg_s" "limited_pct"]);
for j = 1:numel(files)
    path = string(fullfile(files(j).folder, files(j).name));
    x = readtable(path);
    metaPath = replace(path, ".csv", ".json");
    s = struct('status',"unknown", 'powered',false, 'gains',[NaN NaN NaN]);
    if isfile(metaPath)
        saved = jsondecode(fileread(metaPath));
        s.powered = saved.powered;
        s.gains = saved.gains(:).';
        if isfield(saved, 'status')
            s.status = string(saved.status);
            if s.status == "complete" && saved.sample_count ~= height(x)
                s.status = "sample count mismatch";
            end
        end
    end
    if isempty(x)
        summary(end+1,:) = {string(files(j).name), s.status, s.powered, ...
            s.gains(1), s.gains(2), s.gains(3), 0, NaN, NaN, NaN, NaN};
        continue
    end
    fig = figure('Color','w','Visible','off','Position',[50 50 1000 900]);
    figCleanup = onCleanup(@() close(fig));
    tiledlayout(5,1);
    nexttile;
    plot(x.time_s, x.theta_deg, x.time_s, x.ref_deg, '--');
    ylabel('Angle (deg)'); grid on;
    title(string(files(j).name) + " | " + s.status, 'Interpreter','none');
    nexttile; plot(x.time_s, x.omega_rad_s); ylabel('Rate (rad/s)'); grid on;
    nexttile; plot(x.time_s, x.throttle_us); ylabel('PWM (us)'); grid on;
    nexttile; plot(x.time_s, x.pid_output_us); ylabel('PID (us)'); grid on;
    nexttile;
    if any(isfinite(x.motor_current_A))
        plot(x.time_s, x.motor_current_A); ylabel('Motor current (A)'); grid on;
    else
        axis off; text(.02,.5,'Motor current not measured');
    end
    xlabel('Elapsed time (s)');
    exportgraphics(fig, replace(path, ".csv", ".png"), Resolution=170);
    clear figCleanup
    err = x.theta_deg - x.ref_deg;
    tail = x.time_s >= x.time_s(end) - 2;
    lastOutside = find(abs(err) > 1, 1, 'last');
    settle = NaN;
    if isempty(lastOutside)
        settle = x.time_s(1);
    elseif lastOutside < height(x)
        settle = x.time_s(lastOutside+1);
    end
    summary(end+1,:) = {string(files(j).name), s.status, s.powered, ...
        s.gains(1), s.gains(2), s.gains(3), height(x), max(abs(err)), ...
        mean(err(tail)), settle, 100*mean(x.limited)};
end
writetable(summary, fullfile(logDir, 'run_summary.csv'));
disp(summary);
end
