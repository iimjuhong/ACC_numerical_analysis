%% =========================================================
%  Task2_yaw_diff.m
%  Task 2-(1): AngleHeading Numerical Differentiation → AngRateZ Estimation
%  7 Differentiation Methods Comparison 
%  =========================================================
%  ※ Please run Task1_main.m first.
%  =========================================================

fprintf('\n=== [Task2-Diff] AngleHeading Numerical Differentiation vs AngRateZ ===\n');

%% ── Prerequisite Checks ────────────────────────────────────────
if ~exist('t','var') || ~exist('dt','var')
    error('Please run Task1_main.m first.');
end

%% ── 1. Load Raw Data (Fetching only yaw_imu from Task1_main) ──
data2 = load('testset1.mat','AngleHeading');
ang_hdg_deg = data2.AngleHeading(:);   % [deg], 0~360
ang_hdg_deg = ang_hdg_deg(1:N);

% Yaw sensor reference value (AngRateZ, [deg/s])
ref_yaw = yaw_imu;   % Fetched from Task1_main

%% ── 2. AngleHeading 360° Unwrap + Preprocessing ───────────────
%   GPS heading causes discontinuities at the 360°↔0° boundary → unwrap is essential
%   GPS heading at low speeds is physically unreliable. However, deleting the time will
%   skew the actual path time axis, so treat as NaN and interpolate based on the time axis instead of removing.
ang_hdg_rad   = deg2rad(ang_hdg_deg);
ang_hdg_unwrap_raw = rad2deg(unwrap(ang_hdg_rad));

% Mark low speed sections and large heading jump sections as low-reliability sections
raw_hdg_rate = [0; diff(ang_hdg_unwrap_raw)] / dt;
low_speed_hdg_mask = spd2d < 3.0;
jump_hdg_mask = abs(raw_hdg_rate) > 80;   % GPS heading jump candidate [deg/s]
invalid_hdg_mask = low_speed_hdg_mask | jump_hdg_mask | ~isfinite(ang_hdg_unwrap_raw);

ang_hdg_unwrap = ang_hdg_unwrap_raw;
ang_hdg_unwrap(invalid_hdg_mask) = NaN;
valid_hdg_idx = find(isfinite(ang_hdg_unwrap));
if numel(valid_hdg_idx) >= 2
    % Linearly interpolate low-reliability sections while keeping the time axis. Connect endpoints via extrapolation.
    ang_hdg_unwrap = interp1(t(valid_hdg_idx), ang_hdg_unwrap(valid_hdg_idx), t, 'linear', 'extrap');
else
    warning('Insufficient valid AngleHeading samples. Using raw unwrap values.');
    ang_hdg_unwrap = ang_hdg_unwrap_raw;
end

% Mild preprocessing before differentiation: smooth out momentary jumps + reduce differentiation noise
ang_hdg_unwrap = movmedian(ang_hdg_unwrap, 5, 'omitnan');
ang_hdg_unwrap = movmean(ang_hdg_unwrap, 11, 'omitnan');

fprintf('AngleHeading before unwrap range: [%.2f, %.2f] deg\n', min(ang_hdg_deg), max(ang_hdg_deg));
fprintf('AngleHeading after unwrap raw range: [%.2f, %.2f] deg\n', min(ang_hdg_unwrap_raw), max(ang_hdg_unwrap_raw));
fprintf('AngleHeading preprocessing exclusion candidates: %.1f%% (%d/%d samples, time axis maintained via interpolation)\n', ...
    100*sum(invalid_hdg_mask)/N, sum(invalid_hdg_mask), N);

%% ── 3. Apply 7 Numerical Differentiation Methods ──────────────────────────

% ─ ① Forward 2-pt: O(Δt) ────────────────────────────────
yaw_f2 = zeros(N,1);
for i = 1:N-1
    yaw_f2(i) = (ang_hdg_unwrap(i+1) - ang_hdg_unwrap(i)) / dt;
end
yaw_f2(N) = yaw_f2(N-1);

% ─ ② Forward 3-pt: O(Δt²) ───────────────────────────────
yaw_f3 = zeros(N,1);
for i = 1:N-2
    yaw_f3(i) = (-3*ang_hdg_unwrap(i) + 4*ang_hdg_unwrap(i+1) - ang_hdg_unwrap(i+2)) / (2*dt);
end
yaw_f3(N-1) = (ang_hdg_unwrap(N) - ang_hdg_unwrap(N-1)) / dt;   % Boundary: forward 2-pt
yaw_f3(N)   = yaw_f3(N-1);

% ─ ③ Backward 2-pt: O(Δt) ───────────────────────────────
yaw_b2 = zeros(N,1);
yaw_b2(1) = yaw_f2(1);
for i = 2:N
    yaw_b2(i) = (ang_hdg_unwrap(i) - ang_hdg_unwrap(i-1)) / dt;
end

% ─ ④ Backward 3-pt: O(Δt²) ──────────────────────────────
yaw_b3 = zeros(N,1);
yaw_b3(1) = yaw_f2(1);
yaw_b3(2) = (ang_hdg_unwrap(2) - ang_hdg_unwrap(1)) / dt;   % Boundary: backward 2-pt
for i = 3:N
    yaw_b3(i) = (3*ang_hdg_unwrap(i) - 4*ang_hdg_unwrap(i-1) + ang_hdg_unwrap(i-2)) / (2*dt);
end

% ─ ⑤ Central 2-pt: O(Δt²) ───────────────────────────────
yaw_c2 = zeros(N,1);
yaw_c2(1)   = yaw_f2(1);
yaw_c2(end) = yaw_b2(end);
for i = 2:N-1
    yaw_c2(i) = (ang_hdg_unwrap(i+1) - ang_hdg_unwrap(i-1)) / (2*dt);
end

% ─ ⑥ Central 4-pt: O(Δt⁴) (5-point stencil) ─────────────────
yaw_c4 = zeros(N,1);
yaw_c4(1)     = yaw_f2(1);
yaw_c4(2)     = yaw_c2(2);
yaw_c4(N-1)   = yaw_c2(N-1);
yaw_c4(N)     = yaw_b2(N);
for i = 3:N-2
    yaw_c4(i) = (-ang_hdg_unwrap(i+2) + 8*ang_hdg_unwrap(i+1) ...
                 - 8*ang_hdg_unwrap(i-1) + ang_hdg_unwrap(i-2)) / (12*dt);
end

% ─ ⑦ Richardson: O(Δt⁴) (Central difference extrapolation (4*D(h)-D(2h))/3) ─
yaw_rich = zeros(N,1);
yaw_rich(1)   = yaw_f2(1);
yaw_rich(2)   = yaw_c2(2);
yaw_rich(N-1) = yaw_c2(N-1);
yaw_rich(N)   = yaw_b2(N);
for i = 3:N-2
    D_h  = (ang_hdg_unwrap(i+1) - ang_hdg_unwrap(i-1)) / (2*dt);   % step h
    D_2h = (ang_hdg_unwrap(i+2) - ang_hdg_unwrap(i-2)) / (4*dt);   % step 2h
    yaw_rich(i) = (4*D_h - D_2h) / 3;
end

%% ── 4. Set Evaluation Mask ────────────────────────────────────
%   - GPS heading is meaningless when stopped → Only evaluate moving sections
%   - Heading jumps may occur immediately after GPS valid start → exclude 5 seconds
%   - Instead of judging total spikes by yaw_f2 alone like before,
%     apply a separate method_mask for each differentiation method in step 5 error analysis.

gps_start_idx = find(spd2d > 1.0, 1, 'first');
if isempty(gps_start_idx)
    gps_start_idx = 1;
end

stable_start_idx = min(N, gps_start_idx + round(5/dt));
stable_gps_mask = false(N,1);
stable_gps_mask(stable_start_idx:end) = true;

move_mask = spd2d > 3.0;   % [Modified] Exclude unstable low-speed GPS heading sections
ref_mask  = abs(ref_yaw) < 25;
base_eval_mask = stable_gps_mask & move_mask & ref_mask;

fprintf('Basic eval mask (GPS stable + moving + ref yaw normal): %.1f%% (%d/%d samples)\n', ...
    100*sum(base_eval_mask)/N, sum(base_eval_mask), N);

%% ── 5. Error Analysis ─────────────────────────────────────────
yaw_diff_list   = {yaw_f2, yaw_f3, yaw_b2, yaw_b3, yaw_c2, yaw_c4, yaw_rich};
yaw_diff_labels = {'Forward 2-pt','Forward 3-pt','Backward 2-pt','Backward 3-pt', ...
                   'Central 2-pt','Central 4-pt','Richardson'};
n_methods = 7;

fprintf('\n--- AngleHeading Diff vs AngRateZ (IMU) ---\n');
fprintf('%-16s %12s %12s %12s %14s %10s\n','Method','RMSE [deg/s]','MAE [deg/s]','MaxAbs','FinalAbsErr','ValidN');
fprintf('%s\n', repmat('-',1,82));
rmse_diff   = zeros(1,n_methods);
mae_diff    = zeros(1,n_methods);
maxabs_diff = zeros(1,n_methods);
final_diff  = zeros(1,n_methods);
eval_mask_each = cell(1,n_methods);   % [Modified] Store evaluation masks for each differentiation method

for m = 1:n_methods
    y = yaw_diff_list{m};

    % [Modified] Remove own spikes separately for each differentiation method
    %  - abs(y) < 30        : Remove non-physically large yaw rates
    %  - abs(y-ref_yaw)<30  : Remove points with abnormally large differences from the reference
    method_mask = base_eval_mask ...
                & isfinite(y) ...
                & abs(y) < 30 ...
                & abs(y - ref_yaw) < 30;

    eval_mask_each{m} = method_mask;
    err = y(method_mask) - ref_yaw(method_mask);

    if isempty(err)
        rmse_diff(m)   = NaN;
        mae_diff(m)    = NaN;
        maxabs_diff(m) = NaN;
        final_diff(m)  = NaN;
        validN = 0;
    else
        rmse_diff(m)   = sqrt(mean(err.^2));
        mae_diff(m)    = mean(abs(err));
        maxabs_diff(m) = max(abs(err));
        valid_idx = find(method_mask);
        final_diff(m)  = abs(y(valid_idx(end)) - ref_yaw(valid_idx(end)));
        validN = numel(err);
    end

    fprintf('%-16s %12.4f %12.4f %12.4f %14.4f %10d\n', yaw_diff_labels{m}, ...
            rmse_diff(m), mae_diff(m), maxabs_diff(m), final_diff(m), validN);
end

rmse_for_select = rmse_diff;
rmse_for_select(isnan(rmse_for_select)) = inf;
[~, best_diff_idx] = min(rmse_for_select);
fprintf('\nOptimal Differentiation Method: %s (RMSE = %.4f deg/s)\n', yaw_diff_labels{best_diff_idx}, rmse_diff(best_diff_idx));

% ★ Save the optimal differentiation result to the workspace (Used in Task2_yaw_advanced/Task3)
yaw_diff_best        = yaw_diff_list{best_diff_idx};
yaw_diff_best_label  = yaw_diff_labels{best_diff_idx};
yaw_diff_best_rmse   = rmse_diff(best_diff_idx);

%% ── 6. Visualization ─────────────────────────────────────────────
colors_yd = {'#E74C3C','#F39C12','#F1C40F','#2ECC71','#3498DB','#2980B9','#8E44AD'};
t_min = t / 60;
% ─ Plot 1: Full Range Comparison + Error Time Series ─
% For presentation readability, display only the best/worst differentiation methods based on average error in the time series.
% Quantitative comparisons of all 7 methods can be seen in the Error Metrics bar chart.
rmse_tmp = rmse_diff;
rmse_tmp(~isfinite(rmse_tmp)) = NaN;
[~, show_best_idx]  = min(rmse_tmp);
[~, show_worst_idx] = max(rmse_tmp);
show_idx_diff = unique([show_best_idx, show_worst_idx], 'stable');
if numel(show_idx_diff) < 2
    show_idx_diff = [best_diff_idx, 2];  % fallback
end

figure('Name','[T2-D] AngleHeading Differentiation Comparison','Position',[100 100 1350 700]);
subplot(2,1,1); hold on;
plot(t_min, ref_yaw, 'k-', 'LineWidth', 1.5, 'DisplayName','AngRateZ (IMU)');
for ii = 1:length(show_idx_diff)
    m = show_idx_diff(ii);
    y_plot = yaw_diff_list{m};

    % In the top time series, do not trim with the evaluation mask to show the overall trend,
    % but hide physically impossible extreme spikes.
    y_plot(abs(y_plot) > 30) = NaN;

    plot(t_min, y_plot, 'Color', hex2rgb_t2(colors_yd{m}), 'LineWidth', 0.9, ...
         'DisplayName', sprintf('%s (RMSE=%.3f)', yaw_diff_labels{m}, rmse_diff(m)));
end
hold off;
ylabel('Yaw Rate [deg/s]'); ylim([-20 20]);
title(sprintf('AngleHeading Differentiation Comparison: RMSE best(%s) vs worst(%s)', yaw_diff_labels{show_best_idx}, yaw_diff_labels{show_worst_idx}));
legend('Location','eastoutside','FontSize',8); grid on;

subplot(2,1,2); hold on;
for ii = 1:length(show_idx_diff)
    m = show_idx_diff(ii);
    err_raw = yaw_diff_list{m} - ref_yaw;
    err_raw(~eval_mask_each{m}) = NaN;   % Error graph shows only the valid ranges used for evaluation
    err_sm = movmean(err_raw, 50, 'omitnan');
    plot(t_min, err_sm, 'Color', hex2rgb_t2(colors_yd{m}), 'LineWidth', 0.9, ...
         'DisplayName', yaw_diff_labels{m});
end
yline(0,'k--','HandleVisibility','off'); hold off;
xlabel('Time [min]'); ylabel('Error [deg/s]');
title('Differentiation Error (50-pt moving average, eval mask applied)'); ylim([-2 2]);
legend('Location','eastoutside','FontSize',8); grid on;

% ─ Plot 2 is not generated as it has low core relevance for presentation (Zoom check replaced by Figures 1/3) ─
% ─ Plot 2: 4 Major Error Metrics Bar Chart (Differentiation Methods) ─
figure('Name','[T2-D] Error Metrics Comparison','Position',[1420 100 900 700]);

diff_metrics_data = {rmse_diff, mae_diff, maxabs_diff, final_diff};
diff_metrics_titles = {'RMSE', 'MAE', 'MaxAbs Error', 'FinalAbs Error'};

for i = 1:4
    subplot(2,2,i);
    b_d = bar(diff_metrics_data{i}, 'FaceColor', 'flat');
    
    % Apply rainbow palette colors to each bar
    for m = 1:n_methods
        b_d.CData(m,:) = hex2rgb_t2(colors_yd{m});
    end
    
    set(gca,'XTickLabel', yaw_diff_labels, 'XTickLabelRotation', 25, 'FontSize', 8);
    ylabel('[deg/s]'); title([diff_metrics_titles{i}, ' by Method']);
    grid on;
    
    % Dynamic margin so text on top of bars is not cut off (3% of max value)
    metric_vals = diff_metrics_data{i};
    metric_vals = metric_vals(~isnan(metric_vals));
    if isempty(metric_vals)
        y_max = 1;
    else
        y_max = max(metric_vals);
    end
    if y_max == 0, y_max = 1; end % Prevent error if all values are 0
    y_offset = y_max * 0.03; 
    ylim([0, y_max * 1.15]); % Secure upper Y-axis margin
    
    for m = 1:n_methods
        text(m, diff_metrics_data{i}(m) + y_offset, sprintf('%.3f', diff_metrics_data{i}(m)), ...
            'HorizontalAlignment','center','FontSize',8,'FontWeight','bold');
    end
end
%% ── Auxiliary Functions ─────────────────────────────────────────────
function rgb = hex2rgb_t2(hex)
    hex = strrep(hex,'#','');
    rgb = [hex2dec(hex(1:2)), hex2dec(hex(3:4)), hex2dec(hex(5:6))] / 255;
end