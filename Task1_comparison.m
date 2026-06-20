%% =========================================================
%  Task1_comparison.m
%  Comparison ②: Speed2D vs Wheel Speed
%  Numerical Differentiation Methods Comparison
%  =========================================================
%  ※ Task1_main.m must be run first.
%  =========================================================

fprintf('\n=== [Task1] Speed2D vs Wheel Speed Comparison ===\n');

%% ── 1. Numerical Differentiation: Extract Acceleration after Speed2D Smoothing ──────────
% (GPS Speed2D itself is speed, so differentiating it gives acceleration
%  to inversely demonstrate the properties of differentiation methods)
% Here, Speed2D is directly compared with the reference,
% and simultaneously, acceleration is calculated using 4 methods and compared with AccelForward

% ─ ① Forward 2-pt  O(h) ──────────────────────────────────
dspd_f2 = zeros(N, 1);
for i = 1:N-1
    dspd_f2(i) = (spd2d(i+1) - spd2d(i)) / dt;
end
dspd_f2(N) = dspd_f2(N-1);   % Handle last point

% ─ ② Forward 3-pt  O(h^2) ────────────────────────────────
dspd_f3 = zeros(N, 1);
for i = 1:N-2
    dspd_f3(i) = (-3*spd2d(i) + 4*spd2d(i+1) - spd2d(i+2)) / (2*dt);
end
dspd_f3(N-1) = (spd2d(N) - spd2d(N-1)) / dt;   % Boundary: forward 2-pt
dspd_f3(N)   = dspd_f3(N-1);

% ─ ③ Backward 2-pt  O(h) ─────────────────────────────────
dspd_b2 = zeros(N, 1);
dspd_b2(1) = dspd_f2(1);
for i = 2:N
    dspd_b2(i) = (spd2d(i) - spd2d(i-1)) / dt;
end

% ─ ④ Backward 3-pt  O(h^2) ───────────────────────────────
dspd_b3 = zeros(N, 1);
dspd_b3(1) = dspd_f2(1);
dspd_b3(2) = (spd2d(2) - spd2d(1)) / dt;   % Boundary: backward 2-pt
for i = 3:N
    dspd_b3(i) = (3*spd2d(i) - 4*spd2d(i-1) + spd2d(i-2)) / (2*dt);
end

% ─ ⑤ Central 2-pt  O(h^2) ────────────────────────────────
dspd_c2 = zeros(N, 1);
dspd_c2(1)   = dspd_f2(1);
dspd_c2(end) = dspd_b2(end);
for i = 2:N-1
    dspd_c2(i) = (spd2d(i+1) - spd2d(i-1)) / (2 * dt);
end

% ─ ⑥ Central 4-pt O(h^4) (5-point stencil) ──────────────────
dspd_c4 = zeros(N, 1);
% Boundary handling: use central difference
dspd_c4(1)   = dspd_f2(1);
dspd_c4(2)   = dspd_c2(2);
dspd_c4(N-1) = dspd_c2(N-1);
dspd_c4(N)   = dspd_b2(N);
for i = 3:N-2
    dspd_c4(i) = (-spd2d(i+2) + 8*spd2d(i+1) - 8*spd2d(i-1) + spd2d(i-2)) / (12 * dt);
end

% ─ ⑦ Richardson O(h^4) (Central difference extrapolation (4*D(h)-D(2h))/3) ─
dspd_rich = zeros(N, 1);
dspd_rich(1)   = dspd_f2(1);
dspd_rich(2)   = dspd_c2(2);
dspd_rich(N-1) = dspd_c2(N-1);
dspd_rich(N)   = dspd_b2(N);
for i = 3:N-2
    D_h  = (spd2d(i+1) - spd2d(i-1)) / (2 * dt);   % step h central difference
    D_2h = (spd2d(i+2) - spd2d(i-2)) / (4 * dt);   % step 2h central difference
    dspd_rich(i) = (4*D_h - D_2h) / 3;
end

%% ── 2. Differential Result Error Comparison (vs AccelForward) ─────────────
ref_accel = accel;   % IMU AccelForward [m/s²]

% Remove spike sections (mask sections where |accel| > 10)
valid = abs(ref_accel) < 10;

diff_methods = {dspd_f2, dspd_f3, dspd_b2, dspd_b3, dspd_c2, dspd_c4, dspd_rich};
diff_labels  = {'Forward 2-pt','Forward 3-pt','Backward 2-pt','Backward 3-pt', ...
                'Central 2-pt','Central 4-pt','Richardson'};
n_diff = numel(diff_methods);

% --- [Modified] Remove non-physical acceleration spikes (Sensor Activation Step-Function) ---
% Process Step-Function differentiation errors (hundreds of m/s^2) occurring at valid GPS speed recognition as NaN
for m = 1:n_diff
    spike_idx = abs(diff_methods{m}) > 10;
    diff_methods{m}(spike_idx) = NaN;
end
% -------------------------------------------------------------------------

rmse_diff = zeros(1, n_diff);
mae_diff  = zeros(1, n_diff);
maxabs_diff = zeros(1, n_diff);
final_diff = zeros(1, n_diff);

fprintf('\n--- GPS Differentiated Acceleration vs IMU AccelForward ---\n');
fprintf('%-16s %12s %12s %12s %14s\n', 'Method', 'RMSE[m/s²]', 'MAE[m/s²]', 'MaxAbs', 'FinalAbsErr');
fprintf('%s\n', repmat('-', 1, 68));
for m = 1:n_diff
    err_v = diff_methods{m}(valid) - ref_accel(valid);
    err_v = err_v(~isnan(err_v)); % Exclude NaN values from error calculation
    rmse_diff(m) = sqrt(mean(err_v.^2));
    mae_diff(m)  = mean(abs(err_v));
    maxabs_diff(m)   = max(abs(err_v));
    final_diff(m)   = abs(err_v(end));
    fprintf('%-16s %12.4f %12.4f %12.4f %14.4f\n', diff_labels{m}, rmse_diff(m), mae_diff(m), maxabs_diff(m), final_diff(m));
end

%% ── 3. Direct Comparison: Speed2D vs Wheel Speed ──────────────────
err_spd = spd2d - whl_avg;

% [Added] Precision metric calculation
maxabs_spd = max(abs(err_spd));
final_spd  = abs(err_spd(end));

fprintf('\n--- Speed2D vs Wheel Speed ---\n');
fprintf('RMSE : %.4f m/s\n', sqrt(mean(err_spd.^2)));
fprintf('MAE  : %.4f m/s\n', mean(abs(err_spd)));
fprintf('MaxAbs : %.4f m/s\n', maxabs_spd);      
fprintf('FinalAbs: %.4f m/s\n', final_spd);     
fprintf('Bias : %.4f m/s (Positive = Speed2D is faster)\n', mean(err_spd));

%% ── 4. Visualization ────────────────────────────────────────────
colors_d = {'#E74C3C','#E67E22','#2ECC71','#1ABC9C','#3498DB','#9B59B6','#F39C12'};
t_min    = t / 60;

% ─ Plot 1: Full Comparison of Speed2D vs Wheel Speed ─
figure('Name','Speed2D vs WheelSpeed','Position',[100 100 1200 450]);
subplot(2,1,1);
hold on;
plot(t_min, whl_avg, 'k-',  'LineWidth', 1.5, 'DisplayName', 'Wheel Speed (ref)');
plot(t_min, spd2d,   'b--', 'LineWidth', 1.2, 'DisplayName', 'Speed2D (GPS)');
hold off;
ylabel('Speed [m/s]'); title('Speed2D vs Wheel Speed');
legend('Location','best'); grid on;

subplot(2,1,2);
plot(t_min, err_spd, 'r-', 'LineWidth', 0.8);
yline(0, 'k--'); yline(mean(err_spd), 'b--', sprintf('Bias=%.4f m/s', mean(err_spd)));
xlabel('Time [min]'); ylabel('Error [m/s]');
title('Speed2D - Wheel Speed Error'); grid on;

% ─ Plot 2: Differentiation Methods Comparison (20s after start, Acceleration) ─
figure('Name','Differentiation Comparison','Position',[100 600 1200 450]);
move_start_idx = find(spd2d > 1.0, 1, 'first');
if isempty(move_start_idx), move_start_idx = 1; end
t_move = t(move_start_idx);
idx20 = (t >= t_move) & (t <= t_move + 20);
subplot(2,1,1);
plot(t(idx20), ref_accel(idx20), 'k-', 'LineWidth', 2, 'DisplayName', 'IMU AccelForward');
hold on;
for m = 1:n_diff
    plot(t(idx20), diff_methods{m}(idx20), 'Color', hex2rgb_t1c(colors_d{m}), ...
        'LineWidth', 1.0, 'DisplayName', diff_labels{m});
end
hold off;
ylabel('[m/s²]'); title('GPS Speed2D Num. Diff. vs IMU Acceleration (First 20s)');
legend('Location','best'); grid on; ylim([-5 5]);

subplot(2,1,2);
for m = 1:n_diff
    err_a = diff_methods{m} - ref_accel;
    % Ignore NaN values and apply 5-pt moving average smoothing
    err_sm = movmean(err_a, 5, 'omitnan');
    hold on;
    plot(t_min, err_sm, 'Color', hex2rgb_t1c(colors_d{m}), 'LineWidth', 0.8, 'DisplayName', diff_labels{m});
end
yline(0,'k--'); hold off;
xlabel('Time [min]'); ylabel('Error [m/s²]');
title('Differentiation Error (Moving Average Smoothing)'); legend('Location','best'); grid on;

% ─ Plot 3: Speed Histogram Comparison ─
figure('Name','Speed Distribution','Position',[1320 100 500 400]);
hold on;
histogram(whl_avg, 60, 'FaceColor','k', 'FaceAlpha',0.4, 'DisplayName','Wheel Speed');
histogram(spd2d,   60, 'FaceColor','b', 'FaceAlpha',0.4, 'DisplayName','Speed2D');
hold off;
xlabel('Speed [m/s]'); ylabel('Count');
title('Speed Distribution Comparison'); legend; grid on;

% ─ [Added] Plot 4: 4 Major Error Metrics Bar Chart (Differentiation) ─
figure('Name','Error Metrics Comparison (Diff)','Position',[1320 550 900 700]);

diff_metrics_data = {rmse_diff, mae_diff, maxabs_diff, final_diff};
diff_metrics_titles = {'RMSE', 'MAE', 'MaxAbs Error', 'FinalAbs Error'};

for i = 1:4
    subplot(2,2,i);
    b = bar(diff_metrics_data{i}, 'FaceColor', 'flat');
    
    for m = 1:n_diff
        b.CData(m,:) = hex2rgb_t1c(colors_d{m});
    end
    
    set(gca,'XTickLabel', diff_labels, 'XTickLabelRotation', 25, 'FontSize', 8);
    ylabel('[m/s²]'); title([diff_metrics_titles{i}, ' by Method']);
    grid on;
    
    % Dynamic margin so bar text isn't cut off (3% of max value)
    y_max = max(diff_metrics_data{i});
    if y_max == 0, y_max = 1; end % Prevent error if all values are 0
    y_offset = y_max * 0.03; 
    ylim([0, y_max * 1.15]); % Secure top margin for Y-axis
    
    for m = 1:n_diff
        text(m, diff_metrics_data{i}(m) + y_offset, sprintf('%.3f', diff_metrics_data{i}(m)), ...
            'HorizontalAlignment','center','FontSize',8,'FontWeight','bold');
    end
end

fprintf('\nGraph output complete.\n');

%% ── Auxiliary Functions ────────────────────────────────────────────
function rgb = hex2rgb_t1c(hex)
    hex = strrep(hex,'#','');
    rgb = [hex2dec(hex(1:2)), hex2dec(hex(3:4)), hex2dec(hex(5:6))] / 255;
end