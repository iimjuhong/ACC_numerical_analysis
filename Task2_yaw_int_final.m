%% =========================================================
%  Task2_yaw_int.m
%  Task 2-(2): AngAccelZ Numerical Integration → AngRateZ Estimation
%  9 Integration Methods Comparison ('L-Rect','R-Rect','Midpoint','Trapezoidal','Simp 1/3','Simp 3/8','Gauss 2pt','RK2','RK4')
%  + Bias Correction (Removing average during stop sections)
%  + Yaw-ZUPT Application
%  =========================================================
%  ※ Please run Task1_main.m first.
%  =========================================================

fprintf('\n=== [Task2-Int] AngAccelZ Numerical Integration vs AngRateZ ===\n');

%% ── Prerequisite Checks ────────────────────────────────────────
if ~exist('t','var') || ~exist('dt','var')
    error('Please run Task1_main.m first.');
end

%% ── 1. Load AngAccelZ + Estimate Bias ─────────────────────────
data2i = load('testset1.mat','AngAccelZ');
ang_acc = data2i.AngAccelZ(:);   % [deg/s²]
ang_acc = ang_acc(1:N);

% AngAccelZ average in stopped sections (Wheel Speed < 0.3 m/s) = bias
% [Modified] GPS Speed2D might not be valid initially, so use whl_avg as reference
stop_mask_yaw = whl_avg < 0.3;
if sum(stop_mask_yaw) > 10
    acc_bias = mean(ang_acc(stop_mask_yaw));
else
    % If there is no stop section (e.g., during GPS valid section tests): Replace with global average
    acc_bias = median(ang_acc);
    fprintf('⚠ No stop section found → Estimating bias with global median\n');
end
ang_acc_clean = ang_acc - acc_bias;

fprintf('Estimated AngAccelZ bias: %.6f deg/s² (based on %d stopped section samples)\n', ...
    acc_bias, sum(stop_mask_yaw));

% Reference value: AngRateZ
ref_yaw = yaw_imu;

% Initial yaw rate (Assuming it's 0 at the first sample where spd<0.3 from Task1_main)
yaw0 = ref_yaw(1);
YAW_ZUPT_THR = 0.3;   % Stop threshold [m/s]

%% ── 2. Apply 9 Integration Methods (ZUPT ON) ────────────────────────

% ─ Auxiliary: Interpolated acceleration for Midpoint and Gauss ────────────────────
acc_mid = zeros(N-1,1);
acc_mid(1)     = (ang_acc_clean(1) + ang_acc_clean(2)) / 2;
acc_mid(N-1)   = (ang_acc_clean(N-1) + ang_acc_clean(N)) / 2;
for i = 2:N-2
    acc_mid(i) = (-ang_acc_clean(i-1) + 9*ang_acc_clean(i) + 9*ang_acc_clean(i+1) - ang_acc_clean(i+2)) / 16;
end

% Gauss 2-point interpolation (Cubic Lagrange)
c1 = 0.5 - 1/(2*sqrt(3));   c2 = 0.5 + 1/(2*sqrt(3));
acc_gL = zeros(N-1,1);  acc_gR = zeros(N-1,1);
acc_gL(1)   = ang_acc_clean(1)*(1-c1) + ang_acc_clean(2)*c1;
acc_gR(1)   = ang_acc_clean(1)*(1-c2) + ang_acc_clean(2)*c2;
acc_gL(N-1) = ang_acc_clean(N-1)*(1-c1) + ang_acc_clean(N)*c1;
acc_gR(N-1) = ang_acc_clean(N-1)*(1-c2) + ang_acc_clean(N)*c2;
w1 = [-c1*(c1-1)*(c1-2)/6, (c1+1)*(c1-1)*(c1-2)/2, -(c1+1)*c1*(c1-2)/2, (c1+1)*c1*(c1-1)/6];
w2 = [-c2*(c2-1)*(c2-2)/6, (c2+1)*(c2-1)*(c2-2)/2, -(c2+1)*c2*(c2-2)/2, (c2+1)*c2*(c2-1)/6];
for i = 2:N-2
    acc_gL(i) = w1(1)*ang_acc_clean(i-1) + w1(2)*ang_acc_clean(i) + w1(3)*ang_acc_clean(i+1) + w1(4)*ang_acc_clean(i+2);
    acc_gR(i) = w2(1)*ang_acc_clean(i-1) + w2(2)*ang_acc_clean(i) + w2(3)*ang_acc_clean(i+1) + w2(4)*ang_acc_clean(i+2);
end

% The standard for Yaw-ZUPT uses whl_avg rather than GPS Speed2D
% (To prevent issues where early invalid GPS sections are mistaken for being stopped)

% ─ ① Left Rectangle / Euler (Forward Euler) ──────────────
yi_lrect = zeros(N,1); yi_lrect(1) = yaw0;
for i = 1:N-1
    if whl_avg(i) < YAW_ZUPT_THR
        yi_lrect(i+1) = 0;
    else
        yi_lrect(i+1) = yi_lrect(i) + ang_acc_clean(i) * dt;
    end
end

% ─ ② Right Rectangle ─────────────────────────────────────
yi_rrect = zeros(N,1); yi_rrect(1) = yaw0;
for i = 1:N-1
    if whl_avg(i) < YAW_ZUPT_THR
        yi_rrect(i+1) = 0;
    else
        yi_rrect(i+1) = yi_rrect(i) + ang_acc_clean(i+1) * dt;
    end
end

% ─ ③ Midpoint linear (Linear Interpolation Midpoint) ──────────────────
yi_midl = zeros(N,1); yi_midl(1) = yaw0;
for i = 1:N-1
    if whl_avg(i) < YAW_ZUPT_THR
        yi_midl(i+1) = 0;
    else
        yi_midl(i+1) = yi_midl(i) + (ang_acc_clean(i) + ang_acc_clean(i+1))/2 * dt;
    end
end

% ─ ④ Trapezoidal ──────────────────────────────────────────
yi_trap = zeros(N,1); yi_trap(1) = yaw0;
for i = 1:N-1
    if whl_avg(i) < YAW_ZUPT_THR
        yi_trap(i+1) = 0;
    else
        yi_trap(i+1) = yi_trap(i) + (ang_acc_clean(i) + ang_acc_clean(i+1))/2 * dt;
    end
end

% ─ ⑤ Simpson 1/3 ──────────────────────────────────────────
yi_s13 = zeros(N,1); yi_s13(1) = yaw0;
for i = 1:N-1
    if whl_avg(i) < YAW_ZUPT_THR
        yi_s13(i+1) = 0;
    else
        if i >= 2 && mod(i,2)==0 && whl_avg(i-1) >= YAW_ZUPT_THR
            yi_s13(i+1) = yi_s13(i-1) + dt/3 * (ang_acc_clean(i-1) + 4*ang_acc_clean(i) + ang_acc_clean(i+1));
        else
            yi_s13(i+1) = yi_s13(i) + (ang_acc_clean(i) + ang_acc_clean(i+1))/2 * dt;
        end
    end
end

% ─ ⑥ Simpson 3/8 ──────────────────────────────────────────
yi_s38 = zeros(N,1); yi_s38(1) = yaw0;
for i = 1:N-1
    if whl_avg(i) < YAW_ZUPT_THR
        yi_s38(i+1) = 0;
    else
        if i >= 3 && mod(i,3)==0 && whl_avg(i-1)>=YAW_ZUPT_THR && whl_avg(i-2)>=YAW_ZUPT_THR
            yi_s38(i+1) = yi_s38(i-2) + 3*dt/8 * (ang_acc_clean(i-2) + 3*ang_acc_clean(i-1) + 3*ang_acc_clean(i) + ang_acc_clean(i+1));
        elseif i >= 2 && mod(i,3)==2 && whl_avg(i-1)>=YAW_ZUPT_THR
            yi_s38(i+1) = yi_s38(i-1) + dt/3 * (ang_acc_clean(i-1) + 4*ang_acc_clean(i) + ang_acc_clean(i+1));
        else
            yi_s38(i+1) = yi_s38(i) + (ang_acc_clean(i) + ang_acc_clean(i+1))/2 * dt;
        end
    end
end

% ─ ⑦ Gauss 2-point (Gauss-Legendre 2-pt) ──────────────────
yi_gauss = zeros(N,1); yi_gauss(1) = yaw0;
for i = 1:N-1
    if whl_avg(i) < YAW_ZUPT_THR
        yi_gauss(i+1) = 0;
    else
        yi_gauss(i+1) = yi_gauss(i) + 0.5*dt*(acc_gL(i) + acc_gR(i));
    end
end

% ─ ⑧ RK2 (Midpoint method, 2nd-order Runge-Kutta) ─────────────────────
%   Uses interpolated midpoint angular acceleration acc_mid
yi_rk2 = zeros(N,1); yi_rk2(1) = yaw0;
for i = 1:N-1
    if whl_avg(i) < YAW_ZUPT_THR
        yi_rk2(i+1) = 0;
    else
        yi_rk2(i+1) = yi_rk2(i) + acc_mid(i) * dt;
    end
end

% ─ ⑨ RK4 (4th-order Runge-Kutta) ───────────────────────────────
%   k2=k3=a(midpoint) → Simpson-type cumulation
yi_rk4 = zeros(N,1); yi_rk4(1) = yaw0;
for i = 1:N-1
    if whl_avg(i) < YAW_ZUPT_THR
        yi_rk4(i+1) = 0;
    else
        k1 = ang_acc_clean(i);
        k2 = acc_mid(i);
        k3 = k2;
        k4 = ang_acc_clean(i+1);
        yi_rk4(i+1) = yi_rk4(i) + dt/6 * (k1 + 2*k2 + 2*k3 + k4);
    end
end

%% ── 3. Evaluation ───────────────────────────────────────────────
move_mask_yi = whl_avg > 2.0 & abs(ref_yaw) < 30;  % [Modified] Evaluated based on wheel speed, not GPS

yaw_int_list   = {yi_lrect, yi_rrect, yi_midl, yi_trap, yi_s13, yi_s38, yi_gauss, yi_rk2, yi_rk4};
yaw_int_labels = {'L-Rect','R-Rect','Midpoint','Trapezoidal','Simp 1/3','Simp 3/8','Gauss 2pt','RK2','RK4'};
n_int = 9;

fprintf('\n--- AngAccelZ Integration vs AngRateZ (ZUPT ON) ---\n');
fprintf('%-12s %11s %11s %11s %11s\n','Method','RMSE','MAE','MaxAbs','FinalAbs');
fprintf('%s\n', repmat('-',1,62));

rmse_int   = zeros(1,n_int);
mae_int    = zeros(1,n_int);
maxabs_int = zeros(1,n_int);
final_int  = zeros(1,n_int);

for m = 1:n_int
    err = yaw_int_list{m}(move_mask_yi) - ref_yaw(move_mask_yi);
    
    rmse_int(m)   = sqrt(mean(err.^2));
    mae_int(m)    = mean(abs(err));
    maxabs_int(m) = max(abs(err));
    valid_idx_yi = find(move_mask_yi);
    last_valid_yi = valid_idx_yi(end);
    final_int(m)  = abs(yaw_int_list{m}(last_valid_yi) - ref_yaw(last_valid_yi));
    
    fprintf('%-12s %11.4f %11.4f %11.4f %11.4f\n', yaw_int_labels{m}, rmse_int(m), mae_int(m), maxabs_int(m), final_int(m));
end

[~, best_int_idx] = min(rmse_int);
fprintf('\nOptimal Integration Method: %s (RMSE = %.4f deg/s)\n', yaw_int_labels{best_int_idx}, rmse_int(best_int_idx));

% ★ Export
yaw_int_best       = yaw_int_list{best_int_idx};
yaw_int_best_label = yaw_int_labels{best_int_idx};
yaw_int_best_rmse  = rmse_int(best_int_idx);

% Diagnosis of MaxAbs Occurrence Points: Check at which rotation peak the large max error of the integration method occurs
fprintf('\n--- MaxAbs Occurrence Point by Integration Method ---\n');
for m = 1:n_int
    err_full = yaw_int_list{m} - ref_yaw;
    err_full(~move_mask_yi) = NaN;
    [mx, idx_mx] = max(abs(err_full));
    fprintf('%-12s MaxAbs %.3f deg/s at t=%.2f sec (%.2f min)\n', ...
        yaw_int_labels{m}, mx, t(idx_mx), t(idx_mx)/60);
end

%% ── 4. Visualization ─────────────────────────────────────────────
colors_yi = {'#E74C3C','#F39C12','#F1C40F','#2ECC71','#1ABC9C','#3498DB','#2980B9','#9B59B6','#8E44AD'};
t_min = t / 60;

% ─ Plot 1: Full Range Comparison ─
% For presentation readability, display only the representative integration method in the time series.
% Quantitative comparisons of all 9 methods can be seen in the Error Metrics bar chart.
show_idx_int = best_int_idx;  % For presentation: Show only the optimal integration method

figure('Name','[T2-I] AngAccelZ Integration Comparison','Position',[100 100 1350 600]);
hold on;
plot(t_min, ref_yaw, 'k-', 'LineWidth', 1.8, 'DisplayName','AngRateZ (IMU)');
for ii = 1:length(show_idx_int)
    m = show_idx_int(ii);
    plot(t_min, yaw_int_list{m}, 'Color', hex2rgb_t2i(colors_yi{m}), 'LineWidth', 1.0, ...
         'DisplayName', sprintf('%s (RMSE=%.3f)', yaw_int_labels{m}, rmse_int(m)));
end
hold off;
xlabel('Time [min]'); ylabel('Yaw Rate [deg/s]'); ylim([-20 20]);
title(sprintf('AngAccelZ Integration → Yaw Rate Estimation (Optimal: %s, ZUPT ON)', yaw_int_labels{best_int_idx}));
legend('Location','eastoutside','FontSize',8); grid on;

% ─ Plot 2: Zoom (638~838s) ─
figure('Name','[T2-I] Zoom','Position',[100 750 1300 400]);
idx_z = (t >= 638) & (t <= 838);
if ~any(idx_z)
    idx_z = true(size(t));
end
hold on;
plot(t(idx_z), ref_yaw(idx_z), 'k-', 'LineWidth', 2.2, 'DisplayName','AngRateZ');
for ii = 1:length(show_idx_int)
    m = show_idx_int(ii);
    plot(t(idx_z), yaw_int_list{m}(idx_z), 'Color', hex2rgb_t2i(colors_yi{m}), ...
         'LineWidth', 1.2, 'DisplayName', yaw_int_labels{m});
end
hold off;
xlim([min(t(idx_z)), max(t(idx_z))]);
xlabel('Time [s]'); ylabel('Yaw Rate [deg/s]');
title('AngAccelZ Integration Method Comparison - Zoom (638~838s)'); 
legend('Location','best','FontSize',8); grid on;
% ─ Plot 3: 4 Major Error Metrics Bar Chart (Integration Methods) ─
figure('Name','[T2-I] Error Metrics Comparison','Position',[1420 100 900 700]);

int_metrics_data = {rmse_int, mae_int, maxabs_int, final_int};
int_metrics_titles = {'RMSE', 'MAE', 'MaxAbs Error', 'FinalAbs Error'};

for i = 1:4
    subplot(2,2,i);
    b_i = bar(int_metrics_data{i}, 'FaceColor', 'flat');
    
    % Apply rainbow palette colors to each bar
    for m = 1:n_int
        b_i.CData(m,:) = hex2rgb_t2i(colors_yi{m});
    end
    
    set(gca,'XTickLabel', yaw_int_labels, 'XTickLabelRotation', 25, 'FontSize', 8);
    ylabel('[deg/s]'); title([int_metrics_titles{i}, ' by Method']);
    grid on;
    
    % Dynamic margin so text on top of bars is not cut off (3% of max value)
    metric_vals = int_metrics_data{i};
    metric_vals = metric_vals(isfinite(metric_vals));
    if isempty(metric_vals)
        y_max = 1;
    else
        y_max = max(metric_vals);
        if y_max <= 0, y_max = 1; end
    end % Prevent error if all values are 0
    y_offset = y_max * 0.03; 
    ylim([0, y_max * 1.15]); % Secure upper Y-axis margin
    
    for m = 1:n_int
        text(m, int_metrics_data{i}(m) + y_offset, sprintf('%.3f', int_metrics_data{i}(m)), ...
            'HorizontalAlignment','center','FontSize',8,'FontWeight','bold');
    end
end

%% ── Auxiliary Functions ─────────────────────────────────────────────
function rgb = hex2rgb_t2i(hex)
    hex = strrep(hex,'#','');
    rgb = [hex2dec(hex(1:2)), hex2dec(hex(3:4)), hex2dec(hex(5:6))] / 255;
end