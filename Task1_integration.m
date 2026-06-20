%% =========================================================
%  Task1_integration.m
%  IMU Acceleration → Numerical Integration → Speed Estimation
%  Method Comparison: 'L-Rect','R-Rect','Midpoint','Trapezoidal','Simp 1/3','Simp 3/8','Gauss 2pt','RK2','RK4'
%  Reference: Wheel Speed Average
%  =========================================================
%  ※ Task1_main.m must be run first.
%  =========================================================

fprintf('\n=== [Task1] IMU Numerical Integration Comparison ===\n');

%% ── 1. Speed Estimation by Method ──────────────────────────────────

% ─ Aux: Midpoint/Gauss node acceleration interpolation (for RK2/RK4/Gauss) ──
acc_mid = zeros(N, 1);
acc_mid(1)   = (accel(1) + accel(2)) / 2;
acc_mid(N-1) = (accel(N-1) + accel(N)) / 2;
acc_mid(N)   = accel(N);
for i = 2:N-2
    acc_mid(i) = (-accel(i-1) + 9*accel(i) + 9*accel(i+1) - accel(i+2)) / 16;
end
cg1 = 0.5 - 1/(2*sqrt(3));   cg2 = 0.5 + 1/(2*sqrt(3));
acc_gL = zeros(N, 1);   acc_gR = zeros(N, 1);
acc_gL(1)   = accel(1)*(1-cg1) + accel(2)*cg1;
acc_gR(1)   = accel(1)*(1-cg2) + accel(2)*cg2;
acc_gL(N-1) = accel(N-1)*(1-cg1) + accel(N)*cg1;
acc_gR(N-1) = accel(N-1)*(1-cg2) + accel(N)*cg2;
wL = [-cg1*(cg1-1)*(cg1-2)/6, (cg1+1)*(cg1-1)*(cg1-2)/2, -(cg1+1)*cg1*(cg1-2)/2, (cg1+1)*cg1*(cg1-1)/6];
wR = [-cg2*(cg2-1)*(cg2-2)/6, (cg2+1)*(cg2-1)*(cg2-2)/2, -(cg2+1)*cg2*(cg2-2)/2, (cg2+1)*cg2*(cg2-1)/6];
for i = 2:N-2
    acc_gL(i) = wL(1)*accel(i-1) + wL(2)*accel(i) + wL(3)*accel(i+1) + wL(4)*accel(i+2);
    acc_gR(i) = wR(1)*accel(i-1) + wR(2)*accel(i) + wR(3)*accel(i+1) + wR(4)*accel(i+2);
end

% ─ ① Left Rectangle / Euler (Forward Euler) ────────────────
v_lrect = zeros(N, 1);
v_lrect(1) = v0;
for i = 1:N-1
    if whl_avg(i) < 0.3, v_lrect(i) = 0; end
    v_lrect(i+1) = v_lrect(i) + accel(i) * dt;
    v_lrect(i+1) = max(v_lrect(i+1), 0);
end

% ─ ② Right Rectangle (Backward Rectangle) ───────────────────────
v_rrect = zeros(N, 1);
v_rrect(1) = v0;
for i = 1:N-1
    if whl_avg(i) < 0.3, v_rrect(i) = 0; end
    v_rrect(i+1) = v_rrect(i) + accel(i+1) * dt;
    v_rrect(i+1) = max(v_rrect(i+1), 0);
end

% ─ ③ Midpoint linear (Linear interpolation midpoint) ──────────────────
v_midl = zeros(N, 1);
v_midl(1) = v0;
for i = 1:N-1
    if whl_avg(i) < 0.3, v_midl(i) = 0; end
    v_midl(i+1) = v_midl(i) + (accel(i) + accel(i+1)) / 2 * dt;
    v_midl(i+1) = max(v_midl(i+1), 0);
end

% ─ ④ Trapezoidal Rule ─────────────────────────
v_trap = zeros(N, 1);
v_trap(1) = v0;
for i = 1:N-1
    if whl_avg(i) < 0.3, v_trap(i) = 0; end
    v_trap(i+1) = v_trap(i) + (accel(i) + accel(i+1)) / 2 * dt;
    v_trap(i+1) = max(v_trap(i+1), 0);
end

% ─ ⑤ Simpson's 1/3 Rule ─────────────────────────
% Applied in 3-pt units, odd intervals treated with Trapezoidal
v_simp = zeros(N, 1);
v_simp(1) = v0;
i = 1;
while i < N-1
    if whl_avg(i) < 0.3, v_simp(i) = 0; end
    if i+2 <= N
        v_simp(i+1) = v_simp(i)   + dt/3 * (accel(i) + 4*accel(i+1) + accel(i+2)) / 2;
        if whl_avg(i+1) < 0.3, v_simp(i+1) = 0; end
        v_simp(i+2) = v_simp(i+1) + dt/3 * (accel(i) + 4*accel(i+1) + accel(i+2)) / 2;
        v_simp(i+1) = max(v_simp(i+1), 0);
        v_simp(i+2) = max(v_simp(i+2), 0);
        i = i + 2;
    else
        v_simp(i+1) = v_simp(i) + (accel(i) + accel(i+1)) / 2 * dt;
        v_simp(i+1) = max(v_simp(i+1), 0);
        i = i + 1;
    end
end

% ─ ⑥ Simpson's 3/8 Rule ──────────────────────────────────
% Applied in 4-pt (3 intervals) units, remaining intervals treated with Trapezoidal
v_s38 = zeros(N, 1);
v_s38(1) = v0;
i = 1;
while i < N-1
    if whl_avg(i) < 0.3, v_s38(i) = 0; end
    if i+3 <= N
        seg = (3*dt/8 * (accel(i) + 3*accel(i+1) + 3*accel(i+2) + accel(i+3))) / 3;
        v_s38(i+1) = v_s38(i)   + seg;
        v_s38(i+2) = v_s38(i+1) + seg;
        v_s38(i+3) = v_s38(i+2) + seg;
        v_s38(i+1) = max(v_s38(i+1), 0);
        v_s38(i+2) = max(v_s38(i+2), 0);
        v_s38(i+3) = max(v_s38(i+3), 0);
        i = i + 3;
    else
        v_s38(i+1) = v_s38(i) + (accel(i) + accel(i+1)) / 2 * dt;
        v_s38(i+1) = max(v_s38(i+1), 0);
        i = i + 1;
    end
end

% ─ ⑦ Gauss 2-point (Gauss-Legendre 2-pt) ──────────────────
v_gauss = zeros(N, 1);
v_gauss(1) = v0;
for i = 1:N-1
    if whl_avg(i) < 0.3, v_gauss(i) = 0; end
    v_gauss(i+1) = v_gauss(i) + 0.5*dt*(acc_gL(i) + acc_gR(i));
    v_gauss(i+1) = max(v_gauss(i+1), 0);
end

% ─ ⑧ RK2 (Midpoint method, 2nd-order Runge-Kutta) ─────────────────────
% dv/dt = a(t) → using interpolated midpoint acceleration acc_mid
v_rk2 = zeros(N, 1);
v_rk2(1) = v0;
for i = 1:N-1
    if whl_avg(i) < 0.3, v_rk2(i) = 0; end
    v_rk2(i+1) = v_rk2(i) + acc_mid(i) * dt;
    v_rk2(i+1) = max(v_rk2(i+1), 0);
end

% ─ ⑨ RK4 (4th-order Runge-Kutta) ───────────────────────────────
% dv/dt = a(t), k2=k3=a(midpoint) → Simpson-like accumulation
v_rk4 = zeros(N, 1);
v_rk4(1) = v0;
for i = 1:N-1
    if whl_avg(i) < 0.3, v_rk4(i) = 0; end
    k1 = accel(i);
    k2 = acc_mid(i);   % Interpolated midpoint acceleration
    k3 = k2;
    k4 = accel(i+1);
    v_rk4(i+1) = v_rk4(i) + dt/6 * (k1 + 2*k2 + 2*k3 + k4);
    v_rk4(i+1) = max(v_rk4(i+1), 0);
end

%% ── 3. Calculate Error Metrics ────────────────────────────────────
ref = whl_avg;   % Reference: Wheel Speed Average

% 4 Major Error Metrics: RMSE / MAE / MaxAbs / FinalAbsErr
calc_rmse   = @(est) sqrt(mean((est - ref).^2));
calc_mae    = @(est) mean(abs(est - ref));
calc_maxabs = @(est) max(abs(est - ref));
calc_final  = @(est) abs(est(end) - ref(end));

labels = {'Left Rect/Euler','Right Rect','Midpoint lin','Trapezoidal', ...
          'Simpson 1/3','Simpson 3/8','Gauss 2-pt','RK2','RK4'};
v_list = {v_lrect, v_rrect, v_midl, v_trap, v_simp, v_s38, v_gauss, v_rk2, v_rk4};
n_int  = numel(v_list);

fprintf('\n%-16s %10s %10s %10s %12s\n', 'Method', 'RMSE(m/s)', 'MAE(m/s)', 'MaxAbs', 'FinalAbsErr');
fprintf('%s\n', repmat('-', 1, 62));
for m = 1:n_int
    rm = calc_rmse(v_list{m});
    ma = calc_mae(v_list{m});
    mx = calc_maxabs(v_list{m});
    fe = calc_final(v_list{m});
    fprintf('%-16s %10.4f %10.4f %10.4f %12.4f\n', labels{m}, rm, ma, mx, fe);
end

%% ── 4. Visualization ────────────────────────────────────────────
colors = {'#E74C3C','#E67E22','#F1C40F','#2ECC71','#1ABC9C','#3498DB','#9B59B6','#34495E','#E84393'};
t_min  = t / 60;   % Time → in minutes

% ─ Plot 1: Full Range Speed Comparison ─
figure('Name','IMU Integration Comparison','Position',[100 100 1200 500]);
hold on;
plot(t_min, ref,     'k-',  'LineWidth', 1.5, 'DisplayName', 'Wheel Speed (ref)');
for m = 1:n_int
    plot(t_min, v_list{m}, 'Color', colors{m}, 'LineWidth', 1.0, 'DisplayName', labels{m});
end
hold off;
xlabel('Time [min]'); ylabel('Speed [m/s]');
title('IMU Numerical Integration Comparison - Full Range');
legend('Location','best'); grid on;

% ─ Plot 2: Range Zoom (First 60s) ─
figure('Name','IMU Integration Zoom','Position',[100 650 1200 400]);
move_start_idx = find(ref > 1.0, 1, 'first');
if isempty(move_start_idx), move_start_idx = 1; end
t_move = t(move_start_idx);
idx60 = (t >= t_move) & (t <= t_move + 60);
hold on;
plot(t(idx60), ref(idx60), 'k-', 'LineWidth', 2.0, 'DisplayName', 'Wheel Speed (ref)');
for m = 1:n_int
    plot(t(idx60), v_list{m}(idx60), 'Color', colors{m}, 'LineWidth', 1.2, 'DisplayName', labels{m});
end
hold off;
xlabel('Time [s]'); ylabel('Speed [m/s]');
title('IMU Num. Int. Comparison - 60s Zoom after start');
legend('Location','best'); grid on;

% ─ Plot 3: 4 Major Error Metrics Bar Chart ─
figure('Name','Error Metrics Comparison','Position',[1320 100 900 700]);

% Array calculation for each metric
rmse_vals   = arrayfun(@(m) calc_rmse(v_list{m}), 1:n_int);
mae_vals    = arrayfun(@(m) calc_mae(v_list{m}), 1:n_int);
maxabs_vals = arrayfun(@(m) calc_maxabs(v_list{m}), 1:n_int);
final_vals  = arrayfun(@(m) calc_final(v_list{m}), 1:n_int);

metrics_data = {rmse_vals, mae_vals, maxabs_vals, final_vals};
metrics_titles = {'RMSE', 'MAE', 'MaxAbs Error', 'FinalAbs Error'};

for i = 1:4
    subplot(2,2,i);
    b = bar(metrics_data{i}, 'FaceColor', 'flat');
    
    % Apply the previously specified 9 colors
    for m = 1:n_int
        b.CData(m,:) = hex2rgb(colors{m});
    end
    
    set(gca,'XTickLabel', labels, 'XTickLabelRotation', 25, 'FontSize', 8);
    ylabel('[m/s]'); title([metrics_titles{i}, ' by Method']);
    grid on;
    
    % Dynamic margin so bar text isn't cut off (3% of max value)
    y_max = max(metrics_data{i});
    y_offset = y_max * 0.03; 
    ylim([0, y_max * 1.15]); % Secure top margin for Y-axis
    
    for m = 1:n_int
        text(m, metrics_data{i}(m) + y_offset, sprintf('%.3f', metrics_data{i}(m)), ...
            'HorizontalAlignment','center','FontSize',8,'FontWeight','bold');
    end
end

% ─ Plot 4: Error Time Series ─
figure('Name','Error Time Series','Position',[1320 550 500 400]);
hold on;
for m = 1:n_int
    err = v_list{m} - ref;
    plot(t_min, err, 'Color', colors{m}, 'LineWidth', 0.8, 'DisplayName', labels{m});
end
yline(0,'k--','LineWidth',1);
hold off;
xlabel('Time [min]'); ylabel('Error [m/s]');
title('Estimated Speed Error (Estimated - Wheel Speed)');
legend('Location','best'); grid on;

fprintf('\nGraph output complete.\n');
fprintf('Optimal Method: %s (RMSE = %.4f m/s)\n', labels{find(rmse_vals==min(rmse_vals))}, min(rmse_vals));

%% ── Auxiliary Functions ────────────────────────────────────────────
function rgb = hex2rgb(hex)
    hex = strrep(hex,'#','');
    rgb = [hex2dec(hex(1:2)), hex2dec(hex(3:4)), hex2dec(hex(5:6))] / 255;
end