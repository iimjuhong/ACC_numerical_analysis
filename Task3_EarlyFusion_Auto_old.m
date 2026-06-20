%% =========================================================
%  Task3_EarlyFusion_Auto.m
%  8-State EKF (Extended Kalman Filter) based Early Fusion
%
%  [State Variables (8-State)]
%   X = [x, y, \theta, v, \omega, b_a, b_w, b_yaw]^T
%
%  [Features]
%   - Prevent position divergence by including GPS position (X,Y,Yaw) in measurements
%   - Incorporate yaw rate (\omega) as a state variable (Constant Turn Rate model)
%   - Dynamic switching to ZUPT/DR via R matrix penalty (1e9) in tunnel sections (sim_tunnel_mask)
%   - Auto-optimization of parameters using fminsearch to minimize (Position RMSE + Tunnel Drift)
%   - Apply Joseph form Covariance Update (Ensures symmetry and Positive Definite)
%   - Added: Failure Source Analysis (4 Regions) & Visualization
% =========================================================

fprintf('\n=========================================================\n');
fprintf(' [Task3] 8-State EKF Early Fusion (Auto-Tuning & Analysis)\n');
fprintf('=========================================================\n\n');

%% ── 1. Prerequisites and Data Preparation ───────────────────────────
required = {'t','dt','N','accel','spd2d','whl_avg','yaw_imu','data', ...
            'v_best','yaw_best','task1_sim_tunnel_mask'};
for i = 1:length(required)
    if ~exist(required{i},'var')
        error('Missing required variable ''%s''. Please run Task_run_all.m first.', required{i});
    end
end

% 1.1 Data Copy and Unit Conversion
accel_z   = accel(:);
yaw_imu_z = -yaw_imu(:) * (pi/180); % Unify ENU signs (rad/s)
whl_z     = whl_avg(:);
spd2d_z   = spd2d(:);
tun_mask  = logical(task1_sim_tunnel_mask(:));

% 1.2 GPS X, Y Conversion
lat = data.PosLat(:);
lon = data.PosLon(:);
v0_idx = find(lat > 0 & spd2d_z > 1.0, 1, 'first');
if isempty(v0_idx), v0_idx = 1; end

lat0 = lat(v0_idx);
lon0 = lon(v0_idx);
Re = 6371000;
gps_x = Re * cos(lat0*pi/180) .* (lon - lon0) * (pi/180);
gps_y = Re * (lat - lat0) * (pi/180);
gps_yaw = pi/2 - deg2rad(data.AngleHeading(:));

% Set GPS values in failure/shadow sections to NaN 
mx = gps_x; mx(tun_mask) = NaN;
my = gps_y; my(tun_mask) = NaN;
myaw = gps_yaw; myaw(tun_mask) = NaN;
mv = spd2d_z; mv(tun_mask) = NaN;

%% ── 2. fminsearch Parameter Optimization (Downsampled) ──────────
fprintf('[1/5] Auto-optimizing 8-State EKF based on fminsearch...\n');

% Downsampling (for speed)
DS = 10; 
ds_idx = 1:DS:N;
dt_ds = dt * DS;

% Tuning target parameters p = [Q_v, Q_omega, Q_bias, R_gps_pos, R_whl]
p0 = [1e-2, 1e-4, 1e-7, 2.0, 0.5];

% Evaluation mask (sections outside tunnel)
eval_mask_ds = ~tun_mask(ds_idx) & (lat(ds_idx) > 0);
te_idx_ds = find(tun_mask(ds_idx), 1, 'last');

cost_func = @(p) ekf_cost_8state(abs(p), gps_x(ds_idx), gps_y(ds_idx), ...
    mx(ds_idx), my(ds_idx), myaw(ds_idx), mv(ds_idx), ...
    whl_z(ds_idx), accel_z(ds_idx), yaw_imu_z(ds_idx), tun_mask(ds_idx), ...
    dt_ds, max(1,round(v0_idx/DS)), length(ds_idx), eval_mask_ds, te_idx_ds);

opts = optimset('Display','iter','MaxIter',100,'MaxFunEvals',300,'TolFun',1e-4);
p_opt = abs(fminsearch(cost_func, p0, opts));

fprintf('\n   ▶ Optimal parameters derived:\n');
fprintf('      Q_v      = %.2e\n', p_opt(1));
fprintf('      Q_omega  = %.2e\n', p_opt(2));
fprintf('      Q_bias   = %.2e\n', p_opt(3));
fprintf('      R_gps    = %.2f\n', p_opt(4));
fprintf('      R_whl    = %.2f\n', p_opt(5));

%% ── 3. Run 8-State EKF on Full Data ───────────────
fprintf('\n[2/5] Running 8-State EKF on Full Scale data...\n');
[X_ef, Y_ef, Yaw_ef, v_ef, w_ef, ba_ef, bw_ef, byaw_ef] = run_8state_ekf( ...
    mx, my, myaw, mv, whl_z, accel_z, yaw_imu_z, tun_mask, dt, v0_idx, N, p_opt);

%% ── 4. Generate Late Fusion Baseline (for comparison) ───────────────
fprintf('[3/5] Generating Late Fusion (v_best + yaw_best) trajectory...\n');
X_lf = zeros(N,1); Y_lf = zeros(N,1); Yaw_lf = zeros(N,1);
X_lf(v0_idx)   = gps_x(v0_idx);
Y_lf(v0_idx)   = gps_y(v0_idx);
Yaw_lf(v0_idx) = gps_yaw(v0_idx);

yw_best_rad = -yaw_best(:) * (pi/180);
for k = v0_idx+1:N
    Yaw_lf(k) = Yaw_lf(k-1) + yw_best_rad(k-1) * dt;
    X_lf(k)   = X_lf(k-1)   + v_best(k-1) * cos(Yaw_lf(k)) * dt;
    Y_lf(k)   = Y_lf(k-1)   + v_best(k-1) * sin(Yaw_lf(k)) * dt;
end

%% ── 5. Error Analysis by Failure Source (4 Regions) ────────────────
fprintf('[4/5] Analyzing Position Error by Failure Source...\n');

% 5.1 Define Failure Masks
if exist('task1_gps_only_mask','var')
    gps_only_mask = logical(task1_gps_only_mask(:)) & ~tun_mask;
else
    gps_only_mask = false(N,1);
end
outage_mask = tun_mask | gps_only_mask;

yaw_fail_mask = false(N,1);
if exist('fail_ranges_full','var') && ~isempty(fail_ranges_full)
    for rr=1:size(fail_ranges_full,1)
        ys=max(1,min(N,round(fail_ranges_full(rr,1))));
        ye=max(1,min(N,round(fail_ranges_full(rr,2))));
        if ye>=ys, yaw_fail_mask(ys:ye)=true; end
    end
elseif exist('fail_s_full','var') && exist('fail_e_full','var')
    ys=max(1,min(N,round(fail_s_full)));
    ye=max(1,min(N,round(fail_e_full)));
    if ye>=ys, yaw_fail_mask(ys:ye)=true; end
end

rgnLab  = {'Tunnel/GPS outage', 'GPS-only', 'Yaw sensor-only', 'GPS+Yaw combined'};
rgnMask = {tun_mask & ~yaw_fail_mask, gps_only_mask & ~yaw_fail_mask, ...
           yaw_fail_mask & ~outage_mask, yaw_fail_mask & outage_mask};

% 5.2 Calculate Final Drift for Late vs Early
attrFinLF = nan(4,1);
attrFinEF = nan(4,1);

for rr=1:4
    idxR = find(rgnMask{rr} & isfinite(gps_x) & isfinite(gps_y) & (lat>0));
    if isempty(idxR), continue; end
    exy_lf = sqrt((X_lf(idxR)-gps_x(idxR)).^2 + (Y_lf(idxR)-gps_y(idxR)).^2);
    exy_ef = sqrt((X_ef(idxR)-gps_x(idxR)).^2 + (Y_ef(idxR)-gps_y(idxR)).^2);
    
    attrFinLF(rr) = exy_lf(end);
    attrFinEF(rr) = exy_ef(end);
end

fprintf('\n [Final Position Error by Failure Source (m)]\n');
fprintf(' %-22s %15s %15s\n','Region','Late Baseline','Early (8-State)');
fprintf('%s\n',repmat('-',1,55));
for rr=1:4
    if isnan(attrFinEF(rr))
        fprintf(' %-22s %15s %15s\n', rgnLab{rr}, 'N/A', 'N/A');
    else
        fprintf(' %-22s %15.3f %15.3f\n', rgnLab{rr}, attrFinLF(rr), attrFinEF(rr));
    end
end

%% ── 6. Result Visualization (Figure) ───────────────────────────
fprintf('[5/5] Visualizing results...\n');

% Figure 1: Trajectory Comparison
figure('Name', 'Early Fusion (8-State) vs Late Fusion', 'Position', [100, 100, 1200, 500]);
subplot(1,2,1);
hold on;
valid_gps = ~tun_mask & (lat > 0);
plot(gps_x(valid_gps), gps_y(valid_gps), '.', 'Color', [0.7 0.7 0.7], 'MarkerSize', 3, 'DisplayName', 'GPS Truth');
plot(X_lf, Y_lf, 'b-', 'LineWidth', 1.5, 'DisplayName', 'Late Fusion Baseline');
plot(X_ef, Y_ef, 'r-', 'LineWidth', 2.0, 'DisplayName', 'Early Fusion (8-State EKF)');

tun_s = find(tun_mask, 1, 'first');
tun_e = find(tun_mask, 1, 'last');
if ~isempty(tun_s) && ~isempty(tun_e)
    plot(gps_x(tun_s:tun_e), gps_y(tun_s:tun_e), 'm--', 'LineWidth', 1.5, 'DisplayName', 'Tunnel Area');
    plot(gps_x(tun_s), gps_y(tun_s), 'go', 'MarkerSize', 8, 'LineWidth', 2, 'DisplayName', 'Tunnel Start');
    plot(gps_x(tun_e), gps_y(tun_e), 'ks', 'MarkerSize', 8, 'LineWidth', 2, 'DisplayName', 'Tunnel End');
end
hold off;
xlabel('Local X [m]'); ylabel('Local Y [m]');
title('8-State EKF Early Fusion vs Late Fusion Trajectory');
legend('Location', 'best');
axis equal; grid on;

% Figure 1 - Subplot 2: Tunnel Zoom-in
subplot(1,2,2);
hold on;
if ~isempty(tun_s) && ~isempty(tun_e)
    idxZ = max(1, tun_s-800) : min(N, tun_e+800);
    plot(gps_x(idxZ), gps_y(idxZ), 'k.', 'MarkerSize', 3, 'DisplayName', 'GPS');
    plot(X_lf(idxZ), Y_lf(idxZ), 'b-', 'LineWidth', 1.5, 'DisplayName', 'Late Fusion Baseline');
    plot(X_ef(idxZ), Y_ef(idxZ), 'r-', 'LineWidth', 2.0, 'DisplayName', 'Early Fusion (8-State EKF)');
    
    buf = 300;
    xlim([min(X_ef(idxZ))-buf, max(X_ef(idxZ))+buf]);
    ylim([min(Y_ef(idxZ))-buf, max(Y_ef(idxZ))+buf]);
end
hold off;
xlabel('Local X [m]'); ylabel('Local Y [m]');
title('Tunnel Section Zoom-in');
legend('Location', 'best');
axis equal; grid on;

% Figure 2: Failure Source Bar Chart
figure('Name', 'Failure Source Attribution', 'Position', [150, 150, 800, 500]);
b_data = [attrFinLF, attrFinEF];
b_chart = bar(b_data, 'grouped');
b_chart(1).FaceColor = [0.2 0.5 0.9]; % Blue for Late Fusion
b_chart(2).FaceColor = [0.9 0.3 0.3]; % Red for Early Fusion
b_chart(1).DisplayName = 'Late Fusion Baseline';
b_chart(2).DisplayName = 'Early Fusion (8-State)';

set(gca, 'XTickLabel', rgnLab, 'XTickLabelRotation', 15, 'FontSize', 10);
ylabel('Final Position Error [m]', 'FontWeight', 'bold');
title('Robustness Verification: Final Error by Failure Source', 'FontWeight', 'bold', 'FontSize', 12);
grid on; legend('Location', 'best');

% Add value labels on top of bars
for i = 1:size(b_data, 1)
    for j = 1:size(b_data, 2)
        if ~isnan(b_data(i,j))
            x_pos = b_chart(j).XEndPoints(i);
            y_pos = b_data(i,j);
            text(x_pos, y_pos + max(b_data(:))*0.02, sprintf('%.1f', y_pos), ...
                'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', ...
                'FontSize', 9, 'FontWeight', 'bold');
        end
    end
end

fprintf('\n[Complete] Task3_EarlyFusion_Auto execution finished.\n');

%% ── 7. Export for Task4 ───────────────────────────────────────────
ef_X = X_ef; 
ef_Y = Y_ef;
ef_Yaw = Yaw_ef;

% ── eval_mask: Late Fusion과 동일한 기준으로 통일 ──────────────
%   Late Fusion: 터널 + GPS 불량 구간 모두 제외
%   (이전: 터널만 제외하여 Early Fusion이 유리한 조건에서 평가받는 문제 수정)
if exist('task1_gps_only_mask','var') && length(task1_gps_only_mask) >= N
    gps_only_ef = logical(task1_gps_only_mask(1:N)) & ~tun_mask;
else
    gps_only_ef = false(N,1);
end
eval_mask_full = ~tun_mask & ~gps_only_ef & (gps_x~=0) & (lat > 0);

ef_rmse = sqrt(mean((X_ef(eval_mask_full)-gps_x(eval_mask_full)).^2 + (Y_ef(eval_mask_full)-gps_y(eval_mask_full)).^2));
ef_drift = 0;
if ~isempty(tun_e)
    ef_drift = sqrt((X_ef(tun_e)-gps_x(tun_e))^2 + (Y_ef(tun_e)-gps_y(tun_e))^2);
end
% E1, E2는 실제 계산값 없음 (Task4 그래프에서 제거 처리됨)
ef_rmse_all  = [NaN, NaN, ef_rmse];
ef_drift_all = [NaN, NaN, ef_drift];
tsE = find(tun_mask,1,'first');
teE = tun_e;
evalE = eval_mask_full;
gpsXE = gps_x;
gpsYE = gps_y;

%% =======================================================================
%  [Local Function] 8-State EKF Core
% =======================================================================
function [X, Y, Yaw, V, W, Ba, Bw, Byaw] = run_8state_ekf(mx, my, myaw, mv, whl, acc, yaw_imu, tun_mask, dt, v0_idx, N, param)
    % Decompose parameters with safety lower bounds to prevent overfitting to 0
    q_v      = max(param(1), 1e-6);
    q_omega  = max(param(2), 1e-8);
    q_bias   = max(param(3), 1e-10);
    r_gpspos = max(param(4), 0.5);  % Enforce minimum GPS variance
    r_whl    = max(param(5), 0.1);

    % State arrays
    X = zeros(N,1); Y = zeros(N,1); Yaw = zeros(N,1);
    V = zeros(N,1); W = zeros(N,1);
    Ba = zeros(N,1); Bw = zeros(N,1); Byaw = zeros(N,1);

    % Initialization
    X(v0_idx)   = mx(v0_idx);
    Y(v0_idx)   = my(v0_idx);
    Yaw(v0_idx) = myaw(v0_idx);
    V(v0_idx)   = max(mv(v0_idx), 0);
    W(v0_idx)   = yaw_imu(v0_idx);

    P = eye(8) * 10;
    P(6:8, 6:8) = eye(3) * 0.01;

    Q = diag([1e-4, 1e-4, 1e-4, q_v, q_omega, q_bias, q_bias, q_bias]);

    % Observation matrix (Always same size)
    H = [1 0 0 0 0 0 0 0;  % z1: x_gps
         0 1 0 0 0 0 0 0;  % z2: y_gps
         0 0 1 0 0 0 0 0;  % z3: yaw_gps
         0 0 0 1 0 0 0 0;  % z4: spd2d
         0 0 0 1 0 0 1 0;  % z5: whl
         0 0 0 0 1 0 0 1]; % z6: yaw_imu

    for k = v0_idx+1 : N
        xk = [X(k-1); Y(k-1); Yaw(k-1); V(k-1); W(k-1); Ba(k-1); Bw(k-1); Byaw(k-1)];

        % ── 1. Prediction ──
        v_p = xk(4) + (acc(k-1) - xk(6)) * dt;
        v_p = max(v_p, 0); 
        yaw_p = xk(3) + xk(5) * dt;

        xp = zeros(8,1);
        xp(1) = xk(1) + v_p * cos(yaw_p) * dt;
        xp(2) = xk(2) + v_p * sin(yaw_p) * dt;
        xp(3) = yaw_p;
        xp(4) = v_p;
        xp(5) = xk(5);  % \omega_{k+1} = \omega_k
        xp(6) = xk(6);
        xp(7) = xk(7);
        xp(8) = xk(8);

        % Jacobian F
        F = eye(8);
        F(1,3) = -v_p * sin(yaw_p) * dt;
        F(1,4) =  cos(yaw_p) * dt;
        F(1,5) = -v_p * sin(yaw_p) * dt^2;
        F(1,6) = -cos(yaw_p) * dt^2;
        F(2,3) =  v_p * cos(yaw_p) * dt;
        F(2,4) =  sin(yaw_p) * dt;
        F(2,5) =  v_p * cos(yaw_p) * dt^2;
        F(2,6) = -sin(yaw_p) * dt^2;
        F(3,5) =  dt;
        F(4,6) = -dt;

        Pp = F * P * F' + Q;
        Pp = (Pp + Pp') / 2;

        % ── 2. Measurement ──
        % Apply R matrix penalty during tunnel/GPS outage
        R = diag([r_gpspos, r_gpspos, 0.3, 0.5, r_whl, 0.1]);
        if tun_mask(k) || isnan(mx(k))
            R(1,1) = 1e9; % GPS X
            R(2,2) = 1e9; % GPS Y
            R(3,3) = 1e9; % GPS Yaw
            R(4,4) = 1e9; % GPS Speed
        end

        % ZUPT (Maximize wheel speed observation reliability when stopped)
        z_whl = whl(k);
        if z_whl < 0.1 && (isnan(mv(k)) || mv(k) < 0.1)
            R(5,5) = 1e-6; 
        end

        z = [mx(k); my(k); myaw(k); mv(k); z_whl; yaw_imu(k)];
        
        % NaN handling (Fill missing values with predictions to make Innovation 0)
        if isnan(z(1)), z(1) = xp(1); end
        if isnan(z(2)), z(2) = xp(2); end
        if isnan(z(3)), z(3) = xp(3); end
        if isnan(z(4)), z(4) = xp(4); end

        z_hat = H * xp;
        y_res = z - z_hat;
        
        % Normalize angle residuals
        y_res(3) = atan2(sin(y_res(3)), cos(y_res(3)));

        % ── 3. Update (Joseph Form) ──
        S = H * Pp * H' + R;
        S = (S + S') / 2;
        K = Pp * H' / S;
        
        xn = xp + K * y_res;
        
        % Joseph Form Covariance Update: P = (I - KH)P(I - KH)' + KRK'
        IKH = eye(8) - K * H;
        P = IKH * Pp * IKH' + K * R * K';
        P = (P + P') / 2;

        % Normalize and save states
        xn(3) = atan2(sin(xn(3)), cos(xn(3)));
        xn(4) = max(xn(4), 0);
        
        X(k) = xn(1); Y(k) = xn(2); Yaw(k) = xn(3);
        V(k) = xn(4); W(k) = xn(5);
        Ba(k)= xn(6); Bw(k)= xn(7); Byaw(k)= xn(8);
    end
end

%% =======================================================================
%  [Local Function] Cost Function
% =======================================================================
function cost = ekf_cost_8state(param, rx, ry, mx, my, myaw, mv, whl, acc, yaw_imu, tun_mask, dt, v0_idx, N, eval_mask, te_idx)
    try
        [X, Y] = run_8state_ekf(mx, my, myaw, mv, whl, acc, yaw_imu, tun_mask, dt, v0_idx, N, param);
        
        % 1. Position RMSE
        rmse_xy = sqrt(mean((X(eval_mask) - rx(eval_mask)).^2 + (Y(eval_mask) - ry(eval_mask)).^2));
        
        % 2. Tunnel Drift (Error at end point)
        drift = 0;
        if ~isempty(te_idx) && te_idx < N
            drift = sqrt((X(te_idx) - rx(te_idx))^2 + (Y(te_idx) - ry(te_idx))^2);
        end
        
        cost = rmse_xy + drift * 5.0; % 5x weight on Drift
        if isnan(cost) || isinf(cost), cost = 1e8; end
    catch
        cost = 1e8;
    end
end
