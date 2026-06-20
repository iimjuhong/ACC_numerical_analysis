%% =========================================================
%  Task1_advanced.m  (v5 - Auto Selection)
%  Highest precision longitudinal speed estimation
%  - Parallel auto-optimization of 5 algorithms (fminbnd / fminsearch)
%  - 3-State AKF (Simultaneous estimation of IMU bias + Wheel bias)
%  - Virtual tunnel dead reckoning severe test
%  - Auto Export of v_best / b_a_best to pass to Task3 (2D EKF)
%  =========================================================
%  ※ Task1_main.m must be run first.
%  =========================================================

fprintf('\n=== [Task1-Advanced] Auto-optimization of 5 Sensor Fusion Algorithms ===\n');

%% ── Optimization Speed Settings ─────────────────────────────────────
% DS=1: Use all data (Highest accuracy, slow)
% DS=10: 1/10 downsample (Approx. 10x faster, negligible accuracy loss)
DS = 10;
OPT_ITER = 20;   % Optimization iteration count (20=Fast, 60=Accurate)

%% ── 1. Load GPS Quality Data & Pack into Structure ──────────────
fprintf('1) Loading GPS quality data and building structure...\n');
tmp = load('testset1.mat', 'VelEastStdev', 'VelNorthStdev', 'HDOP', 'GpsNumSats');

% ── Downsampling Indices ─────────────────────────────────────
ds_idx = 1:DS:N;
N_ds   = length(ds_idx);
dt_ds  = dt * DS;

d.N   = N_ds;  d.dt  = dt_ds;
d.v0  = v0;
d.accel   = accel(ds_idx);
d.whl_avg = whl_avg(ds_idx);
d.spd2d   = spd2d(ds_idx);
d.whl_fl  = whl_fl(ds_idx);  d.whl_fr = whl_fr(ds_idx);
d.whl_rl  = whl_rl(ds_idx);  d.whl_rr = whl_rr(ds_idx);

% 1-sec moving average GPS smoothing to prevent overfitting (Downsampled)
d.spd_smoothed = movmean(spd2d(ds_idx), round(100/DS));

% ── Safe Array Length Synchronization (Downsampled) ──────────────────
vel_east_std = zeros(N,1); vel_north_std = zeros(N,1);
hdop_arr     = zeros(N,1); num_sats_arr  = zeros(N,1);

len_e = min(N, length(tmp.VelEastStdev));   vel_east_std(1:len_e)  = tmp.VelEastStdev(1:len_e);
len_n = min(N, length(tmp.VelNorthStdev));  vel_north_std(1:len_n) = tmp.VelNorthStdev(1:len_n);
len_h = min(N, length(tmp.HDOP));           hdop_arr(1:len_h)      = tmp.HDOP(1:len_h);
len_s = min(N, length(tmp.GpsNumSats));     num_sats_arr(1:len_s)  = tmp.GpsNumSats(1:len_s);

if len_e < N, vel_east_std(len_e+1:end)  = vel_east_std(len_e);  end
if len_n < N, vel_north_std(len_n+1:end) = vel_north_std(len_n); end
if len_h < N, hdop_arr(len_h+1:end)      = hdop_arr(len_h);      end
if len_s < N, num_sats_arr(len_s+1:end)  = num_sats_arr(len_s);  end

d.hdop     = hdop_arr(ds_idx);
d.num_sats = num_sats_arr(ds_idx);
gps_std_base      = sqrt(vel_east_std(ds_idx).^2 + vel_north_std(ds_idx).^2);
d.gps_var_dynamic = max(gps_std_base.^2, 0.01^2);

% ── Find Valid GPS Range (Downsampled) ───────────────────
t_ds = t(ds_idx);
spd2d_ds = spd2d(ds_idx);
d.first_gps_idx = find(spd2d_ds > 0.5, 1, 'first');
if isempty(d.first_gps_idx), d.first_gps_idx = 1; end
t_gps_active = t_ds(d.first_gps_idx);
fprintf('   Valid GPS Start: %.1f sec (Downsample Index %d)\n', t_gps_active, d.first_gps_idx);

% ── Virtual Tunnel: Auto-search for maximum curve point (Downsampled) ──
yaw_imu_ds = yaw_imu(ds_idx);
smooth_abs_yr = movmean(abs(yaw_imu_ds * pi/180), round(200/DS));
search_end = max(d.first_gps_idx+1, N_ds - round(5000/DS));
[~, local_curve_idx] = max(smooth_abs_yr(d.first_gps_idx:search_end));
curve_center = local_curve_idx + d.first_gps_idx - 1;
tun_s_idx = max(d.first_gps_idx + round(100/DS), curve_center - round(500/DS));
tun_e_idx = min(N_ds, curve_center + round(1500/DS));

d.sim_tunnel_mask = false(N_ds, 1);
d.sim_tunnel_mask(tun_s_idx:tun_e_idx) = true;
fprintf('   Virtual Tunnel: t=%.1f ~ %.1f sec (%.1f sec)\n', ...
    t_ds(tun_s_idx), t_ds(tun_e_idx), t_ds(tun_e_idx)-t_ds(tun_s_idx));

% ── GPS-Only Failure Range: Auto-search for 15s range not overlapping with tunnel ──
GPS_ONLY_DUR_SEC = 15;
gps_only_len_ds = max(3, round(GPS_ONLY_DUR_SEC / dt_ds));
excl_gps_only = false(N_ds,1);
margin_ds = round(30 / dt_ds);
excl_gps_only(max(1,tun_s_idx-margin_ds):min(N_ds,tun_e_idx+margin_ds)) = true;
excl_gps_only(1:min(N_ds, d.first_gps_idx + round(20/dt_ds))) = true;
base_gps_only_cand = (d.whl_avg > 3.0) & (d.spd2d > 3.0) & ~excl_gps_only;
score_gps_only = movmean(d.whl_avg, gps_only_len_ds, 'omitnan');
score_gps_only(~base_gps_only_cand) = -inf;
[~, gps_only_center] = max(score_gps_only);
if ~isfinite(score_gps_only(gps_only_center))
    gps_only_center = min(N_ds-round(gps_only_len_ds/2), tun_e_idx + round(60/dt_ds));
    gps_only_center = max(d.first_gps_idx + round(30/dt_ds), gps_only_center);
end
gps_only_s_idx = max(d.first_gps_idx + round(20/dt_ds), gps_only_center - floor(gps_only_len_ds/2));
gps_only_e_idx = min(N_ds, gps_only_s_idx + gps_only_len_ds - 1);
if any((gps_only_s_idx:gps_only_e_idx) >= tun_s_idx-margin_ds & (gps_only_s_idx:gps_only_e_idx) <= tun_e_idx+margin_ds)
    gps_only_s_idx = max(d.first_gps_idx + round(20/dt_ds), tun_s_idx - margin_ds - gps_only_len_ds);
    gps_only_e_idx = min(N_ds, gps_only_s_idx + gps_only_len_ds - 1);
end

d.gps_only_mask = false(N_ds,1);
d.gps_only_mask(gps_only_s_idx:gps_only_e_idx) = true;
fprintf('   GPS-Only Failure: t=%.1f ~ %.1f sec (%.1f sec)\n', ...
    t_ds(gps_only_s_idx), t_ds(gps_only_e_idx), t_ds(gps_only_e_idx)-t_ds(gps_only_s_idx));

% ── Evaluation Mask ──────────────────────────────────────────
d.eval_mask = (t_ds >= t_gps_active + 20) & (spd2d_ds > 0.5) ...
              & ~d.sim_tunnel_mask & ~d.gps_only_mask;

%% ── 2. Parallel Auto-Optimization of 5 Algorithms ────────────────────
fprintf('\n2) Auto-optimizing 5 filters (fminbnd / fminsearch)...\n');
opt_options = optimset('Display','iter','MaxIter',OPT_ITER,'MaxFunEvals',OPT_ITER*2,'TolFun',1e-5);

% [F1] Complementary Filter  → alpha ∈ [0.5, 0.999]
fprintf('   [F1] Complementary Filter (fminbnd)...\n');
opt_p1 = fminbnd(@(a) adv_run_filter(1, a, d), 0.5, 0.999, opt_options);
fprintf('   → Optimal alpha = %.4f\n\n', opt_p1);

% [F2] 1D Kalman Filter  → R ∈ [0.01, 10]
fprintf('   [F2] 1D Kalman Filter (fminbnd)...\n');
opt_p2 = fminbnd(@(r) adv_run_filter(2, r, d), 0.01, 10.0, opt_options);
fprintf('   → Optimal R = %.4f\n\n', opt_p2);

% [F3] 2-State Standard KF  → [R_gps, R_whl]
fprintf('   [F3] 2-State Standard KF (fminsearch)...\n');
opt_p3 = fminsearch(@(p) adv_run_filter(3, abs(p), d), [0.05, 0.1], opt_options);
opt_p3 = abs(opt_p3);
fprintf('   → Optimal R_gps=%.4f, R_whl=%.4f\n\n', opt_p3(1), opt_p3(2));

% [F4] 2-State Adaptive KF  → [SlipW, MahaThr, Q_ba]
fprintf('   [F4] 2-State Adaptive KF (fminsearch)...\n');
opt_p4 = fminsearch(@(p) adv_run_filter(4, abs(p), d), [100, 5.0, 1e-6], opt_options);
opt_p4 = abs(opt_p4);
fprintf('   → Optimal SlipW=%.1f, MahaThr=%.2f, Q_ba=%.2e\n\n', opt_p4(1), opt_p4(2), opt_p4(3));

% [F5] 3-State Adaptive KF  → [SlipW, MahaThr, Q_ba, Q_bw]
fprintf('   [F5] 3-State Adaptive KF (fminsearch)...\n');
opt_p5 = fminsearch(@(p) adv_run_filter(5, abs(p), d), [100, 5.0, 1e-6, 1e-4], opt_options);
opt_p5 = abs(opt_p5);
fprintf('   → Optimal SlipW=%.1f, MahaThr=%.2f, Q_ba=%.2e, Q_bw=%.2e\n\n', opt_p5(1), opt_p5(2), opt_p5(3), opt_p5(4));

%% ── 3. Re-simulation of the entire range with optimal parameters (Full Data) ──
fprintf('3) Re-simulating entire range with optimized parameters...\n');
% Optimization used downsampling, but final results use full data
d_full.N   = N;   d_full.dt  = dt;
d_full.v0  = v0;  d_full.accel = accel;
d_full.whl_avg = whl_avg;  d_full.spd2d = spd2d;
d_full.whl_fl  = whl_fl;   d_full.whl_fr = whl_fr;
d_full.whl_rl  = whl_rl;   d_full.whl_rr = whl_rr;
d_full.spd_smoothed = movmean(spd2d, 100);
d_full.hdop     = hdop_arr;
d_full.num_sats = num_sats_arr;
d_full.gps_var_dynamic = max((sqrt(vel_east_std.^2 + vel_north_std.^2)).^2, 0.01^2);
d_full.first_gps_idx = find(spd2d > 0.5, 1, 'first');
if isempty(d_full.first_gps_idx), d_full.first_gps_idx = 1; end
% Convert tunnel mask to full size
d_full.sim_tunnel_mask = false(N,1);
tun_s_full = ds_idx(min(tun_s_idx, length(ds_idx)));
tun_e_full = ds_idx(min(tun_e_idx, length(ds_idx)));
d_full.sim_tunnel_mask(tun_s_full:tun_e_full) = true;
d_full.gps_only_mask = false(N,1);
gps_only_s_full = ds_idx(min(gps_only_s_idx, length(ds_idx)));
gps_only_e_full = ds_idx(min(gps_only_e_idx, length(ds_idx)));
d_full.gps_only_mask(gps_only_s_full:gps_only_e_full) = true;
d_full.eval_mask = (t >= t_gps_active + 20) & (spd2d > 0.5) ...
                   & ~d_full.sim_tunnel_mask & ~d_full.gps_only_mask;

[~, v1, ~,   ~  ] = adv_run_filter(1, opt_p1, d_full);
[~, v2, ~,   ~  ] = adv_run_filter(2, opt_p2, d_full);
[~, v3, b_a3,~  ] = adv_run_filter(3, opt_p3, d_full);
[~, v4, b_a4,~  ] = adv_run_filter(4, opt_p4, d_full);
[~, v5, b_a5,b_w5] = adv_run_filter(5, opt_p5, d_full);

%% ── 4. Quantitative Evaluation (Global RMSE + Tunnel Max Drift) ───────────
fprintf('\n========================================================================\n');
fprintf(' [A] Global Valid GPS Range RMSE (vs Speed2D)\n');
fprintf('------------------------------------------------------------------------\n');
filter_names = {'F1 Comp Filter','F2 1D KF','F3 2-State Std','F4 2-State AKF','F5 3-State AKF'};
v_list = {v1, v2, v3, v4, v5};
rmse_global = zeros(1,5);
for m = 1:5
    rmse_global(m) = sqrt(mean((v_list{m}(d_full.eval_mask) - spd2d(d_full.eval_mask)).^2));
    fprintf('  %-20s : %.4f m/s\n', filter_names{m}, rmse_global(m));
end

gt_tunnel = spd2d(d_full.sim_tunnel_mask);
fprintf('\n [B] Virtual Tunnel Dead Reckoning Max Drift\n');
fprintf('------------------------------------------------------------------------\n');
max_drift = zeros(1,5);
for m = 1:5
    max_drift(m) = max(abs(v_list{m}(d_full.sim_tunnel_mask) - gt_tunnel));
    fprintf('  %-20s : %.4f m/s\n', filter_names{m}, max_drift(m));
end

gt_gps_only = spd2d(d_full.gps_only_mask);
fprintf('\n [C] GPS-Only Failure Range Max Drift\n');
fprintf('------------------------------------------------------------------------\n');
gps_only_drift = zeros(1,5);
for m = 1:5
    gps_only_drift(m) = max(abs(v_list{m}(d_full.gps_only_mask) - gt_gps_only));
    fprintf('  %-20s : %.4f m/s\n', filter_names{m}, gps_only_drift(m));
end
fprintf('========================================================================\n');

%% ── Auto Selection of Optimal Filter for Task3 Export ──────────────────
% Step 1: Calculate composite score (Drift 70%, RMSE 30%)
% Reason for prioritizing Drift: Autonomous driving must pass through tunnels,
% so performance during GPS outage is more critical than accuracy when GPS is valid.
w_drift = 0.7;  w_rmse = 0.3;
speed_fail_drift = max(max_drift, gps_only_drift);
scores = w_drift * speed_fail_drift + w_rmse * rmse_global;

% Step 2: Remove overfitted filters
% Filters with RMSE < 0.01 are considered overfitted, blindly trusting GPS
% → This is confirmed by F3's actual behavior of diverging when GPS is blocked
fprintf('\n--- Auto Selection Process ---\n');
for m = 1:5
    if rmse_global(m) < 0.01
        scores(m) = 1e6;
        fprintf('  %-20s → Overfitting detected (RMSE=%.4f), excluded from selection\n', ...
            filter_names{m}, rmse_global(m));
    end
end

% Step 3: Select filter with minimum composite score
[~, best_idx] = min(scores);
fprintf('\n→ Auto-selected v_best: %s\n', filter_names{best_idx});
fprintf('   Drift-weighted composite score: %.4f (Reflects max drift between tunnel/GPS-only)\n', scores(best_idx));

% Step 4: Export
v_list_full = {v1, v2, v3, v4, v5};
b_a_list    = {zeros(N,1), zeros(N,1), b_a3, b_a4, b_a5};
b_w_list    = {zeros(N,1), zeros(N,1), zeros(N,1), zeros(N,1), b_w5};

v_best   = v_list_full{best_idx};
b_a_best = b_a_list{best_idx};
b_w_best = b_w_list{best_idx};
fprintf('   Task3 Export: v_best, b_a_best, b_w_best generated successfully\n');

%% ── 5. Visualization ────────────────────────────────────────────
t_min = t / 60;
colors_f = {'#95A5A6','#3498DB','#E67E22','#2ECC71','#E74C3C'};
lw = [1.0, 1.0, 1.0, 1.2, 2.0];

% ── Plot 1: Tunnel Range Speed Trajectory Comparison ─
figure('Name','[F] Tunnel Dead Reckoning Test','Position',[50 50 1300 550]);
idx_p = max(1, tun_s_full-600) : min(N, tun_e_full+600);
hold on;
patch([t(tun_s_full),t(tun_e_full),t(tun_e_full),t(tun_s_full)], ...
      [-5 -5 60 60], [1 0.8 0.8], 'EdgeColor','none','FaceAlpha',0.4,'HandleVisibility','off');
plot(t(idx_p), spd2d(idx_p), 'k-', 'LineWidth', 2.5, 'DisplayName', 'GPS Speed2D (ref)');
for m = 1:5
    plot(t(idx_p), v_list{m}(idx_p), 'Color', hex2rgb_adv(colors_f{m}), ...
        'LineWidth', lw(m), 'DisplayName', sprintf('%s (Drift=%.3f)', filter_names{m}, max_drift(m)));
end
hold off;
xlim([t(idx_p(1)), t(idx_p(end))]);
ylim([max(0, min(spd2d(idx_p))-2), max(spd2d(idx_p))+3]);
xlabel('Time [s]'); ylabel('Speed [m/s]');
title('Virtual Tunnel Dead Reckoning Severe Test (Red Shade = GPS Outage)');
legend('Location','best'); grid on;

% ── Plot 1-2: GPS-Only Failure Range Speed Trajectory Comparison ─
figure('Name','[F] GPS-Only Failure Test','Position',[80 80 1300 550]);
idx_g = max(1, gps_only_s_full-600) : min(N, gps_only_e_full+600);
hold on;
patch([t(gps_only_s_full),t(gps_only_e_full),t(gps_only_e_full),t(gps_only_s_full)], ...
      [-5 -5 60 60], [0.85 0.90 1.0], 'EdgeColor','none','FaceAlpha',0.45,'HandleVisibility','off');
plot(t(idx_g), spd2d(idx_g), 'k-', 'LineWidth', 2.5, 'DisplayName', 'GPS Speed2D (ref)');
for m = 1:5
    plot(t(idx_g), v_list{m}(idx_g), 'Color', hex2rgb_adv(colors_f{m}), ...
        'LineWidth', lw(m), 'DisplayName', sprintf('%s (GPS-only Drift=%.3f)', filter_names{m}, gps_only_drift(m)));
end
hold off;
xlim([t(idx_g(1)), t(idx_g(end))]);
ylim([max(0, min(spd2d(idx_g))-2), max(spd2d(idx_g))+3]);
xlabel('Time [s]'); ylabel('Speed [m/s]');
title('Speed Estimation Comparison in GPS-Only Failure Range (Blue Shade = GPS Blocked)');
legend('Location','best'); grid on;

% ── Plot 2: Global Error Time Series ─
figure('Name','[F] Global Error Time Series','Position',[50 650 1300 400]);
hold on;
for m = [2, 5]   % Representative comparison: 1D KF vs 3-State AKF
    err_sm = movmean(v_list{m} - spd2d, 50);
    plot(t_min, err_sm, 'Color', hex2rgb_adv(colors_f{m}), ...
        'LineWidth', 1.2, 'DisplayName', sprintf('%s (RMSE=%.4f)', filter_names{m}, rmse_global(m)));
end
yline(0,'k--','LineWidth',1.5); hold off;
xlabel('Time [min]'); ylabel('Error [m/s]');
title('Global Valid GPS Range Estimation Error Comparison (50-pt Moving Average)');
legend('Location','best'); grid on;

% ── Plot 3: 3-State AKF Simultaneous Bias Tracking ─
figure('Name','[F] 3-State AKF Bias Tracking','Position',[1370 50 600 500]);
subplot(2,1,1);
plot(t_min, b_a5, 'r-', 'LineWidth', 1.2);
xlabel('Time [min]'); ylabel('[m/s²]');
title('F5: Real-time IMU Acceleration Bias (b_a) Tracking'); grid on;

subplot(2,1,2);
plot(t_min, b_w5, 'b-', 'LineWidth', 1.2);
xlabel('Time [min]'); ylabel('[m/s]');
title('F5: Real-time Wheel Speed Bias (b_w) Tracking'); grid on;

% ── Plot 4: Comprehensive Benchmark of RMSE + Drift ─
figure('Name','[F] Algorithm Benchmark','Position',[1370 580 800 420]);
subplot(1,3,1);
b1 = bar(rmse_global, 'FaceColor','flat');
for m = 1:5, b1.CData(m,:) = hex2rgb_adv(colors_f{m}); end
set(gca,'XTickLabel',{'F1','F2','F3','F4','F5'},'XTickLabelRotation',0);
ylabel('RMSE [m/s]'); title('Global Speed Error');
grid on;
for m = 1:5
    text(m, rmse_global(m)+0.005, sprintf('%.4f',rmse_global(m)), ...
        'HorizontalAlignment','center','FontSize',8,'FontWeight','bold');
end

subplot(1,3,2);
b2 = bar(max_drift, 'FaceColor','flat');
for m = 1:5, b2.CData(m,:) = hex2rgb_adv(colors_f{m}); end
set(gca,'XTickLabel',{'F1','F2','F3','F4','F5'},'XTickLabelRotation',0);
ylabel('Max Drift [m/s]'); title('Tunnel Drift Defense Capability');
grid on;
for m = 1:5
    text(m, max_drift(m)+0.002, sprintf('%.4f',max_drift(m)), ...
        'HorizontalAlignment','center','FontSize',8,'FontWeight','bold');
end
subplot(1,3,3);
b3 = bar(gps_only_drift, 'FaceColor','flat');
for m = 1:5, b3.CData(m,:) = hex2rgb_adv(colors_f{m}); end
set(gca,'XTickLabel',{'F1','F2','F3','F4','F5'},'XTickLabelRotation',0);
ylabel('Max Drift [m/s]'); title('GPS-only Drift');
grid on;
for m = 1:5
    text(m, gps_only_drift(m)+0.002, sprintf('%.4f',gps_only_drift(m)), ...
        'HorizontalAlignment','center','FontSize',8,'FontWeight','bold');
end
sgtitle('5 Algorithm Auto-Optimization Benchmark Results','FontSize',12,'FontWeight','bold');

% ── Export Outage Ranges for Task3/Task4 ─────────────────────────
task1_sim_tunnel_mask = d_full.sim_tunnel_mask;
task1_gps_only_mask   = d_full.gps_only_mask;
task1_tunnel_range_full = [tun_s_full, tun_e_full];
task1_gps_only_range_full = [gps_only_s_full, gps_only_e_full];
task1_speed_failure_metrics = struct();
task1_speed_failure_metrics.filter_names = filter_names;
task1_speed_failure_metrics.rmse_global = rmse_global;
task1_speed_failure_metrics.tunnel_max_drift = max_drift;
task1_speed_failure_metrics.gps_only_max_drift = gps_only_drift;
task1_speed_failure_metrics.selected_filter = filter_names{best_idx};
fprintf('   Task3/4 Export: task1_sim_tunnel_mask, task1_gps_only_mask generated successfully\n');

fprintf('\n[Task1-Advanced] Complete.\n');

%% ========================================================================
%  Internal Function: 5 Filter Integration Engine (Bug-Fixed)
%  Outputs: [cost, v_out, b_a_out, b_w_out]
%  ※ Always outputs 4 variables → Ignore unused ones with ~ in caller
%% ========================================================================
function [cost, v_out, b_a_out, b_w_out] = adv_run_filter(type, p, d)
    v_out   = zeros(d.N, 1);
    b_a_out = zeros(d.N, 1);
    b_w_out = zeros(d.N, 1);
    v_out(1) = d.v0;

    % ── Initialize State Matrices ────────────────────────────────
    switch type
        case 2  % 1D KF: x = v
            x = d.v0;  P = 1.0;
            Q_kf = 0.01;
            R_kf = max(p(1), 1e-4);          % ★ Bug Fix: Ensure scalar

        case 3  % 2-State Std: x = [v; b_a]
            x = [d.v0; 0];  P = eye(2);
            A = [1, -d.dt; 0, 1];  B = [d.dt; 0];
            H2 = [1,0; 1,0];
            Q2 = [0.01, 0; 0, 1e-6];
            R3 = diag([max(p(2),1e-4), max(p(1),1e-4)]);  % [R_whl, R_gps]

        case 4  % 2-State AKF: x = [v; b_a]
            x = [d.v0; 0];  P = eye(2);
            A = [1, -d.dt; 0, 1];  B = [d.dt; 0];
            H2 = [1,0; 1,0];
            Q4 = [0.01, 0; 0, max(p(3),1e-10)];
            R_whl_base4 = 0.1;
            slip_w4  = max(p(1), 0);
            maha_thr4 = max(p(2), 1.0);

        case 5  % 3-State AKF: x = [v; b_a; b_w]
            x = [d.v0; 0; 0];  P = eye(3);
            A = [1, -d.dt, 0; 0, 1, 0; 0, 0, 1];
            B = [d.dt; 0; 0];
            H3 = [1, 0, 1; 1, 0, 0];   % z = [whl_avg; spd2d]
            Q5 = [0.01, 0, 0; 0, max(p(3),1e-10), 0; 0, 0, max(p(4),1e-10)];
            R_whl_base5 = 0.1;
            slip_w5  = max(p(1), 0);
            maha_thr5 = max(p(2), 1.0);
    end

    % ── Main Loop ────────────────────────────────────────
    for k = 1 : d.N-1
        % ---------- F1: Complementary Filter ----------
        if type == 1
            alpha = max(0.5, min(0.999, p(1)));   % ★ Bug Fix: Scalar clamp
            v_out(k+1) = alpha * (v_out(k) + d.accel(k)*d.dt) ...
                       + (1 - alpha) * d.whl_avg(k+1);
            v_out(k+1) = max(v_out(k+1), 0);
            continue;
        end

        % ---------- Common Prediction ----------
        if type == 2
            xp = x + d.accel(k) * d.dt;
            Pp = P + Q_kf;
        else
            % Removed eval(): directly use A, B defined in switch-case
            xp = A * x + B * d.accel(k);
            switch type
                case 3, Pp = A * P * A' + Q2;
                case 4, Pp = A * P * A' + Q4;
                case 5, Pp = A * P * A' + Q5;
            end
            Pp = (Pp + Pp') / 2;   % Ensure symmetry
        end

        % ── Detect State/Covariance Divergence → Reset (Prevent Singular Matrix) ──────
        if any(~isfinite(xp)) || any(abs(xp) > 1e7)
            xp(1) = max(d.whl_avg(min(k+1, d.N)), 0);
            if length(xp) > 1, xp(2:end) = zeros(length(xp)-1, 1); end
            Pp = eye(size(Pp,1));
        end
        if any(~isfinite(Pp(:))) || any(diag(Pp) < 0)
            Pp = eye(size(Pp,1));
        end

        % ---------- Update ----------
        switch type
            case 2
                K = Pp / (Pp + R_kf);
                x = xp + K * (d.whl_avg(k+1) - xp);
                P = (1 - K) * Pp;

            case 3
                R_curr = R3;
                if d.sim_tunnel_mask(k+1) || d.gps_only_mask(k+1) || k+1 < d.first_gps_idx || d.spd2d(k+1) < 0.1
                    R_curr(2,2) = 1e9;   % GPS blocked
                end
                S  = H2 * Pp * H2' + R_curr;
                S  = (S + S')/2 + eye(2)*1e-9;   % ★ Regularization (Prevent singular matrix)
                K  = Pp * H2' / S;
                x  = xp + K * ([d.whl_avg(k+1); d.spd2d(k+1)] - H2 * xp);
                % ★ Joseph form: Ensure numerical stability
                IKH = eye(2) - K * H2;
                P   = IKH * Pp * IKH' + K * R_curr * K';
                P   = (P + P') / 2;

            case {4, 5}
                v_pred_val = max(xp(1), 0.5);
                if type == 4
                    whl_vals = [d.whl_fl(k+1),d.whl_fr(k+1), ...
                                d.whl_rl(k+1),d.whl_rr(k+1)];
                    whl_ref  = max(whl_vals, 0.5);
                    slip_vals = abs(whl_vals - v_pred_val) ./ whl_ref;
                    max_slip = max(slip_vals);
                    R_wb = R_whl_base4;
                    sw   = slip_w4;  mt = maha_thr4;
                    H_use = H2;
                else
                    whl_vals = [d.whl_fl(k+1),d.whl_fr(k+1), ...
                                d.whl_rl(k+1),d.whl_rr(k+1)];
                    whl_ref  = max(whl_vals, 0.5);
                    slip_vals = abs(whl_vals - v_pred_val) ./ whl_ref;
                    max_slip = max(slip_vals);
                    R_wb = R_whl_base5;
                    sw   = slip_w5;  mt = maha_thr5;
                    H_use = H3;
                end

                if max_slip > 0.05
                    R_w = R_wb * (1 + sw * (max_slip - 0.05)^2);
                else
                    R_w = R_wb;
                end

                % GPS Double Defense (HDOP + Satellites + Mahalanobis)
                is_outage = (k+1 < d.first_gps_idx) || d.sim_tunnel_mask(k+1) || d.gps_only_mask(k+1) || ...
                            d.spd2d(k+1) < 0.1 || d.hdop(k+1) > 3.0 || d.num_sats(k+1) < 4;

                if is_outage
                    R_g = 1e9;
                else
                    R_g_dyn = d.gps_var_dynamic(k+1);
                    innov   = d.spd2d(k+1) - xp(1);
                    S_g_scl = Pp(1,1) + R_g_dyn;
                    if (innov^2 / S_g_scl) > mt^2
                        R_g = 1e9;   % Mahalanobis rejection
                    else
                        R_g = R_g_dyn;
                    end
                end

                R_fused = diag([R_w, R_g]);
                S  = H_use * Pp * H_use' + R_fused;
                S  = (S + S')/2 + eye(2)*1e-9;   % ★ Regularization (Prevent singular matrix)
                K  = Pp * H_use' / S;
                z_meas = [d.whl_avg(k+1); d.spd2d(k+1)];
                x  = xp + K * (z_meas - H_use * xp);
                % ★ Joseph form: Ensure numerical stability
                IKH = eye(size(x,1)) - K * H_use;
                P   = IKH * Pp * IKH' + K * R_fused * K';
                P   = (P + P') / 2;
                % ★ Ensure positive diagonals (Safety net against P divergence)
                P   = P + max(0, -min(diag(P)) + 1e-12) * eye(size(P,1));
        end

        % ---------- ZUPT ----------
        if type >= 2 && d.spd2d(k+1) < 0.1 && d.whl_avg(k+1) < 0.1
            x(1)   = 0;
            P(1,1) = 1e-8;
        end

        % ---------- Save State ----------
        x(1) = max(x(1), 0);
        v_out(k+1) = x(1);
        if type >= 3, b_a_out(k+1) = x(2); end
        if type == 5, b_w_out(k+1) = x(3); end
    end

    % ---------- Cost Function (Smoothed GPS-based RMSE) ----------
    err  = v_out(d.eval_mask) - d.spd_smoothed(d.eval_mask);
    cost = sqrt(mean(err.^2));
    if isnan(cost) || isinf(cost), cost = 1e6; end
end

%% Auxiliary Function: HEX to RGB Conversion
function rgb = hex2rgb_adv(hex)
    hex = strrep(hex, '#', '');
    rgb = [hex2dec(hex(1:2)), hex2dec(hex(3:4)), hex2dec(hex(5:6))] / 255;
end