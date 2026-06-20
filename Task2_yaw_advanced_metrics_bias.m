%% =========================================================
%  Task2_yaw_advanced.m
%  Task 2 Differentiation: 5 Yaw Rate Filters Auto-Optimization
%
%   YF1: Complementary Filter        (alpha)
%   YF2: 1D Kalman Filter            (R)
%   YF3: 2-State Std KF              (R_imu, R_sen)
%   YF4: 2-State Adaptive KF         (R_imu_base, MahaThr, Q_bias)
%   YF5: 3-State Adaptive KF         (R_imu, MahaThr, Q_ba_yaw, Q_bias_sen)
%
%  Features:
%   - YAW_RATE sensor has opposite sign to AngRateZ → Auto sign correction
%   - Utilizes AngAccelZ integration result as a prediction model
%   - Yaw-ZUPT (Forced yaw rate = 0 when stopped)
%   - Severe testing in virtual rotation noise sections (Yaw sensor failure)
%  =========================================================
%  ※ Run sequence: Task1_main.m → Task2_yaw_diff.m → Task2_yaw_int.m
%  =========================================================

fprintf('\n=== [Task2-Adv] 5 Yaw Rate Filters Auto-Optimization ===\n');

%% ── Optimization Speed Settings ─────────────────────────────────────
% If DS_Y / OPT_ITER_Y are specified in an external script, those values are maintained
% For final presentation, OPT_ITER_Y=80 or more is recommended; under 20 is fine for quick testing.
if ~exist('DS_Y','var')
    DS_Y = 10;    % Downsample ratio (10=Fast)
end
if ~exist('OPT_ITER_Y','var')
    OPT_ITER_Y = 150; % Default value for final presentation
end

%% ── Prerequisites ─────────────────────────────────────────────
if ~exist('yaw_diff_best','var') || ~exist('yaw_int_best','var')
    error('Please run Task2_yaw_diff.m / Task2_yaw_int.m first.');
end

%% ── 1. Auto Sign Correction for Yaw Sensor ────────────────────────────
%   Implemented with basic functions instead of corr() (No Toolbox needed)
mask_sign = (whl_avg > 2) & (abs(yaw_imu) < 20) & (abs(yaw_sen) < 20);  % [Modified] Based on wheel speed instead of GPS
x_sign = yaw_imu(mask_sign) - mean(yaw_imu(mask_sign));
y_sign = yaw_sen(mask_sign) - mean(yaw_sen(mask_sign));
sign_check = sign(sum(x_sign .* y_sign));   % Dot product sign = Correlation direction
if sign_check < 0
    yaw_sen_corr = -yaw_sen;
    fprintf('YAW_RATE sensor sign correction applied (multiplied by -1)\n');
else
    yaw_sen_corr = yaw_sen;
    fprintf('YAW_RATE sensor sign used as is\n');
end

%% ── 2. Data Struct Packing + Sensor Input Preprocessing ─────────────
ang_acc_in = load('testset1.mat','AngAccelZ');
ang_acc    = ang_acc_in.AngAccelZ(1:N);

% Remove bias in stopped sections
stop_m   = whl_avg < 0.3;  % [Modified] Based on wheel speed instead of GPS Speed2D
if sum(stop_m) > 10
    acc_bias_y = mean(ang_acc(stop_m));
else
    acc_bias_y = median(ang_acc);
    fprintf('⚠ No stop section → Estimating Yaw bias with global median\n');
end
ang_acc_clean_raw = ang_acc - acc_bias_y;

% [Preprocessing] Rather than forcefully clamping the bias state, first mitigate spike/noise/time-delays in input sensors
%  - raw reference is maintained for evaluation
%  - Only use preprocessed signals for filter measurement inputs
yaw_imu_raw      = yaw_imu;
yaw_sen_corr_raw = yaw_sen_corr;

PREPROC_ON = true;
if PREPROC_ON
    yaw_imu_proc = local_hampel_movmean(yaw_imu_raw, 11, 3.0, 5);
    yaw_sen_proc = local_hampel_movmean(yaw_sen_corr_raw, 11, 3.0, 5);
    ang_acc_clean = local_hampel_movmean(ang_acc_clean_raw, 11, 3.0, 5);

    % Directly search for small time delays between YAW_RATE and AngRateZ without cross-correlation
    lag_mask = (whl_avg > 3) & (abs(yaw_imu_proc) < 25) & (abs(yaw_sen_proc) < 25);
    max_lag_samples = round(0.30/dt);  % ±0.3 sec range
    [best_lag_samples, best_lag_corr] = estimate_lag_basic(yaw_imu_proc, yaw_sen_proc, lag_mask, max_lag_samples);
    yaw_sen_proc = interp1(t, yaw_sen_proc, t + best_lag_samples*dt, 'linear', 'extrap');
    fprintf('Yaw sensor preprocessing ON: Hampel+movmean, YAW_RATE delay correction = %+d samples (%+.3f sec), corr=%.3f\n', ...
        best_lag_samples, best_lag_samples*dt, best_lag_corr);
    fprintf('YF5 sensor disagreement gate ON: If |AngRateZ_pre - YAW_RATE_pre| > 4.0 deg/s, YAW_RATE measurement reliability decreases\n');
else
    yaw_imu_proc = yaw_imu_raw;
    yaw_sen_proc = yaw_sen_corr_raw;
    ang_acc_clean = ang_acc_clean_raw;
    best_lag_samples = 0;
end

% ── Downsampling ───────────────────────────────────────────
ds_idx_y = 1:DS_Y:N;
N_ds_y   = length(ds_idx_y);
dt_ds_y  = dt * DS_Y;

dy.N        = N_ds_y;
dy.dt       = dt_ds_y;
dy.yaw0     = yaw_imu_raw(1);
dy.ang_acc  = ang_acc_clean(ds_idx_y);
dy.yaw_imu  = yaw_imu_proc(ds_idx_y);      % Filter input: preprocessed AngRateZ
dy.yaw_sen  = yaw_sen_proc(ds_idx_y);      % Filter input: preprocessed/time-aligned YAW_RATE
dy.yaw_diff = yaw_diff_best(ds_idx_y);
dy.spd2d    = spd2d(ds_idx_y);
dy.whl_avg  = whl_avg(ds_idx_y);   % [Modified] Wheel speed for Yaw-ZUPT
dy.ref       = yaw_imu_raw(ds_idx_y);       % Evaluation reference: raw AngRateZ
dy.ref_smooth = movmean(yaw_imu_raw(ds_idx_y), round(50/DS_Y));

%% ── 3. Evaluation Mask ───────────────────────────────────────
dy.eval_mask = (whl_avg(ds_idx_y) > 2.0) & (abs(yaw_imu_raw(ds_idx_y)) < 25);

%% ── 4. Set 2 Virtual Yaw Sensor Failure Sections (Severe Test) ───────────
%   Keep the existing failure section with high curvature, and add another peak curvature section.
%   Evaluate robust performance by blocking yaw measurement updates in both sections.
abs_yaw_sm = movmean(abs(yaw_imu_raw(ds_idx_y)), round(100/DS_Y));
t_ds_y = t(ds_idx_y);
valid_peak_search = (whl_avg(ds_idx_y) > 5);

search_lo  = find(valid_peak_search, 1, 'first');
if isempty(search_lo), search_lo = 1; end
search_end_y = max(search_lo+1, N_ds_y - round(5000/DS_Y));
search_mask = false(N_ds_y,1);
search_mask(search_lo:search_end_y) = true;
search_mask = search_mask & valid_peak_search(:);

half_fail_len = round(750/DS_Y);      % 7.5 sec half window → total approx 15 sec
exclude_margin = round(3000/DS_Y);    % Exclude approx ±30 sec to prevent overlapping failures

score1 = abs_yaw_sm;
score1(~search_mask) = -inf;
[~, peak_idx1] = max(score1);
if ~isfinite(score1(peak_idx1))
    peak_idx1 = max(1, min(N_ds_y, round(N_ds_y/2)));
end
fail_s1 = max(1, peak_idx1 - half_fail_len);
fail_e1 = min(N_ds_y, peak_idx1 + half_fail_len);

% Second sensor failure section: the next largest yaw change section excluding the area around the first
score2 = abs_yaw_sm;
score2(~search_mask) = -inf;
ex_s = max(1, fail_s1 - exclude_margin);
ex_e = min(N_ds_y, fail_e1 + exclude_margin);
score2(ex_s:ex_e) = -inf;
[~, peak_idx2] = max(score2);
if ~isfinite(score2(peak_idx2))
    % Exception handling: if no candidates, use the 60 sec mark after the first failure as a fallback
    peak_idx2 = min(N_ds_y, fail_e1 + round(6000/DS_Y));
end
fail_s2 = max(1, peak_idx2 - half_fail_len);
fail_e2 = min(N_ds_y, peak_idx2 + half_fail_len);

fail_ranges_ds = [fail_s1 fail_e1; fail_s2 fail_e2];
fail_ranges_ds = sortrows(fail_ranges_ds, 1);
num_fail_ranges = size(fail_ranges_ds,1);

% Keep original variable name: assign the first failure section to fail_s/fail_e
fail_s = fail_ranges_ds(1,1);
fail_e = fail_ranges_ds(1,2);

dy.fail_mask = false(N_ds_y,1);
for ff = 1:num_fail_ranges
    dy.fail_mask(fail_ranges_ds(ff,1):fail_ranges_ds(ff,2)) = true;
end

fprintf('Successfully set 2 virtual Yaw sensor failure sections\n');
for ff = 1:num_fail_ranges
    fprintf('  #%d: t=%.1f ~ %.1f sec (%.1f sec)\n', ff, ...
        t_ds_y(fail_ranges_ds(ff,1)), t_ds_y(fail_ranges_ds(ff,2)), ...
        t_ds_y(fail_ranges_ds(ff,2)) - t_ds_y(fail_ranges_ds(ff,1)));
end
fprintf('  Total failure mask samples: %.1f%% (%d/%d downsampled samples)\n', ...
    100*sum(dy.fail_mask)/N_ds_y, sum(dy.fail_mask), N_ds_y);

%% ── 5. Auto-Optimization of 5 Filters ───────────────────────────────
fprintf('\nOptimizing 5 Yaw Filters...\n');
opts_y = optimset('Display','iter', ...
                  'MaxIter',OPT_ITER_Y, ...
                  'MaxFunEvals',OPT_ITER_Y*5, ...
                  'TolFun',1e-5, ...
                  'TolX',1e-5);

% [YF1] Comp Filter
fprintf('  [YF1] Comp Filter (fminbnd)...\n');
yp1 = fminbnd(@(a) yaw_filter_run(1, a, dy), 0.5, 0.999, opts_y);
fprintf('   → alpha=%.4f\n\n', yp1);

% [YF2] 1D KF
fprintf('  [YF2] 1D KF (fminbnd)...\n');
yp2 = fminbnd(@(r) yaw_filter_run(2, r, dy), 0.01, 10.0, opts_y);
fprintf('   → R=%.4f\n\n', yp2);

% [YF3] 2-State Std
fprintf('  [YF3] 2-State Std (fminsearch)...\n');
yp3 = abs(fminsearch(@(p) yaw_filter_run(3, abs(p), dy), [0.05, 0.1], opts_y));
fprintf('   → R_imu=%.4f, R_sen=%.4f\n\n', yp3(1), yp3(2));

% [YF4] 2-State AKF
fprintf('  [YF4] 2-State AKF (fminsearch)...\n');
yp4 = abs(fminsearch(@(p) yaw_filter_run(4, abs(p), dy), [0.1, 5.0, 1e-6], opts_y));
% [BIAS/ROBUST Mod] Apply upper bound to Mahalanobis gate as outlier rejection fails if it gets too large
yp4(2) = min(max(yp4(2), 2.5), 6.0);
fprintf('   → R_imu_base=%.4f, Maha(eff)=%.2f, Q_bias=%.2e\n\n', yp4(1), yp4(2), yp4(3));

% [YF5] 3-State AKF
fprintf('  [YF5] 3-State AKF (fminsearch)...\n');
yp5 = abs(fminsearch(@(p) yaw_filter_run(5, abs(p), dy), [0.1, 5.0, 1e-6, 1e-5], opts_y));
% [BIAS/ROBUST Mod] Apply upper limit to gate so it doesn't just absorb residuals with large biases for actual vehicle application
yp5(2) = min(max(yp5(2), 2.5), 6.0);
fprintf('   → R_imu=%.4f, Maha(eff)=%.2f, Q_ba_y=%.2e, Q_b_sen=%.2e\n\n', yp5(1), yp5(2), yp5(3), yp5(4));

%% ── 6. Resimulate Full Range with Optimal Parameters (Full Data) ──
fprintf('Resimulating full range with optimized parameters...\n');
dy_full.N         = N;
dy_full.dt        = dt;
dy_full.yaw0      = yaw_imu_raw(1);
dy_full.ang_acc   = ang_acc_clean;
dy_full.yaw_imu   = yaw_imu_proc;
dy_full.yaw_sen   = yaw_sen_proc;
dy_full.yaw_diff  = yaw_diff_best;
dy_full.spd2d     = spd2d;
dy_full.whl_avg   = whl_avg;      % [Modified] Wheel speed for Yaw-ZUPT
dy_full.ref        = yaw_imu_raw;
dy_full.ref_smooth = movmean(yaw_imu_raw, 50);
dy_full.eval_mask  = (whl_avg > 2.0) & (abs(yaw_imu_raw) < 25);
fail_ranges_full = zeros(num_fail_ranges,2);
for ff = 1:num_fail_ranges
    fail_ranges_full(ff,1) = ds_idx_y(fail_ranges_ds(ff,1));
    fail_ranges_full(ff,2) = ds_idx_y(min(fail_ranges_ds(ff,2), length(ds_idx_y)));
end
% Keep original variable name: first failure section
fail_s_full = fail_ranges_full(1,1);
fail_e_full = fail_ranges_full(1,2);
dy_full.fail_mask = false(N,1);
for ff = 1:num_fail_ranges
    dy_full.fail_mask(fail_ranges_full(ff,1):fail_ranges_full(ff,2)) = true;
end

% [YF5 Improvement] Direct disagreement diagnosis between sensors: gate target when YAW_RATE deviates significantly from AngRateZ
SENSOR_DISAGREE_THR_FULL = 4.0;
sensor_disagree_full = abs(dy_full.yaw_imu - dy_full.yaw_sen) > SENSOR_DISAGREE_THR_FULL;
sensor_disagree_eval = sensor_disagree_full & dy_full.eval_mask;
fprintf('YF5 sensor disagreement gate candidates: %.1f%% (%d/%d eval samples, threshold=%.1f deg/s)\n', ...
    100*sum(sensor_disagree_eval)/max(1,sum(dy_full.eval_mask)), sum(sensor_disagree_eval), sum(dy_full.eval_mask), SENSOR_DISAGREE_THR_FULL);

[~, ywf1, ~, ~]         = yaw_filter_run(1, yp1, dy_full);
[~, ywf2, ~, ~]         = yaw_filter_run(2, yp2, dy_full);
[~, ywf3, ybi3, ~]      = yaw_filter_run(3, yp3, dy_full);
[~, ywf4, ybi4, ~]      = yaw_filter_run(4, yp4, dy_full);
[~, ywf5, ybi5, ybsen5] = yaw_filter_run(5, yp5, dy_full);

% For Before/After Preprocessing Comparison: Apply the same YF5 parameters to raw input
% The goal is not a bias hard clamp, but to check the effect of data preprocessing on bias estimation/MaxAbs
dy_full_raw = dy_full;
dy_full_raw.ang_acc = ang_acc_clean_raw;
dy_full_raw.yaw_imu = yaw_imu_raw;
dy_full_raw.yaw_sen = yaw_sen_corr_raw;
[~, ywf5_raw_input, ybi5_raw_input, ybsen5_raw_input] = yaw_filter_run(5, yp5, dy_full_raw);

% For path sensitivity/comparison: generate normal yaw results without yaw sensor failure as well
dy_full_nofail = dy_full;
dy_full_nofail.fail_mask = false(N,1);
[~, ywf1_nofail, ~, ~]         = yaw_filter_run(1, yp1, dy_full_nofail);
[~, ywf2_nofail, ~, ~]         = yaw_filter_run(2, yp2, dy_full_nofail);
[~, ywf3_nofail, ~, ~]         = yaw_filter_run(3, yp3, dy_full_nofail);
[~, ywf4_nofail, ~, ~]         = yaw_filter_run(4, yp4, dy_full_nofail);
[~, ywf5_nofail, ~, ~]         = yaw_filter_run(5, yp5, dy_full_nofail);
yaw_results_no_fail = {ywf1_nofail, ywf2_nofail, ywf3_nofail, ywf4_nofail, ywf5_nofail};

%% ── 7. Performance Evaluation (Global 4 Metrics + Sensor Failure 4 Metrics) ────────
yaw_names = {'YF1 Comp','YF2 1D KF','YF3 2-State','YF4 2-State AKF','YF5 3-State AKF'};
yaw_results = {ywf1, ywf2, ywf3, ywf4, ywf5};

% Global evaluation mask: moving + normal reference yaw sections
valid_global_idx = find(dy_full.eval_mask);
if isempty(valid_global_idx)
    error('Global evaluation mask is empty. Please check the dy_full.eval_mask conditions.');
end

% Sensor failure evaluation mask: Entire virtual sensor failure section
% If needed, dy_full.eval_mask can be added below to evaluate only normal yaw sections within the failure section
% fail_eval_mask = dy_full.fail_mask & dy_full.eval_mask;
fail_eval_mask = dy_full.fail_mask;
valid_fail_idx = find(fail_eval_mask);
if isempty(valid_fail_idx)
    error('Sensor failure evaluation mask is empty. Please check the dy_full.fail_mask conditions.');
end

% Global 4 Metrics
rmse_y     = zeros(1,5);
mae_y      = zeros(1,5);
maxabs_y   = zeros(1,5);
finalabs_y = zeros(1,5);

% Sensor Failure Section 4 Metrics
fail_rmse_y     = zeros(1,5);
fail_mae_y      = zeros(1,5);
fail_maxabs_y   = zeros(1,5);
fail_finalabs_y = zeros(1,5);

fprintf('\n========================================================================\n');
fprintf(' [A] Global Section Yaw 4 Error Metrics (vs AngRateZ)\n');
fprintf('------------------------------------------------------------------------\n');
fprintf('%-25s %12s %12s %12s %14s\n', 'Filter', 'RMSE', 'MAE', 'MaxAbs', 'FinalAbs');
fprintf('%s\n', repmat('-',1,82));

for m = 1:5
    err_g = yaw_results{m}(dy_full.eval_mask) - dy_full.ref(dy_full.eval_mask);

    rmse_y(m)     = sqrt(mean(err_g.^2));
    mae_y(m)      = mean(abs(err_g));
    maxabs_y(m)   = max(abs(err_g));
    finalabs_y(m) = abs(yaw_results{m}(valid_global_idx(end)) - dy_full.ref(valid_global_idx(end)));

    fprintf('%-25s %12.4f %12.4f %12.4f %14.4f\n', yaw_names{m}, ...
            rmse_y(m), mae_y(m), maxabs_y(m), finalabs_y(m));
end

% Global MaxAbs occurrence point diagnosis: check the exact point it jumps once, separately from average RMSE
fprintf('\n [A-1] Global MaxAbs Occurrence Point Diagnosis\n');
fprintf('------------------------------------------------------------------------\n');
global_maxabs_idx = zeros(1,5);
for m = 1:5
    err_full_tmp = yaw_results{m} - dy_full.ref;
    err_full_tmp(~dy_full.eval_mask) = NaN;
    finite_idx_tmp = find(isfinite(err_full_tmp));
    if isempty(finite_idx_tmp)
        global_maxabs_idx(m) = NaN;
        fprintf('  %-25s : No valid samples\n', yaw_names{m});
    else
        [mx_tmp, loc_tmp] = max(abs(err_full_tmp(finite_idx_tmp)));
        idx_tmp = finite_idx_tmp(loc_tmp);
        global_maxabs_idx(m) = idx_tmp;
        fprintf('  %-25s : %.4f deg/s at t=%.2f sec (%.2f min)\n', ...
            yaw_names{m}, mx_tmp, t(idx_tmp), t(idx_tmp)/60);
        if m == 5
            % To interpret the cause of YF5's MaxAbs, output the sensor/filter state at that moment together
            fprintf('      YF5 diagnostic: ref=%.3f, imu_pre=%.3f, yawrate_pre=%.3f, gap=%.3f, yf5=%.3f, err=%.3f, b_imu=%.4f, b_sen=%.4f, spd=%.2f m/s\n', ...
                dy_full.ref(idx_tmp), dy_full.yaw_imu(idx_tmp), dy_full.yaw_sen(idx_tmp), ...
                abs(dy_full.yaw_imu(idx_tmp)-dy_full.yaw_sen(idx_tmp)), ...
                yaw_results{5}(idx_tmp), yaw_results{5}(idx_tmp)-dy_full.ref(idx_tmp), ...
                ybi5(idx_tmp), ybsen5(idx_tmp), dy_full.spd2d(idx_tmp));
        end
    end
end

fprintf('\n [B] Virtual Sensor Failure Section Yaw 4 Error Metrics (vs AngRateZ, %d failures integrated)\n', num_fail_ranges);
fprintf('------------------------------------------------------------------------\n');
fprintf('%-25s %12s %12s %12s %14s\n', 'Filter', 'RMSE', 'MAE', 'MaxAbs', 'MeanFinalAbs');
fprintf('%s\n', repmat('-',1,82));

for m = 1:5
    err_f = yaw_results{m}(fail_eval_mask) - dy_full.ref(fail_eval_mask);

    fail_rmse_y(m)     = sqrt(mean(err_f.^2));
    fail_mae_y(m)      = mean(abs(err_f));
    fail_maxabs_y(m)   = max(abs(err_f));
    final_abs_each_y = NaN(num_fail_ranges,1);
    for ff = 1:num_fail_ranges
        fe_tmp = fail_ranges_full(ff,2);
        final_abs_each_y(ff) = abs(yaw_results{m}(fe_tmp) - dy_full.ref(fe_tmp));
    end
    fail_finalabs_y(m) = mean(final_abs_each_y, 'omitnan');

    fprintf('%-25s %12.4f %12.4f %12.4f %14.4f\n', yaw_names{m}, ...
            fail_rmse_y(m), fail_mae_y(m), fail_maxabs_y(m), fail_finalabs_y(m));
end
fprintf('========================================================================\n');

% Backward compatibility: drift_y is identical to sensor failure section MaxAbs
drift_y = fail_maxabs_y;

% Saving/post-processing metric matrix
% Row order: [RMSE; MAE; MaxAbs; FinalAbs]
yaw_global_metrics = [rmse_y; mae_y; maxabs_y; finalabs_y];
yaw_fail_metrics   = [fail_rmse_y; fail_mae_y; fail_maxabs_y; fail_finalabs_y];
yaw_metric_labels  = {'RMSE','MAE','MaxAbs','FinalAbs'};
% ★ Export: Used in Task3
% [Modified] yaw_best automatically selects the optimal filter based on RMSE
%       YF5 bias estimation results are preserved as separate variables
[~, best_y_idx] = min(rmse_y);
yaw_best        = yaw_results{best_y_idx};
yaw_best_label  = yaw_names{best_y_idx};
yaw_best_rmse   = rmse_y(best_y_idx);

yaw_yf5         = ywf5;
yaw_yf5_label   = 'YF5 3-State AKF';
yaw_yf5_rmse    = rmse_y(5);
yaw_bias_imu    = ybi5;
yaw_bias_sen    = ybsen5;

%% ── 8. Visualization ─────────────────────────────────────────────
colors_yf = {'#95A5A6','#3498DB','#E67E22','#2ECC71','#E74C3C'};
lw_yf = [1.0, 1.0, 1.0, 1.2, 2.0];
t_min = t / 60;

% ── Plot 1: 2 Virtual Sensor Failure Sections ─
t_full = t;   % Full time axis (Full data)
figure('Name','[T2-Adv] Sensor Failure Test','Position',[100 100 1400 420*num_fail_ranges]);
tl_fail = tiledlayout(num_fail_ranges,1,'TileSpacing','compact','Padding','compact');
for ff = 1:num_fail_ranges
    nexttile; hold on;
    fsf = fail_ranges_full(ff,1);
    fef = fail_ranges_full(ff,2);
    idx_zoom = max(1,fsf-600):min(N,fef+600);
    patch([t_full(fsf),t_full(fef),t_full(fef),t_full(fsf)], [-30 -30 30 30], ...
          [1 0.85 0.85],'EdgeColor','none','FaceAlpha',0.4,'HandleVisibility','off');
    plot(t_full(idx_zoom), dy_full.ref(idx_zoom), 'k-', 'LineWidth', 2.5, 'DisplayName','AngRateZ (ref)');
    for m = 1:5
        plot(t_full(idx_zoom), yaw_results{m}(idx_zoom), 'Color', hex2rgb_t2a(colors_yf{m}), ...
             'LineWidth', lw_yf(m), 'DisplayName', sprintf('%s (Fail MaxErr=%.3f)', yaw_names{m}, drift_y(m)));
    end
    hold off; grid on;
    xlim([t_full(idx_zoom(1)),t_full(idx_zoom(end))]);
    ref_zoom = dy_full.ref(idx_zoom);
    ref_zoom = ref_zoom(isfinite(ref_zoom));
    if isempty(ref_zoom)
        ylim([-20 20]);
    else
        ylim([min(ref_zoom)-2, max(ref_zoom)+2]);
    end
    xlabel('Time [s]'); ylabel('Yaw Rate [deg/s]');
    title(sprintf('Virtual Yaw Sensor Failure Section #%d (Red Shade = yaw measurement update blocked)', ff));
    legend('Location','best','FontSize',8);
end
title(tl_fail,'Virtual Yaw Sensor Failure Severe Test: Existing Section + Additional Section','FontWeight','bold');

% ── Plot 2: Global Error Time Series ─
t_min_full = t_full / 60;
figure('Name','[T2-Adv] Global Error','Position',[100 700 1400 400]);
hold on;
for m = [2, 5]
    err_sm = movmean(yaw_results{m} - dy_full.ref, 100);
    err_sm(~dy_full.eval_mask) = NaN;
    plot(t_min_full, err_sm, 'Color', hex2rgb_t2a(colors_yf{m}), 'LineWidth', 1.2, ...
         'DisplayName', sprintf('%s (RMSE=%.4f)', yaw_names{m}, rmse_y(m)));
end
yline(0,'k--','HandleVisibility','off'); hold off;
xlabel('Time [min]'); ylabel('Error [deg/s]');
title('Global Yaw Estimation Error (100-pt Moving Average)'); legend; grid on;

% ── Plot 3: YF5 Bias Tracking ─
figure('Name','[T2-Adv] YF5 Bias Tracking','Position',[1520 100 720 560]);
subplot(2,1,1); hold on;
plot(t_min_full, movmean(ybi5_raw_input,100), 'Color',[0.65 0.65 0.65], 'LineWidth',1.0, 'DisplayName','Before Preproc');
plot(t_min_full, ybi5, 'Color',[1 0.85 0.85], 'LineWidth',0.4, 'HandleVisibility','off');
plot(t_min_full, movmean(ybi5,100), 'r-', 'LineWidth',1.7, 'DisplayName','After Preproc 100-pt movmean');
hold off;
xlabel('Time [min]'); ylabel('[deg/s]');
title('YF5: IMU-based Predicted Bias Estimation'); legend('Location','best','FontSize',8); grid on;

subplot(2,1,2); hold on;
plot(t_min_full, movmean(ybsen5_raw_input,100), 'Color',[0.65 0.65 0.65], 'LineWidth',1.0, 'DisplayName','Before Preproc');
plot(t_min_full, ybsen5, 'Color',[0.82 0.9 1.0], 'LineWidth',0.4, 'HandleVisibility','off');
plot(t_min_full, movmean(ybsen5,100), 'b-', 'LineWidth',1.7, 'DisplayName','After Preproc 100-pt movmean');
hold off;
xlabel('Time [min]'); ylabel('[deg/s]');
title('YF5: YAW_RATE Sensor Bias Estimation'); legend('Location','best','FontSize',8); grid on;

% ── Plot 4: Benchmark of Global + Sensor Failure 4 Metrics ─
figure('Name','[T2-Adv] Benchmark','Position',[1280 80 1200 720]);
metric_data_all = {rmse_y, mae_y, maxabs_y, finalabs_y; ...
                   fail_rmse_y, fail_mae_y, fail_maxabs_y, fail_finalabs_y};
metric_titles_all = {'Global RMSE','Global MAE','Global MaxAbs (1-point)','Global FinalAbs'; ...
                     'Fail RMSE','Fail MAE','Fail MaxAbs','Fail FinalAbs'};

for row = 1:2
    for col = 1:4
        subplot(2,4,(row-1)*4 + col);
        vals = metric_data_all{row,col};
        b = bar(vals, 'FaceColor','flat');
        for m=1:5
            b.CData(m,:) = hex2rgb_t2a(colors_yf{m});
        end
        set(gca,'XTickLabel',{'YF1','YF2','YF3','YF4','YF5'}, ...
                'XTickLabelRotation',0,'FontSize',8);
        ylabel('[deg/s]');
        title(metric_titles_all{row,col});
        grid on;

        vals_fin = vals(isfinite(vals));
        if isempty(vals_fin)
            y_max = 1;
        else
            y_max = max(vals_fin);
            if y_max <= 0, y_max = 1; end
        end
        ylim([0, y_max*1.18]);
        y_offset = y_max*0.04;
        for m=1:5
            text(m, vals(m)+y_offset, sprintf('%.3f',vals(m)), ...
                 'HorizontalAlignment','center','FontSize',7,'FontWeight','bold');
        end
    end
end
sgtitle('5 Yaw Filters Benchmark: Global vs Sensor Failure Section 4 Metrics', ...
        'FontSize',12,'FontWeight','bold');

% ── Plot 5: YF5 Global MaxAbs Diagnosis ─
idx_diag = global_maxabs_idx(5);
if isfinite(idx_diag) && idx_diag >= 1 && idx_diag <= N
    diag_half = round(8/dt);  % ±8 sec
    idx_d = max(1,idx_diag-diag_half):min(N,idx_diag+diag_half);
    figure('Name','[T2-Adv] YF5 MaxAbs Diagnostic','Position',[200 200 1200 700]);
    subplot(2,1,1); hold on;
    plot(t_full(idx_d), dy_full.ref(idx_d), 'k-', 'LineWidth',1.8, 'DisplayName','AngRateZ raw ref');
    plot(t_full(idx_d), dy_full.yaw_imu(idx_d), 'Color',[0.3 0.3 0.3], 'LineWidth',1.0, 'DisplayName','AngRateZ preprocessed');
    plot(t_full(idx_d), dy_full.yaw_sen(idx_d), 'Color',[0.2 0.6 1.0], 'LineWidth',1.0, 'DisplayName','YAW_RATE preprocessed');
    plot(t_full(idx_d), yaw_results{5}(idx_d), 'r-', 'LineWidth',1.8, 'DisplayName','YF5 output');
    xline(t_full(idx_diag),'m--','MaxAbs','HandleVisibility','off');
    hold off; grid on; ylabel('Yaw Rate [deg/s]');
    title(sprintf('YF5 Global MaxAbs Diagnosis (after sensor disagreement gate applied): t=%.2f sec (%.2f min)', t_full(idx_diag), t_full(idx_diag)/60));
    legend('Location','best','FontSize',8);

    subplot(2,1,2); hold on;
    err5_diag = yaw_results{5} - dy_full.ref;
    plot(t_full(idx_d), err5_diag(idx_d), 'r-', 'LineWidth',1.2, 'DisplayName','YF5 error');
    plot(t_full(idx_d), ybi5(idx_d), 'Color',[0.8 0.2 0.2], 'LineWidth',1.0, 'DisplayName','b_{imu}');
    plot(t_full(idx_d), ybsen5(idx_d), 'b-', 'LineWidth',1.0, 'DisplayName','b_{sen}');
    yline(0,'k--','HandleVisibility','off');
    xline(t_full(idx_diag),'m--','MaxAbs','HandleVisibility','off');
    hold off; grid on; xlabel('Time [s]'); ylabel('[deg/s]');
    title('Zoomed-in Error and Bias States'); legend('Location','best','FontSize',8);
end

fprintf('\n[Task2-Adv] Complete. → yaw_best(%s), yaw_yf5, yaw_bias_imu Exported\n', yaw_best_label);

%% ═══════════════════════════════════════════════════════════════
%  Internal Function: 5 Yaw Filters Integrated Engine
%   States:
%    YF2:    x = yaw_rate
%    YF3:    x = [yaw_rate; b_imu]
%    YF4:    x = [yaw_rate; b_imu]  (Adaptive)
%    YF5:    x = [yaw_rate; b_imu; b_sen]
%
%   Measurements: z1 = AngRateZ(IMU), z2 = YAW_RATE(Vehicle Sensor, sign corrected)
%   Prediction Input: AngAccelZ (Integration model)
%% ═══════════════════════════════════════════════════════════════
function [cost, yaw_out, b_imu_out, b_sen_out] = yaw_filter_run(type, p, dy)

    yaw_out   = zeros(dy.N, 1);
    b_imu_out = zeros(dy.N, 1);
    b_sen_out = zeros(dy.N, 1);
    yaw_out(1) = dy.yaw0;

    % ── State Initialization ───────────────────────────────────────
    switch type
        case 2
            x = dy.yaw0; P = 1.0;
            Q_y = 0.1;  R_y = max(p(1), 1e-4);

        case 3
            x = [dy.yaw0; 0]; P = eye(2);
            A_y = [1 -dy.dt; 0 1];  B_y = [dy.dt; 0];
            H_y = [1 0; 1 0];
            Q3  = [0.1 0; 0 1e-6];
            R3  = diag([max(p(1),1e-4), max(p(2),1e-4)]);  % [R_imu, R_sen]

        case 4
            x = [dy.yaw0; 0]; P = eye(2);
            A_y = [1 -dy.dt; 0 1];  B_y = [dy.dt; 0];
            H_y = [1 0; 1 0];
            Q4  = [0.1 0; 0 min(max(p(3),1e-10), 1.0)];
            R_imu_base4 = max(p(1), 1e-4);

            maha4 = min(max(p(2), 2.5), 6.0);   % [BIAS/ROBUST Mod] Upper bound for outlier gate

        case 5
            x = [dy.yaw0; 0; 0]; P = eye(3);
            A_y = [1 -dy.dt 0; 0 1 0; 0 0 1];
            B_y = [dy.dt; 0; 0];
            H_y = [1 0 0; 1 0 1];   % z = [AngRateZ; YAW_RATE+b_sen]
            Q5  = [0.1 0 0; 0 min(max(p(3),1e-10), 1.0) 0; 0 0 min(max(p(4),1e-10), 1.0)];
            R_imu_base5 = max(p(1), 1e-4);

            % [Preprocessing-based improvement]
            % While keeping the bias state in its original Kalman random-walk structure,
            % mitigate the influx of large residuals using input sensor pre-processing and gates.
            maha5 = min(max(p(2), 2.5), 6.0);
            SENSOR_GAP_THR       = 2.50;   % [deg/s] Disagreement criteria considering the bias state
            SENSOR_DISAGREE_THR  = 4.00;   % [deg/s] Direct difference criteria between AngRateZ_pre and YAW_RATE_pre
            YAW_JUMP_THR         = 200.0;  % [deg/s^2] Criteria to observe if only one sensor jumps abruptly
    end

    % ── Main Loop ──────────────────────────────────────────
    for k = 1 : dy.N-1
        % ---------- YF1: Comp Filter ----------
        if type == 1
            alpha = max(0.5, min(0.999, p(1)));
            % Prediction: AngAccelZ integration
            yaw_pred = yaw_out(k) + dy.ang_acc(k)*dy.dt;

            if dy.fail_mask(k+1)
                % [Modified] Use only prediction in the sensor failure section, no measurement update
                yaw_out(k+1) = yaw_pred;
            else
                % Measurement: average of IMU and corrected sensor
                yaw_meas = (dy.yaw_imu(k+1) + dy.yaw_sen(k+1)) / 2;
                yaw_out(k+1) = alpha * yaw_pred + (1-alpha) * yaw_meas;
            end
            continue;
        end

        % ---------- Prediction ----------
        if type == 2
            xp = x + dy.ang_acc(k)*dy.dt;
            Pp = P + Q_y;
        else
            xp = A_y * x + B_y * dy.ang_acc(k);
            switch type
                case 3, Pp = A_y*P*A_y' + Q3;
                case 4, Pp = A_y*P*A_y' + Q4;
                case 5, Pp = A_y*P*A_y' + Q5;
            end
        end

        % ---------- Update ----------
        switch type
            case 2
                if dy.fail_mask(k+1)
                    % [Modified] Do not perform AngRateZ update in the sensor failure section
                    x = xp;
                    P = Pp;
                else
                    K = Pp / (Pp + R_y);
                    x = xp + K * (dy.yaw_imu(k+1) - xp);
                    P = (1 - K) * Pp;
                end

            case 3
                R_curr = R3;
                if dy.fail_mask(k+1)  % Sensor failure section
                    R_curr(1,1) = 1e9;
                    R_curr(2,2) = 1e9;
                end
                S = H_y * Pp * H_y' + R_curr + eye(2)*1e-8;
                K = Pp * H_y' / S;
                x = xp + K * ([dy.yaw_imu(k+1); dy.yaw_sen(k+1)] - H_y*xp);

                P = (eye(2) - K*H_y) * Pp;

            case 4
                % 2-State Adaptive KF
                % [Modified] Apply different Rs for IMU and vehicle YAW_RATE
                R_imu = R_imu_base4;
                R_sen = R_imu_base4 * 2;
                if dy.fail_mask(k+1)
                    R_imu = 1e9;
                    R_sen = 1e9;
                else
                    innov_i = dy.yaw_imu(k+1) - xp(1);
                    S_i = Pp(1,1) + R_imu;
                    if (innov_i^2 / S_i) > maha4^2
                        R_imu = 1e9;
                    end

                    innov_s = dy.yaw_sen(k+1) - xp(1);
                    S_s = Pp(1,1) + R_sen;
                    if (innov_s^2 / S_s) > maha4^2
                        R_sen = 1e9;
                    end
                end
                S = H_y * Pp * H_y' + diag([R_imu, R_sen]) + eye(2)*1e-8;
                K = Pp * H_y' / S;
                x = xp + K * ([dy.yaw_imu(k+1); dy.yaw_sen(k+1)] - H_y*xp);

                P = (eye(2) - K*H_y) * Pp;

            case 5
                R_imu = R_imu_base5;
                R_sen = R_imu_base5 * 2;   % Vehicle sensor is generally noisier

                if dy.fail_mask(k+1)
                    R_imu = 1e9; R_sen = 1e9;
                else
                    innov_i = dy.yaw_imu(k+1) - xp(1);
                    S_i = Pp(1,1) + R_imu;
                    if (innov_i^2 / S_i) > maha5^2, R_imu = 1e9; end

                    innov_s = dy.yaw_sen(k+1) - (xp(1) + xp(3));
                    S_s = Pp(1,1) + Pp(3,3) + 2*Pp(1,3) + R_sen;
                    if (innov_s^2 / S_s) > maha5^2, R_sen = 1e9; end

                    % [Improvement applied] Sensor disagreement gate
                    % Increase R_sen drastically at moments when AngRateZ_pre and YAW_RATE_pre diverge significantly,
                    % to prevent YAW_RATE from pulling the YF5 output entirely to one side.
                    % This part applies the real filter update countermeasure to the YF5 MaxAbs cause identified in Figure 10.
                    sensor_direct_gap = abs(dy.yaw_imu(k+1) - dy.yaw_sen(k+1));
                    if sensor_direct_gap > SENSOR_DISAGREE_THR
                        R_sen = 1e9;
                    end

                    % [Auxiliary gate] Checks for sensor discrepancies taking the bias state into account
                    % Even if the direct difference is under 4 deg/s, lower the measurement reliability if it contradicts the bias estimate state.
                    sensor_gap = abs((dy.yaw_imu(k+1) - dy.yaw_sen(k+1)) - xp(3));
                    imu_jump = abs(dy.yaw_imu(k+1) - dy.yaw_imu(k)) / dy.dt;
                    sen_jump = abs(dy.yaw_sen(k+1) - dy.yaw_sen(k)) / dy.dt;

                    if sensor_gap > SENSOR_GAP_THR && sensor_direct_gap <= SENSOR_DISAGREE_THR
                        if imu_jump > YAW_JUMP_THR && imu_jump >= sen_jump
                            R_imu = 1e9;
                        elseif sen_jump > YAW_JUMP_THR && sen_jump > imu_jump
                            R_sen = 1e9;
                        else
                            R_imu = max(R_imu, R_imu_base5 * 20);
                            R_sen = max(R_sen, R_imu_base5 * 40);
                        end
                    end
                end
                R_fused = diag([R_imu, R_sen]);
                S = H_y * Pp * H_y' + R_fused + eye(2)*1e-8;
                K = Pp * H_y' / S;
                x = xp + K * ([dy.yaw_imu(k+1); dy.yaw_sen(k+1)] - H_y*xp);

                % Keep Kalman update results without implementing a separate hard clamp on the bias value.

                P = (eye(3) - K*H_y) * Pp;
                P = (P + P') / 2;
        end

        % ---------- Yaw-ZUPT ----------
        if type >= 2 && dy.whl_avg(k+1) < 0.3   % [Modified] Based on wheel speed instead of GPS
            x(1) = 0;
            P(1,:) = 0;
            P(:,1) = 0;
            P(1,1) = 1e-8;
        end


        % ---------- Save States ----------
        yaw_out(k+1) = x(1);
        if type >= 3, b_imu_out(k+1) = x(2); end
        if type == 5, b_sen_out(k+1) = x(3); end
    end

    % ---------- Cost Calculation (using smoothed reference) ----------
    err = yaw_out(dy.eval_mask) - dy.ref_smooth(dy.eval_mask);
    cost = sqrt(mean(err.^2));
    if isnan(cost) || isinf(cost), cost = 1e6; end
end

%% Auxiliary Functions
function rgb = hex2rgb_t2a(hex)
    hex = strrep(hex,'#','');
    rgb = [hex2dec(hex(1:2)), hex2dec(hex(3:4)), hex2dec(hex(5:6))] / 255;
end

function y = local_hampel_movmean(x, win, nsigma, smooth_win)
    x = x(:);
    med = movmedian(x, win, 'omitnan');
    sig = 1.4826 * movmedian(abs(x - med), win, 'omitnan');
    y = x;
    out = sig > 0 & abs(x - med) > nsigma .* sig;
    y(out) = med(out);
    y = movmean(y, smooth_win, 'omitnan');
end

function [best_lag, best_corr] = estimate_lag_basic(x, y, mask, max_lag)
    x = x(:); y = y(:); mask = mask(:);
    best_lag = 0; best_corr = -inf;
    for lag = -max_lag:max_lag
        if lag >= 0
            idx_x = 1:(numel(x)-lag);
            idx_y = (1+lag):numel(y);
        else
            L = -lag;
            idx_x = (1+L):numel(x);
            idx_y = 1:(numel(y)-L);
        end
        valid = mask(idx_x) & mask(idx_y) & isfinite(x(idx_x)) & isfinite(y(idx_y));
        if sum(valid) < 100
            continue;
        end
        xx = x(idx_x(valid)); yy = y(idx_y(valid));
        xx = xx - mean(xx); yy = yy - mean(yy);
        denom = sqrt(sum(xx.^2) * sum(yy.^2));
        if denom <= eps
            continue;
        end
        c = sum(xx .* yy) / denom;
        if c > best_corr
            best_corr = c; best_lag = lag;
        end
    end
    if ~isfinite(best_corr)
        best_corr = NaN; best_lag = 0;
    end
end