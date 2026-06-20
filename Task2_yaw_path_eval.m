%% =========================================================
%  Task2_yaw_path_eval.m
%  YF1~YF5 Path-level Evaluation
%
%  Purpose:
%   - YF2 is structurally advantageous if evaluated solely by yaw-rate RMSE vs AngRateZ.
%   - Path integration of each YF filter's output yaw rate in the same manner.
%   - Path-level performance evaluation by comparing with GPS path.
%
%  Evaluation:
%   A) Full Pure Dead Reckoning Path: For reference of total cumulative trend
%   B) Segment-wise Path Drift: Main evaluation based on 30-sec interval resets
%   C) Failure Path Drift: Robustness evaluation during virtual sensor failure sections
%
%  ※ Must run Task2_yaw_advanced_metrics_bias.m first.
%  =========================================================

fprintf('\n=== [Task2-Path] YF1~YF5 Path-level Evaluation ===\n');

%% ── Prerequisites ─────────────────────────────────────────────
required_vars_path = {'yaw_results','yaw_names','t','dt','N','whl_avg','spd2d','data', ...
                      'fail_s_full','fail_e_full','rmse_y','fail_rmse_y','fail_finalabs_y','yaw_imu'};
for ii = 1:numel(required_vars_path)
    if ~exist(required_vars_path{ii}, 'var')
        error('Missing required variable ''%s''. Please run Task2_yaw_advanced_metrics_bias.m first.', required_vars_path{ii});
    end
end
% fixed11: If there are 2 or more failure ranges, use fail_ranges_full,
% otherwise replace with fail_s_full/fail_e_full for backward compatibility.
if ~exist('fail_ranges_full','var') || isempty(fail_ranges_full)
    fail_ranges_full = [fail_s_full fail_e_full];
end
num_fail_ranges_path = size(fail_ranges_full,1);

%% ── 1. GPS → Local XY Conversion ───────────────────────────────
Np = min([N, length(data.PosLat), length(data.PosLon), length(data.AngleHeading)]);
tp = t(1:Np);
lat = data.PosLat(1:Np);
lon = data.PosLon(1:Np);

% GPS quality auxiliary variables
if isfield(data, 'GpsNumSats')
    sats = data.GpsNumSats(1:min(Np,length(data.GpsNumSats)));
    if length(sats) < Np, sats(end+1:Np) = sats(end); end
else
    sats = inf(Np,1);
end
if isfield(data, 'HDOP')
    hdop = data.HDOP(1:min(Np,length(data.HDOP)));
    if length(hdop) < Np, hdop(end+1:Np) = hdop(end); end
else
    hdop = zeros(Np,1);
end

v_path = whl_avg(1:Np);
spd_path = spd2d(1:Np);

% GPS valid starting point
valid_latlon = isfinite(lat) & isfinite(lon) & (lat > 0) & (lon > 0);
v0_idx_path = find(valid_latlon & (spd_path > 1.0), 1, 'first');
if isempty(v0_idx_path), v0_idx_path = find(valid_latlon, 1, 'first'); end
if isempty(v0_idx_path), error('Could not find a valid GPS position.'); end

lat0 = lat(v0_idx_path);
lon0 = lon(v0_idx_path);
R_e = 6371000;
gps_x_path = R_e * cos(lat0*pi/180) .* (lon - lon0) * (pi/180);
gps_y_path = R_e * (lat - lat0) * (pi/180);

% GPS heading based on ENU coordinate system. AngleHeading is North-based, so convert to pi/2-heading.
gps_heading_path = unwrap(pi/2 - deg2rad(data.AngleHeading(1:Np)));

% GPS mask for evaluation. Exclude unstable or low-speed GPS sections from path evaluation.
gps_valid_path = valid_latlon & isfinite(gps_x_path) & isfinite(gps_y_path) ...
               & (spd_path > 2.0) & (sats >= 4) & (hdop < 5.0);
gps_valid_path(1:v0_idx_path-1) = false;

fprintf('GPS path origin: Lat=%.6f, Lon=%.6f, idx=%d\n', lat0, lon0, v0_idx_path);
fprintf('Path evaluation valid GPS samples: %.1f%% (%d/%d)\n', ...
    100*sum(gps_valid_path)/Np, sum(gps_valid_path), Np);

%% ── 2. Full Pure DR Path Generation for each YF Filter ───────────────
path_x_full = cell(1,5);
path_y_full = cell(1,5);
path_heading_full = cell(1,5);

for m = 1:5
    yaw_m = yaw_results{m}(1:Np);          % [deg/s]
    [X_m, Y_m, H_m] = integrate_path_from_yaw(yaw_m, v_path, dt, ...
        gps_x_path, gps_y_path, gps_heading_path, v0_idx_path, Np);
    path_x_full{m} = X_m;
    path_y_full{m} = Y_m;
    path_heading_full{m} = H_m;
end

% Full Pure DR evaluation is for reference only. Cumulates for too long, so not used as final selection criterion.
full_eval_mask = gps_valid_path;
full_path_metrics = calc_path_metrics(path_x_full, path_y_full, gps_x_path, gps_y_path, full_eval_mask);

%% ── 3. Segment-wise Path Drift Evaluation ──────────────────────
% 30-sec segments, 10-sec intervals. Reset starting point of each segment to GPS position/heading.
seg_len_sec  = 30;
seg_step_sec = 10;
seg_len  = round(seg_len_sec/dt);
seg_step = round(seg_step_sec/dt);
min_valid_ratio = 0.80;

seg_err_all = cell(1,5);
seg_final_err = cell(1,5);
seg_count = 0;

% Representative segment visualization: select one 30-sec section with large rotation
% Plotting all 109 segments reduces visibility, so display only one section with significant yaw change as an overlay.
rep_seg_s = NaN;
rep_seg_e = NaN;
rep_seg_score = -inf;

for s = v0_idx_path:seg_step:(Np-seg_len)
    e = s + seg_len;
    seg_idx = s:e;

    if ~gps_valid_path(s) || ~gps_valid_path(e)
        continue;
    end
    if mean(gps_valid_path(seg_idx)) < min_valid_ratio
        continue;
    end
    if mean(v_path(seg_idx)) < 2.0
        continue;
    end

    seg_count = seg_count + 1;

    % Representative segment candidate score: consider both mean and max |yaw rate| within the section
    yaw_for_score = yaw_imu(1:Np);
    seg_yaw_abs = abs(yaw_for_score(seg_idx));
    seg_yaw_abs = seg_yaw_abs(isfinite(seg_yaw_abs));
    if isempty(seg_yaw_abs)
        cur_score = -inf;
    else
        cur_score = mean(seg_yaw_abs) + 0.15*max(seg_yaw_abs);
    end
    if cur_score > rep_seg_score
        rep_seg_score = cur_score;
        rep_seg_s = s;
        rep_seg_e = e;
    end

    for m = 1:5
        yaw_seg = yaw_results{m}(1:Np);
        [xs, ys] = integrate_segment_from_yaw(yaw_seg, v_path, dt, gps_x_path, gps_y_path, gps_heading_path, s, e);
        valid_local = gps_valid_path(seg_idx);
        err_vec = hypot(xs(valid_local) - gps_x_path(seg_idx(valid_local)), ...
                        ys(valid_local) - gps_y_path(seg_idx(valid_local)));
        seg_err_all{m} = [seg_err_all{m}; err_vec(:)]; %#ok<AGROW>
        seg_final_err{m} = [seg_final_err{m}; hypot(xs(end)-gps_x_path(e), ys(end)-gps_y_path(e))]; %#ok<AGROW>
    end
end

seg_path_metrics = zeros(4,5);  % RMSE, MAE, MaxAbs, MeanFinalAbs
for m = 1:5
    ev = seg_err_all{m};
    fv = seg_final_err{m};
    if isempty(ev)
        seg_path_metrics(:,m) = NaN;
    else
        seg_path_metrics(1,m) = sqrt(mean(ev.^2));
        seg_path_metrics(2,m) = mean(abs(ev));
        seg_path_metrics(3,m) = max(abs(ev));
        seg_path_metrics(4,m) = mean(abs(fv));
    end
end

fprintf('\n[Path-B] Segment-wise Evaluation: %.0f-sec interval, %.0f-sec step, valid segments=%d\n', ...
    seg_len_sec, seg_step_sec, seg_count);

%% ── 4. Failure Path Drift Evaluation ───────────────────────────
% Initialize to GPS position/heading at the start of virtual sensor failure sections, then integrate path without corrections.
% fixed11: Maintain existing failure sections and evaluate together with additional failure sections.
fail_ranges_p = zeros(num_fail_ranges_path,2);
for ff = 1:num_fail_ranges_path
    fail_ranges_p(ff,1) = max(1, min(Np, fail_ranges_full(ff,1)));
    fail_ranges_p(ff,2) = max(1, min(Np, fail_ranges_full(ff,2)));
    if fail_ranges_p(ff,2) < fail_ranges_p(ff,1)
        fail_ranges_p(ff,:) = fliplr(fail_ranges_p(ff,:));
    end
end
% For previous code/plot compatibility: first failure section
fail_s_p = fail_ranges_p(1,1);
fail_e_p = fail_ranges_p(1,2);
fail_idx = fail_s_p:fail_e_p;

fail_path_x = cell(num_fail_ranges_path,5);
fail_path_y = cell(num_fail_ranges_path,5);
fail_final_each = NaN(num_fail_ranges_path,5);
fail_rmse_each  = NaN(num_fail_ranges_path,5);
fail_path_metrics = zeros(4,5);  % RMSE, MAE, MaxAbs, MeanFinalAbs over all failure intervals

for m = 1:5
    yaw_m = yaw_results{m}(1:Np);
    err_all_fail = [];
    final_all_fail = [];
    for ff = 1:num_fail_ranges_path
        fs = fail_ranges_p(ff,1);
        fe = fail_ranges_p(ff,2);
        fidx = fs:fe;
        [xf, yf] = integrate_segment_from_yaw(yaw_m, v_path, dt, gps_x_path, gps_y_path, gps_heading_path, fs, fe);
        fail_path_x{ff,m} = xf;
        fail_path_y{ff,m} = yf;

        valid_fail_path = gps_valid_path(fidx);
        if ~any(valid_fail_path)
            valid_fail_path = true(size(fidx));
        end
        errf = hypot(xf(valid_fail_path) - gps_x_path(fidx(valid_fail_path)), ...
                     yf(valid_fail_path) - gps_y_path(fidx(valid_fail_path)));
        errf = errf(isfinite(errf));
        final_err = hypot(xf(end)-gps_x_path(fe), yf(end)-gps_y_path(fe));
        fail_final_each(ff,m) = final_err;
        if ~isempty(errf)
            fail_rmse_each(ff,m) = sqrt(mean(errf.^2));
            err_all_fail = [err_all_fail; errf(:)]; %#ok<AGROW>
        end
        if isfinite(final_err)
            final_all_fail = [final_all_fail; final_err]; %#ok<AGROW>
        end
    end

    if isempty(err_all_fail)
        fail_path_metrics(:,m) = NaN;
    else
        fail_path_metrics(1,m) = sqrt(mean(err_all_fail.^2));
        fail_path_metrics(2,m) = mean(abs(err_all_fail));
        fail_path_metrics(3,m) = max(abs(err_all_fail));
        fail_path_metrics(4,m) = mean(final_all_fail, 'omitnan');
    end
end

%% ── 5. Segment Length Sensitivity Analysis ──────────────────────
% Purpose: Check how YF2 and YF5 path drifts change over 15/30/60-sec segments
seg_len_candidates = [15 30 60];
seg_sensitivity_rmse  = NaN(numel(seg_len_candidates),5);
seg_sensitivity_final = NaN(numel(seg_len_candidates),5);
seg_sensitivity_count = zeros(numel(seg_len_candidates),1);

for cc = 1:numel(seg_len_candidates)
    Lsec = seg_len_candidates(cc);
    L = round(Lsec/dt);
    stepL = round(10/dt);
    tmp_err_all = cell(1,5);
    tmp_fin_all = cell(1,5);
    tmp_count = 0;

    for s0 = v0_idx_path:stepL:(Np-L)
        e0 = s0 + L;
        idx0 = s0:e0;
        if ~gps_valid_path(s0) || ~gps_valid_path(e0), continue; end
        if mean(gps_valid_path(idx0)) < min_valid_ratio, continue; end
        if mean(v_path(idx0)) < 2.0, continue; end
        tmp_count = tmp_count + 1;
        for mm = 1:5
            yaw_tmp = yaw_results{mm}(1:Np);
            [xs0, ys0] = integrate_segment_from_yaw(yaw_tmp, v_path, dt, gps_x_path, gps_y_path, gps_heading_path, s0, e0);
            vl = gps_valid_path(idx0);
            ev0 = hypot(xs0(vl) - gps_x_path(idx0(vl)), ys0(vl) - gps_y_path(idx0(vl)));
            tmp_err_all{mm} = [tmp_err_all{mm}; ev0(:)]; %#ok<AGROW>
            tmp_fin_all{mm} = [tmp_fin_all{mm}; hypot(xs0(end)-gps_x_path(e0), ys0(end)-gps_y_path(e0))]; %#ok<AGROW>
        end
    end

    seg_sensitivity_count(cc) = tmp_count;
    for mm = 1:5
        if ~isempty(tmp_err_all{mm})
            seg_sensitivity_rmse(cc,mm) = sqrt(mean(tmp_err_all{mm}.^2));
            seg_sensitivity_final(cc,mm) = mean(abs(tmp_fin_all{mm}));
        end
    end
end

%% ── 5-2. 30-sec Piecewise Full Path Evaluation ───────────────────
% User-desired full path comparison:
% Divide the entire driving section into 30-second units, initialize with GPS position/heading at the start of each segment,
% and perform dead reckoning with YF1~YF5 yaw rates respectively.
% i.e., Instead of cumulating for 40 mins at once like Full Pure DR, reset every 30 secs and compare the stitched paths.
piece_len_sec = 30;
piece_len = round(piece_len_sec/dt);
piece_step = piece_len;  % non-overlap: advance by 30 seconds

piece_path_x = cell(1,5); piece_path_y = cell(1,5);
piece_plot_x = cell(1,5); piece_plot_y = cell(1,5);
piece_err_all = cell(1,5); piece_final_err = cell(1,5);
for m = 1:5
    piece_path_x{m} = NaN(Np,1);
    piece_path_y{m} = NaN(Np,1);
    piece_plot_x{m} = [];
    piece_plot_y{m} = [];
    piece_err_all{m} = [];
    piece_final_err{m} = [];
end

piece_count = 0;
for s0 = v0_idx_path:piece_step:(Np-2)
    e0 = min(Np, s0 + piece_len - 1);
    idx0 = s0:e0;
    if numel(idx0) < 3, continue; end

    % The segment start point needs a GPS reset, so initial GPS must be valid
    if ~isfinite(gps_x_path(s0)) || ~isfinite(gps_y_path(s0)) || ~isfinite(gps_heading_path(s0))
        continue;
    end
    if mean(isfinite(gps_x_path(idx0)) & isfinite(gps_y_path(idx0))) < 0.50
        continue;
    end

    piece_count = piece_count + 1;
    for m = 1:5
        yaw_piece = yaw_results{m}(1:Np);
        [xp30, yp30] = integrate_segment_from_yaw(yaw_piece, v_path, dt, gps_x_path, gps_y_path, gps_heading_path, s0, e0);

        piece_path_x{m}(idx0) = xp30;
        piece_path_y{m}(idx0) = yp30;

        % For plotting, insert NaN between segments so reset jumps aren't connected by lines
        piece_plot_x{m} = [piece_plot_x{m}; xp30(:); NaN]; %#ok<AGROW>
        piece_plot_y{m} = [piece_plot_y{m}; yp30(:); NaN]; %#ok<AGROW>

        vl = gps_valid_path(idx0) & isfinite(xp30) & isfinite(yp30);
        if any(vl)
            evp = hypot(xp30(vl) - gps_x_path(idx0(vl)), yp30(vl) - gps_y_path(idx0(vl)));
            piece_err_all{m} = [piece_err_all{m}; evp(:)]; %#ok<AGROW>
        end
        if isfinite(gps_x_path(e0)) && isfinite(gps_y_path(e0)) && isfinite(xp30(end)) && isfinite(yp30(end))
            piece_final_err{m} = [piece_final_err{m}; hypot(xp30(end)-gps_x_path(e0), yp30(end)-gps_y_path(e0))]; %#ok<AGROW>
        end
    end
end

piece_path_metrics = NaN(4,5); % RMSE, MAE, MaxAbs, MeanFinalAbs
for m = 1:5
    ev = piece_err_all{m};
    fv = piece_final_err{m};
    ev = ev(isfinite(ev));
    fv = fv(isfinite(fv));
    if ~isempty(ev)
        piece_path_metrics(1,m) = sqrt(mean(ev.^2));
        piece_path_metrics(2,m) = mean(abs(ev));
        piece_path_metrics(3,m) = max(abs(ev));
    end
    if ~isempty(fv)
        piece_path_metrics(4,m) = mean(abs(fv));
    end
end

%% ── 6. Print Results ─────────────────────────────────────────
path_metric_labels = {'RMSE','MAE','MaxAbs','FinalAbs'};

fprintf('\n========================================================================\n');
fprintf(' [C] Full Pure DR Path Evaluation - Reference (Total Cumulative DR)\n');
fprintf('------------------------------------------------------------------------\n');
fprintf('%-25s %12s %12s %12s %12s\n','Filter','RMSE[m]','MAE[m]','MaxAbs[m]','FinalAbs[m]');
fprintf('%s\n', repmat('-',1,78));
for m = 1:5
    fprintf('%-25s %12.3f %12.3f %12.3f %12.3f\n', yaw_names{m}, full_path_metrics(1,m), ...
        full_path_metrics(2,m), full_path_metrics(3,m), full_path_metrics(4,m));
end

fprintf('\n [D] Segment-wise Path Drift Evaluation - Main Path Comparison\n');
fprintf('------------------------------------------------------------------------\n');
fprintf('%-25s %12s %12s %12s %12s\n','Filter','RMSE[m]','MAE[m]','MaxAbs[m]','MeanFinal[m]');
fprintf('%s\n', repmat('-',1,78));
for m = 1:5
    fprintf('%-25s %12.3f %12.3f %12.3f %12.3f\n', yaw_names{m}, seg_path_metrics(1,m), ...
        seg_path_metrics(2,m), seg_path_metrics(3,m), seg_path_metrics(4,m));
end

fprintf('\n [D-2] 30-sec Piecewise Full Path Evaluation - Stitched after integrating every 30s\n');
fprintf('------------------------------------------------------------------------\n');
fprintf('  Number of 30-sec piecewise segments: %d\n', piece_count);
fprintf('%-25s %12s %12s %12s %12s\n','Filter','RMSE[m]','MAE[m]','MaxAbs[m]','MeanFinal[m]');
fprintf('%s\n', repmat('-',1,78));
for m = 1:5
    fprintf('%-25s %12.3f %12.3f %12.3f %12.3f\n', yaw_names{m}, piece_path_metrics(1,m), ...
        piece_path_metrics(2,m), piece_path_metrics(3,m), piece_path_metrics(4,m));
end

fprintf('\n [E] Failure Path Drift Evaluation - Integrated %d Virtual Sensor Failure Sections\n', num_fail_ranges_path);
fprintf('------------------------------------------------------------------------\n');
fprintf('%-25s %12s %12s %12s %12s\n','Filter','RMSE[m]','MAE[m]','MaxAbs[m]','MeanFinal[m]');
fprintf('%s\n', repmat('-',1,78));
for m = 1:5
    fprintf('%-25s %12.3f %12.3f %12.3f %12.3f\n', yaw_names{m}, fail_path_metrics(1,m), ...
        fail_path_metrics(2,m), fail_path_metrics(3,m), fail_path_metrics(4,m));
end
fprintf('========================================================================\n');

%% ── 6. Robust Best Selection ──────────────────────────────────
% YF2 is globally advantageous based on AngRateZ, but practical applicability prioritizes failure path + failure yaw.
% Calculate robust score by normalizing Fail Path FinalAbs, Fail Path RMSE, and Fail Yaw FinalAbs.
norm_safe = @(x) normalize_score_safe(x);
score_fail_path_final = norm_safe(fail_path_metrics(4,:));
score_fail_path_rmse  = norm_safe(fail_path_metrics(1,:));
score_fail_yaw_final  = norm_safe(fail_finalabs_y);
robust_score = 0.50*score_fail_path_final + 0.30*score_fail_path_rmse + 0.20*score_fail_yaw_final;

[~, best_robust_idx] = min(robust_score);
[~, best_seg_idx] = min(seg_path_metrics(1,:));
[~, best_fail_path_idx] = min(fail_path_metrics(4,:));

% Storage policy:
%   yaw_best_global : Best based on AngRateZ global RMSE, usually YF2
%   yaw_best_robust : Best prioritizing practical application/failure response
%   yaw_best        : Will use robust best for subsequent Task3 connection
% User direction: Set yaw_best to the robust/path best rather than simple RMSE best.
yaw_best_global       = yaw_results{best_y_idx};
yaw_best_global_label = yaw_names{best_y_idx};
yaw_best_global_rmse  = rmse_y(best_y_idx);

yaw_best_robust       = yaw_results{best_robust_idx};
yaw_best_robust_label = yaw_names{best_robust_idx};
yaw_best_robust_score = robust_score(best_robust_idx);

% Even if the robust score result is not YF5, preserve YF5 separately as the robust fusion representative for presentation/Task3 linking.
yaw_best = yaw_best_robust;
yaw_best_label = sprintf('%s (Robust Path/Fail Selected)', yaw_names{best_robust_idx});
yaw_best_rmse = rmse_y(best_robust_idx);

fprintf('\n[Best Selection]\n');
fprintf('  Best by Global AngRateZ RMSE : %s (RMSE=%.4f deg/s)\n', yaw_best_global_label, yaw_best_global_rmse);
fprintf('  Best by Segment Path RMSE    : %s (RMSE=%.3f m)\n', yaw_names{best_seg_idx}, seg_path_metrics(1,best_seg_idx));
fprintf('  Best by Failure Path Final   : %s (Final=%.3f m)\n', yaw_names{best_fail_path_idx}, fail_path_metrics(4,best_fail_path_idx));
fprintf('  yaw_best by Robust Score     : %s (score=%.3f)\n', yaw_names{best_robust_idx}, yaw_best_robust_score);

%% ── 7. Visualization ─────────────────────────────────────────────
colors_yf_path = {'#95A5A6','#3498DB','#E67E22','#2ECC71','#E74C3C'};

% Figure 11: Full Pure DR Path for reference
figure('Name','[T2-Path] Full Pure DR Path','Position',[80 80 900 650]);
hold on;
plot(gps_x_path(gps_valid_path), gps_y_path(gps_valid_path), 'k.', 'MarkerSize',2, 'DisplayName','GPS');
for m = 1:5
    plot(path_x_full{m}, path_y_full{m}, 'Color', hex2rgb_path(colors_yf_path{m}), ...
        'LineWidth', 0.9, 'DisplayName', sprintf('%s (RMSE=%.1fm)', short_yaw_name(yaw_names{m}), full_path_metrics(1,m)));
end
hold off; axis equal; grid on;
xlabel('X [m]'); ylabel('Y [m]');
title('Full Pure DR Path Comparison (Reference: No reset)'); legend('Location','best','FontSize',8);

% Figure 11-2: Full Section 30-sec Piecewise DR Path Comparison
% Stitched into a full path by resetting to GPS position/heading every 30 seconds, then integrating YF1~YF5 respectively
figure('Name','[T2-Path] 30s Piecewise Full Path','Position',[120 120 1400 620]);
subplot(1,2,1); hold on;
plot(gps_x_path(gps_valid_path), gps_y_path(gps_valid_path), 'k.', 'MarkerSize',2, 'DisplayName','GPS');
for m = 1:5
    plot(piece_plot_x{m}, piece_plot_y{m}, 'Color', hex2rgb_path(colors_yf_path{m}), ...
        'LineWidth', 0.8, 'DisplayName', sprintf('%s (RMSE=%.1fm)', short_yaw_name(yaw_names{m}), piece_path_metrics(1,m)));
end
hold off; axis equal; grid on;
xlabel('X [m]'); ylabel('Y [m]');
title(sprintf('Full Path 30-sec Piecewise DR Comparison (%d segments)', piece_count)); legend('Location','best','FontSize',8);

subplot(1,2,2);
b = bar([piece_path_metrics(1,:); piece_path_metrics(4,:)]');
set(gca,'XTickLabel',{'YF1','YF2','YF3','YF4','YF5'});
ylabel('[m]'); title('30-sec Piecewise Path Error'); grid on;
legend({'RMSE','MeanFinal'},'Location','best');

% Figure 12: Segment-wise benchmark
figure('Name','[T2-Path] Segment-wise Benchmark','Position',[100 100 1100 700]);
for i = 1:4
    subplot(2,2,i);
    b = bar(seg_path_metrics(i,:), 'FaceColor','flat');
    for m=1:5, b.CData(m,:) = hex2rgb_path(colors_yf_path{m}); end
    set(gca,'XTickLabel',{'YF1','YF2','YF3','YF4','YF5'});
    ylabel('[m]'); title(['Segment Path ', path_metric_labels{i}]); grid on;
    yv = seg_path_metrics(i,:);
    y_fin = yv(isfinite(yv));
    if isempty(y_fin)
        y_max = 1;
    else
        y_max = max(y_fin);
        if y_max <= 0, y_max = 1; end
    end
    ylim([0 y_max*1.18]);
    for m=1:5
        if isfinite(yv(m))
            text(m, yv(m)+y_max*0.035, sprintf('%.2f', yv(m)), 'HorizontalAlignment','center','FontSize',8,'FontWeight','bold');
        end
    end
end
sgtitle(sprintf('Segment-wise Path Drift by YF (Reset every %ds)', seg_len_sec),'FontSize',11,'FontWeight','bold');

% Representative segment overlay is replaced by the full 30-sec piecewise path comparison.

% Figure 12-3: Segment Length Sensitivity
figure('Name','[T2-Path] Segment Length Sensitivity','Position',[120 120 1200 480]);
subplot(1,2,1); hold on;
plot(seg_len_candidates, seg_sensitivity_rmse(:,2), 'o-', 'LineWidth',1.8, 'DisplayName','YF2 RMSE');
plot(seg_len_candidates, seg_sensitivity_rmse(:,5), 'o-', 'LineWidth',1.8, 'DisplayName','YF5 RMSE');
hold off; grid on; xlabel('Segment Length [s]'); ylabel('Path RMSE [m]');
title('Segment Length Sensitivity: RMSE'); legend('Location','best');
subplot(1,2,2); hold on;
plot(seg_len_candidates, seg_sensitivity_final(:,2), 'o-', 'LineWidth',1.8, 'DisplayName','YF2 MeanFinal');
plot(seg_len_candidates, seg_sensitivity_final(:,5), 'o-', 'LineWidth',1.8, 'DisplayName','YF5 MeanFinal');
hold off; grid on; xlabel('Segment Length [s]'); ylabel('Mean Final Error [m]');
title('Segment Length Sensitivity: Final Drift'); legend('Location','best');

% Figure 13: Failure path drift (Existing sections + Additional sections)
figure('Name','[T2-Path] Yaw Sensor Failure Path Drift','Position',[100 100 1450 450*num_fail_ranges_path]);
tl_fail_path = tiledlayout(num_fail_ranges_path,2,'TileSpacing','compact','Padding','compact');
for ff = 1:num_fail_ranges_path
    fs = fail_ranges_p(ff,1);
    fe = fail_ranges_p(ff,2);
    fidx = fs:fe;

    nexttile; hold on;
    x0_fail_plot = gps_x_path(fs);
    y0_fail_plot = gps_y_path(fs);
    if ~isfinite(x0_fail_plot) || ~isfinite(y0_fail_plot)
        x0_fail_plot = gps_x_path(fidx(1));
        y0_fail_plot = gps_y_path(fidx(1));
    end
    plot(gps_x_path(fidx)-x0_fail_plot, gps_y_path(fidx)-y0_fail_plot, 'k.-', 'MarkerSize',6, 'DisplayName','GPS');
    for m = 1:5
        xf = fail_path_x{ff,m};
        yf = fail_path_y{ff,m};
        plot(xf-x0_fail_plot, yf-y0_fail_plot, '-', 'Color', hex2rgb_path(colors_yf_path{m}), ...
            'LineWidth', 1.5, 'DisplayName', sprintf('%s (Final=%.2fm)', short_yaw_name(yaw_names{m}), fail_final_each(ff,m)));
        plot(xf(end)-x0_fail_plot, yf(end)-y0_fail_plot, 'o', 'Color', hex2rgb_path(colors_yf_path{m}), ...
            'MarkerFaceColor', hex2rgb_path(colors_yf_path{m}), 'HandleVisibility','off');
    end
    hold off; axis equal; grid on;
    xlabel('Local X from failure start [m]'); ylabel('Local Y from failure start [m]');
    title(sprintf('Yaw Sensor Failure #%d Path Drift (t=%.1f~%.1fs)', ff, tp(fs), tp(fe)));
    legend('Location','best','FontSize',8);

    nexttile;
    b = bar(fail_final_each(ff,:), 'FaceColor','flat');
    for m=1:5, b.CData(m,:) = hex2rgb_path(colors_yf_path{m}); end
    set(gca,'XTickLabel',{'YF1','YF2','YF3','YF4','YF5'});
    ylabel('Final Position Error [m]');
    title(sprintf('Failure #%d Final Position Error', ff)); grid on;
    y_fin = fail_final_each(ff,isfinite(fail_final_each(ff,:)));
    if isempty(y_fin), y_max = 1; else, y_max = max(y_fin); if y_max <= 0, y_max = 1; end, end
    ylim([0 y_max*1.18]);
    for m=1:5
        text(m, fail_final_each(ff,m)+y_max*0.035, sprintf('%.2f', fail_final_each(ff,m)), ...
            'HorizontalAlignment','center','FontSize',8,'FontWeight','bold');
    end
end
title(tl_fail_path, sprintf('Path Drift in %d Virtual Yaw Sensor Failure Sections (local coordinates)', num_fail_ranges_path), 'FontWeight','bold');

% Figure 14: Robust score summary
figure('Name','[T2-Path] Robust Best Selection','Position',[1520 100 560 450]);
b = bar(robust_score, 'FaceColor','flat');
for m=1:5, b.CData(m,:) = hex2rgb_path(colors_yf_path{m}); end
set(gca,'XTickLabel',{'YF1','YF2','YF3','YF4','YF5'});
ylabel('Normalized Robust Score'); title('Robust Score: Failure Path + Failure Yaw'); grid on;
r_fin = robust_score(isfinite(robust_score));
if isempty(r_fin)
    y_max = 1;
else
    y_max = max(r_fin);
    if y_max <= 0, y_max = 1; end
end
ylim([0 y_max*1.18]);
for m=1:5
    text(m, robust_score(m)+y_max*0.035, sprintf('%.2f', robust_score(m)), ...
        'HorizontalAlignment','center','FontSize',8,'FontWeight','bold');
end

fprintf('[Task2-Path] Complete. → yaw_best updated based on robust/path criteria: %s\n', yaw_best_label);

%% ── Local functions ──────────────────────────────────────
function [X, Y, H] = integrate_path_from_yaw(yaw_deg, v, dt, gps_x, gps_y, gps_hdg, start_idx, N)
    X = NaN(N,1); Y = NaN(N,1); H = NaN(N,1);
    X(start_idx) = gps_x(start_idx);
    Y(start_idx) = gps_y(start_idx);
    H(start_idx) = gps_hdg(start_idx);
    for k = start_idx:N-1
        yaw_rate_enu = -deg2rad(yaw_deg(k));
        H(k+1) = H(k) + yaw_rate_enu * dt;
        X(k+1) = X(k) + v(k) * cos(H(k+1)) * dt;
        Y(k+1) = Y(k) + v(k) * sin(H(k+1)) * dt;
    end
end

function [xs, ys] = integrate_segment_from_yaw(yaw_deg, v, dt, gps_x, gps_y, gps_hdg, s, e)
    L = e - s + 1;
    xs = zeros(L,1); ys = zeros(L,1);
    h = gps_hdg(s);
    xs(1) = gps_x(s); ys(1) = gps_y(s);
    for kk = 1:L-1
        k = s + kk - 1;
        yaw_rate_enu = -deg2rad(yaw_deg(k));
        h = h + yaw_rate_enu * dt;
        xs(kk+1) = xs(kk) + v(k) * cos(h) * dt;
        ys(kk+1) = ys(kk) + v(k) * sin(h) * dt;
    end
end

function metrics = calc_path_metrics(path_x, path_y, gps_x, gps_y, mask)
    metrics = NaN(4, numel(path_x));
    for m = 1:numel(path_x)
        X = path_x{m}; Y = path_y{m};
        valid = mask & isfinite(X) & isfinite(Y) & isfinite(gps_x) & isfinite(gps_y);
        if ~any(valid)
            continue;
        end
        err = hypot(X(valid)-gps_x(valid), Y(valid)-gps_y(valid));
        if isempty(err) || all(~isfinite(err))
            continue;
        end
        err = err(isfinite(err));
        metrics(1,m) = sqrt(mean(err.^2));
        metrics(2,m) = mean(abs(err));
        metrics(3,m) = max(abs(err));
        last_valid = find(valid,1,'last');
        metrics(4,m) = hypot(X(last_valid)-gps_x(last_valid), Y(last_valid)-gps_y(last_valid));
    end
end

function y = normalize_score_safe(x)
    y = NaN(size(x));
    good = isfinite(x);
    if ~any(good)
        y(:) = inf;
        return;
    end
    base = min(x(good));
    if ~isfinite(base) || base <= eps
        base = eps;
    end
    y(good) = x(good) ./ base;
    y(~good) = inf;
end

function rgb = hex2rgb_path(hex)
    hex = strrep(hex,'#','');
    rgb = [hex2dec(hex(1:2)), hex2dec(hex(3:4)), hex2dec(hex(5:6))] / 255;
end

function s = short_yaw_name(name)
    if ~isempty(strfind(name,'YF1')), s='YF1';
    elseif ~isempty(strfind(name,'YF2')), s='YF2';
    elseif ~isempty(strfind(name,'YF3')), s='YF3';
    elseif ~isempty(strfind(name,'YF4')), s='YF4';
    elseif ~isempty(strfind(name,'YF5')), s='YF5';
    else, s=name;
    end
end