%% =========================================================
%  Task4_comparison.m
%  Late Fusion (Decoupled) vs Early Fusion (Joint) Final Comparison
%
%  Quantitatively and visually compares the differences between the two approaches
%  using the output variables (lf_*, ef_*) from Task3_LateFusion.m and Task3_EarlyFusion.m.
%  =========================================================

fprintf('\n=========================================================\n');
fprintf(' [Task4] Late Fusion vs Early Fusion Final Comparison\n');
fprintf('=========================================================\n\n');

%% ── Prerequisite Check ──────────────────────────────────────
needed = {'lf_X','lf_Y','lf_rmse','lf_drift','lf_rmse_all','lf_drift_all', ...
          'ef_X','ef_Y','ef_rmse','ef_drift','ef_rmse_all','ef_drift_all', ...
          't','gpsXE','gpsYE','evalE','tsE','teE'};
for i = 1:length(needed)
    if ~exist(needed{i},'var')
        fprintf('  ⚠ Some Task3 variables (%s) are missing. Please check Task3_Late/EarlyFusion.\n', needed{i});
    end
end

% Variable mapping (Using Early Fusion indices as reference)
gps_x = gpsXE;
gps_y = gpsYE;
tun_s = tsE;
tun_e = teE;
eval_mask = evalE;

%% ══════════════════════════════════════════════════════
%  STEP 1: Calculate and Output Quantitative Metrics
%% ══════════════════════════════════════════════════════
rmse_dec = lf_rmse;
rmse_jnt = ef_rmse;
drift_dec = lf_drift;
drift_jnt = ef_drift;

imp_rmse  = (rmse_dec - rmse_jnt) / rmse_dec * 100;
imp_drift = (drift_dec - drift_jnt) / drift_dec * 100;

fprintf('\n========================================================================\n');
fprintf('   Late Fusion (Decoupled) vs Early Fusion (Joint) Comparison (Lower = Better)\n');
fprintf('------------------------------------------------------------------------\n');
fprintf(' %-25s %12s %12s %10s\n','Metric','Late(Dec)','Early(Jnt)','Improvement');
fprintf('%s\n', repmat('-',1,70));
fprintf(' %-25s %12.3f %12.3f %9.1f%%\n','RMSE_XY [m]',       rmse_dec, rmse_jnt, imp_rmse);
fprintf(' %-25s %12.3f %12.3f %9.1f%%\n','Tunnel Drift [m]',  drift_dec, drift_jnt, imp_drift);
fprintf('========================================================================\n');

%% ══════════════════════════════════════════════════════
%  STEP 2: Visualization
%% ══════════════════════════════════════════════════════
fprintf('\n[Visualization] Generating final path and error comparison graphs...\n');

% ─ Plot 1: 2D Path Comparison ─
figure('Name','[T4] Late vs Early Path','Position',[50 50 1400 600]);
subplot(1,2,1); hold on;
plot(gps_x(eval_mask), gps_y(eval_mask), 'k.', 'MarkerSize', 2, 'DisplayName', 'GPS Truth');
plot(lf_X, lf_Y, 'b-', 'LineWidth', 1.2, 'DisplayName', sprintf('Late Fusion (RMSE=%.1fm)', rmse_dec));
plot(ef_X, ef_Y, 'r-', 'LineWidth', 1.5, 'DisplayName', sprintf('Early Fusion (RMSE=%.1fm)', rmse_jnt));
plot(gps_x(tun_s:tun_e), gps_y(tun_s:tun_e), 'm--', 'LineWidth', 2, 'DisplayName', 'Tunnel Area');
hold off;
xlabel('X [m]'); ylabel('Y [m]');
title(sprintf('Full Path: Late vs Early (Improvement %.1f%%)', imp_rmse));
legend('Location','best','FontSize',9); grid on; axis equal;

subplot(1,2,2); hold on;
N_pts = length(gps_x);
idx_z = max(1,tun_s-800):min(N_pts,tun_e+800);
plot(gps_x(idx_z), gps_y(idx_z), 'k.', 'MarkerSize', 3, 'DisplayName', 'GPS');
plot(lf_X(idx_z), lf_Y(idx_z), 'b-', 'LineWidth', 1.5, ...
     'DisplayName', sprintf('Late Fusion (Drift=%.1fm)', drift_dec));
plot(ef_X(idx_z), ef_Y(idx_z), 'r-', 'LineWidth', 2.0, ...
     'DisplayName', sprintf('Early Fusion (Drift=%.1fm)', drift_jnt));
plot(gps_x(tun_s), gps_y(tun_s), 'go', 'MarkerSize',10,'LineWidth',2,'DisplayName','Tunnel Start');
plot(gps_x(tun_e), gps_y(tun_e), 'rs', 'MarkerSize',10,'LineWidth',2,'DisplayName','Tunnel End');
hold off;
xlabel('X [m]'); ylabel('Y [m]');
title(sprintf('Tunnel Section Zoom-in (Drift Improvement %.1f%%)', imp_drift));
legend('Location','best','FontSize',9); grid on; axis equal;

% ─ Plot 2: All Algorithms Comparison (L1~L3 Late vs E3 Early) ─
%   E1, E2는 실제 계산값 없음(NaN) → 제거하고 실제 결과만 표시
figure('Name','[T4] All Algorithms Comparison','Position',[100 700 1000 480]);

% 실제 값이 있는 것만 추출: L1, L2, L3, E3
valid_rmse  = [lf_rmse_all(1), lf_rmse_all(2), lf_rmse_all(3), ef_rmse_all(3)];
valid_drift = [lf_drift_all(1), lf_drift_all(2), lf_drift_all(3), ef_drift_all(3)];
valid_labels = {'L1 Pure DR','L2 3-State','L3 5-State (Late Best)','E3 8-State (Early)'};
cmp_col4 = [0.7 0.7 0.9; 0.5 0.5 0.85; 0.25 0.45 0.85; 0.85 0.3 0.1];

subplot(1,2,1);
bCmp1 = bar(valid_rmse,'FaceColor','flat');
for k=1:4, bCmp1.CData(k,:)=cmp_col4(k,:); end
set(gca,'XTickLabel',valid_labels,'XTickLabelRotation',25,'FontSize',8);
ylabel('RMSE [m]'); title('Late vs Early: Global RMSE'); grid on;
xline(3.5,'k--','LineWidth',1.5);
text(2,   max(valid_rmse)*0.95,'← Late Fusion','HorizontalAlignment','center','FontSize',9,'Color',[0.2 0.2 0.8]);
text(4.0, max(valid_rmse)*0.95,'Early →','HorizontalAlignment','center','FontSize',9,'Color',[0.8 0.2 0.1]);
for k=1:4
    if isfinite(valid_rmse(k))
        text(k, valid_rmse(k)+max(valid_rmse)*0.02, sprintf('%.1f',valid_rmse(k)), ...
             'HorizontalAlignment','center','FontSize',8,'FontWeight','bold');
    end
end

subplot(1,2,2);
bCmp2 = bar(valid_drift,'FaceColor','flat');
for k=1:4, bCmp2.CData(k,:)=cmp_col4(k,:); end
set(gca,'XTickLabel',valid_labels,'XTickLabelRotation',25,'FontSize',8);
ylabel('Drift [m]'); title('Late vs Early: Tunnel Drift'); grid on;
xline(3.5,'k--','LineWidth',1.5);
text(2,   max(valid_drift)*0.95,'← Late Fusion','HorizontalAlignment','center','FontSize',9,'Color',[0.2 0.2 0.8]);
text(4.0, max(valid_drift)*0.95,'Early →','HorizontalAlignment','center','FontSize',9,'Color',[0.8 0.2 0.1]);
for k=1:4
    if isfinite(valid_drift(k))
        text(k, valid_drift(k)+max(valid_drift)*0.02, sprintf('%.1f',valid_drift(k)), ...
             'HorizontalAlignment','center','FontSize',8,'FontWeight','bold');
    end
end
sgtitle('Late Fusion vs Early Fusion: All Algorithms Comprehensive Comparison','FontWeight','bold');

%% ══════════════════════════════════════════════════════
%  STEP 3: Summary
%% ══════════════════════════════════════════════════════
fprintf('\n[Task4] Comparison Complete.\n');
fprintf('  Conclusion: Early Fusion through Joint Optimization\n');
if imp_rmse >= 0 && imp_drift >= 0
    fprintf('        brings performance improvements in both RMSE (+%.1f%%) and Drift (+%.1f%%).\n', imp_rmse, imp_drift);
else
    fprintf('        results in relative changes: RMSE (%+.1f%%) and Drift (%+.1f%%) compared to Late Fusion.\n', imp_rmse, imp_drift);
end