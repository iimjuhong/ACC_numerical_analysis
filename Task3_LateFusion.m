%% =========================================================
%  Task3_LateFusion.m  (Late Fusion - Decoupled)
%
%  [Concept]
%   Late Fusion strategy that takes independently estimated results from Task1 (v_best) and Task2 (yaw_best)
%   as prediction inputs to estimate 2D position.
%
%  [Algorithms]
%   L1  Pure Dead Reckoning   (Direct integration of v_best + yaw_best, baseline)
%   L2  3-State EKF [X,Y,Yaw]               (Corrected with GPS x/y/heading)
%   L3  5-State EKF [X,Y,Yaw,v,b_a]         (GPS + v_best/yaw_best + bias estimation)
%
%  ※ Required before execution:
%     Task1_main.m → Task1_advanced.m → Task2 chain → Task2_yaw_path_eval.m
%  =========================================================

fprintf('\n=========================================================\n');
fprintf(' [Task3] Late Fusion: v_best + yaw_best → 2D Position Estimation\n');
fprintf('=========================================================\n\n');

%% ── Prerequisite Check ──────────────────────────────────────
required_vars = {'v_best','yaw_best','t','data','accel','spd2d','whl_avg','yaw_imu'};
for i = 1:length(required_vars)
    if ~exist(required_vars{i},'var')
        error('Missing required variable ''%s''. Please run the prerequisite scripts first.', required_vars{i});
    end
end

%% ══════════════════════════════════════════════════════
%  STEP 1: GPS Coordinate Transformation + Data Synchronization
%% ══════════════════════════════════════════════════════
fprintf('[1/6] Converting GPS to local X,Y...\n');

NL = min([length(t), length(data.GpsNumSats), length(data.PosLat)]);

tL       = t(1:NL);
dtL      = mean(diff(tL));
accelL   = accel(1:NL);
spd2dL   = spd2d(1:NL);
whlL     = whl_avg(1:NL);
yaw_imuL = -yaw_imu(1:NL) * (pi/180);   % ENU sign inversion, rad/s
vL       = v_best(1:NL);
ywL      = -yaw_best(1:NL) * (pi/180);  % ENU sign inversion, rad/s

lat = data.PosLat(1:NL);
lon = data.PosLon(1:NL);

raw_hdop = data.HDOP;   raw_sats = data.GpsNumSats;
hdopL = zeros(NL,1);    satsL = zeros(NL,1);
lh = min(NL,length(raw_hdop)); hdopL(1:lh)=raw_hdop(1:lh);
ls = min(NL,length(raw_sats)); satsL(1:ls)=raw_sats(1:ls);
if lh<NL, hdopL(lh+1:end)=hdopL(lh); end
if ls<NL, satsL(ls+1:end)=satsL(ls); end

v0_idxL = find(lat>0 & spd2dL>1.0, 1, 'first');
if isempty(v0_idxL), v0_idxL=1; end
lat0=lat(v0_idxL); lon0=lon(v0_idxL);
Re=6371000;
gpsXL = Re*cos(lat0*pi/180).*(lon-lon0)*(pi/180);
gpsYL = Re*(lat-lat0)*(pi/180);
gpsYawL = pi/2 - deg2rad(data.AngleHeading(1:NL));

fprintf('   GPS Origin: Lat=%.5f, Lon=%.5f (idx=%d)\n', lat0, lon0, v0_idxL);

%% ══════════════════════════════════════════════════════
%  STEP 2: Outage Section Mask (Task1 Link or Auto-Search)
%% ══════════════════════════════════════════════════════
fprintf('\n[2/6] Generating Tunnel/GPS-only outage section masks...\n');

if exist('task1_sim_tunnel_mask','var') && length(task1_sim_tunnel_mask)>=NL
    simTunL = logical(task1_sim_tunnel_mask(1:NL));
else
    smYR    = movmean(abs(yaw_imuL),200);
    sr      = v0_idxL : NL-5000;
    [~,lci] = max(smYR(sr));
    cc      = sr(1)+lci-1;
    tsL     = max(v0_idxL+100, cc-500);
    teL     = min(NL, cc+1500);
    simTunL = false(NL,1);
    simTunL(tsL:teL)=true;
end
tsL = find(simTunL,1,'first');
teL = find(simTunL,1,'last');
if isempty(tsL), tsL=v0_idxL; end
if isempty(teL), teL=tsL; end
fprintf('   Tunnel/GPS outage: t=%.1f ~ %.1f sec (%.1f sec)\n', tL(tsL),tL(teL),tL(teL)-tL(tsL));

if exist('task1_gps_only_mask','var') && length(task1_gps_only_mask)>=NL
    gpsOnlyL = logical(task1_gps_only_mask(1:NL)) & ~simTunL;
else
    gpsOnlyL = false(NL,1);
end
gosL = find(gpsOnlyL,1,'first');
goeL = find(gpsOnlyL,1,'last');
if ~isempty(gosL)
    fprintf('   GPS-only outage: t=%.1f ~ %.1f sec\n', tL(gosL),tL(goeL));
else
    fprintf('   GPS-only outage: None\n');
end

outageL  = simTunL | gpsOnlyL;
mxL  = gpsXL;  mxL(outageL)=NaN;
myL  = gpsYL;  myL(outageL)=NaN;
mvL  = spd2dL; mvL(outageL)=NaN;
mywL = gpsYawL;mywL(outageL)=NaN;

%% ══════════════════════════════════════════════════════
%  STEP 3: L1 Pure Dead Reckoning (v_best + yaw_best)
%% ══════════════════════════════════════════════════════
fprintf('\n[3/6] L1 Pure Dead Reckoning (v_best + yaw_best)...\n');
XL1=zeros(NL,1); YL1=zeros(NL,1); YwL1=zeros(NL,1);
XL1(v0_idxL)=gpsXL(v0_idxL); YL1(v0_idxL)=gpsYL(v0_idxL);
YwL1(v0_idxL)=gpsYawL(v0_idxL);
for k=v0_idxL+1:NL
    YwL1(k) = YwL1(k-1) + ywL(k-1)*dtL;
    XL1(k)  = XL1(k-1)  + vL(k-1)*cos(YwL1(k))*dtL;
    YL1(k)  = YL1(k-1)  + vL(k-1)*sin(YwL1(k))*dtL;
end

%% ══════════════════════════════════════════════════════
%  STEP 4: L2 3-State EKF [X, Y, Yaw]
%% ══════════════════════════════════════════════════════
fprintf('\n[4/6] L2 (3-State) & L3 (5-State) EKF...\n');
[XL2,YL2,YwL2,vL2,~] = lf_ekf_run(mxL,myL,mywL,mvL, whlL,accelL,vL,ywL, ...
                                     hdopL,satsL,dtL,v0_idxL,NL, 3, []);

%% ── L3: 5-State EKF + fminsearch Auto-Optimization ──────────
% Optimize with downsample → Re-simulate with full data
DS_LF = 10;
dsIdx = 1:DS_LF:NL;
te_idx_ds = find(simTunL(dsIdx), 1, 'last');
eval_mask_ds = ~outageL(dsIdx) & (gpsXL(dsIdx)~=0);

cost_L3 = @(p) lf_ekf_cost(abs(p), gpsXL(dsIdx),gpsYL(dsIdx), mxL(dsIdx),myL(dsIdx),mywL(dsIdx), ...
    mvL(dsIdx),whlL(dsIdx),accelL(dsIdx),vL(dsIdx),ywL(dsIdx), ...
    hdopL(dsIdx),satsL(dsIdx),dtL*DS_LF, ...
    max(1,round(v0_idxL/DS_LF)), length(dsIdx), eval_mask_ds, te_idx_ds);
p0L3  = [1.0, 1e-5];
optsL = optimset('Display','iter','MaxIter',20,'MaxFunEvals',50,'TolFun',1e-4);
pOptL3 = abs(fminsearch(cost_L3, p0L3, optsL));
fprintf('\n   Optimal L3: R_GPS=%.2f, Q_ba=%.2e\n', pOptL3(1), pOptL3(2));
[XL3,YL3,YwL3,vL3,baL3] = lf_ekf_run(mxL,myL,mywL,mvL, whlL,accelL,vL,ywL, ...
                                        hdopL,satsL,dtL,v0_idxL,NL, 5, pOptL3);

%% ══════════════════════════════════════════════════════
%  STEP 5: Quantitative Evaluation
%% ══════════════════════════════════════════════════════
fprintf('\n[5/6] Quantitative Evaluation...\n');

evalL = ~outageL & (gpsXL~=0) & (lat>0);
rmse_fn = @(X,Y) sqrt(mean((X(evalL)-gpsXL(evalL)).^2 + (Y(evalL)-gpsYL(evalL)).^2));
drift_fn= @(X,Y) sqrt((X(teL)-gpsXL(teL))^2 + (Y(teL)-gpsYL(teL))^2);

rL1=rmse_fn(XL1,YL1); dL1=drift_fn(XL1,YL1);
rL2=rmse_fn(XL2,YL2); dL2=drift_fn(XL2,YL2);
rL3=rmse_fn(XL3,YL3); dL3=drift_fn(XL3,YL3);

if ~isempty(goeL)
    gpsDriftL = [sqrt((XL1(goeL)-gpsXL(goeL))^2+(YL1(goeL)-gpsYL(goeL))^2), ...
                 sqrt((XL2(goeL)-gpsXL(goeL))^2+(YL2(goeL)-gpsYL(goeL))^2), ...
                 sqrt((XL3(goeL)-gpsXL(goeL))^2+(YL3(goeL)-gpsYL(goeL))^2)];
else
    gpsDriftL = nan(1,3);
end

fprintf('\n========================================================================\n');
fprintf(' [Late Fusion 2D Position Estimation Performance]\n');
fprintf(' %-30s %12s %12s\n','Algorithm','RMSE_XY [m]','Tun Drift [m]');
fprintf('%s\n',repmat('-',1,58));
fprintf(' %-30s %12.3f %12.3f\n','L1 Pure DR (v_best+yaw)',rL1,dL1);
fprintf(' %-30s %12.3f %12.3f\n','L2 3-State EKF',        rL2,dL2);
fprintf(' %-30s %12.3f %12.3f\n','L3 5-State EKF',        rL3,dL3);
if ~isempty(goeL)
    fprintf('\n [GPS-only Final Drift] L1=%.3f, L2=%.3f, L3=%.3f m\n', ...
            gpsDriftL(1),gpsDriftL(2),gpsDriftL(3));
end
fprintf('========================================================================\n');

%% Error Analysis by Failure Source
yawFailL = false(NL,1);
if exist('fail_ranges_full','var') && ~isempty(fail_ranges_full)
    for rr=1:size(fail_ranges_full,1)
        ys=max(1,min(NL,round(fail_ranges_full(rr,1))));
        ye=max(1,min(NL,round(fail_ranges_full(rr,2))));
        if ye>=ys, yawFailL(ys:ye)=true; end
    end
elseif exist('fail_s_full','var') && exist('fail_e_full','var')
    ys=max(1,min(NL,round(fail_s_full)));
    ye=max(1,min(NL,round(fail_e_full)));
    if ye>=ys, yawFailL(ys:ye)=true; end
end
rgnLabL  = {'Tunnel/GPS outage','GPS-only','Yaw sensor-only','GPS+Yaw combined'};
rgnMaskL = {simTunL & ~yawFailL, gpsOnlyL & ~yawFailL, yawFailL & ~outageL, yawFailL & outageL};
algX_L   = {XL1,XL2,XL3};  algY_L = {YL1,YL2,YL3};
attrFinL = nan(4,3);
for rr=1:4
    idxR = find(rgnMaskL{rr} & isfinite(gpsXL) & isfinite(gpsYL) & (lat>0));
    if isempty(idxR), continue; end
    for aa=1:3
        exy = sqrt((algX_L{aa}(idxR)-gpsXL(idxR)).^2 + (algY_L{aa}(idxR)-gpsYL(idxR)).^2);
        attrFinL(rr,aa) = exy(end);
    end
end
fprintf('\n [Final Position Error by Failure Source (m)]\n');
fprintf(' %-22s %12s %12s %12s\n','Region','L1','L2','L3');
fprintf('%s\n',repmat('-',1,64));
for rr=1:4
    if all(isnan(attrFinL(rr,:)))
        fprintf(' %-22s %12s %12s %12s\n',rgnLabL{rr},'N/A','N/A','N/A');
    else
        fprintf(' %-22s %12.3f %12.3f %12.3f\n',rgnLabL{rr}, ...
                attrFinL(rr,1),attrFinL(rr,2),attrFinL(rr,3));
    end
end

%% ══════════════════════════════════════════════════════
%  STEP 6: Visualization
%% ══════════════════════════════════════════════════════
fprintf('\n[6/6] Visualization...\n');

algLabL = {'L1 Pure DR','L2 3-State','L3 5-State'};
colL    = {[0.7 0.7 0.7],[0.3 0.55 0.9],[0.9 0.2 0.2]};
lwL     = [0.8, 1.0, 1.8];
rmse_lab_vals = [rL1 rL2 rL3];

%% Plot 1: 2D Path Full + Tunnel Zoom
figure('Name','[LF] 2D Path','Position',[50 50 1400 600]);
subplot(1,2,1); hold on;
plot(gpsXL(evalL),gpsYL(evalL),'k.','MarkerSize',2,'DisplayName','GPS Truth');
for aa=1:3
    plot(algX_L{aa},algY_L{aa},'Color',colL{aa},'LineWidth',lwL(aa), ...
         'DisplayName',sprintf('%s (%.1fm)',...
         algLabL{aa}, rmse_lab_vals(aa)));
end
if ~isempty(gosL)
    plot(gpsXL(gosL:goeL),gpsYL(gosL:goeL),'c--','LineWidth',2,'DisplayName','GPS-only');
end
plot(gpsXL(tsL:teL),gpsYL(tsL:teL),'m--','LineWidth',2.5,'DisplayName','Tunnel');
hold off; xlabel('X [m]'); ylabel('Y [m]'); title('Late Fusion 2D Path Comparison');
legend('Location','best','FontSize',8); grid on; axis equal;

subplot(1,2,2); hold on;
idxZ = max(1,tsL-800):min(NL,teL+800);
plot(gpsXL(idxZ),gpsYL(idxZ),'k.','MarkerSize',3,'DisplayName','GPS');
drift_lab_vals = [dL1 dL2 dL3];
for aa=1:3
    plot(algX_L{aa}(idxZ),algY_L{aa}(idxZ),'Color',colL{aa},'LineWidth',lwL(aa)+0.2,...
         'DisplayName',sprintf('%s Drift=%.1fm',algLabL{aa}, drift_lab_vals(aa)));
end
buf=300;
xlim([min(XL3(idxZ))-buf, max(XL3(idxZ))+buf]);
ylim([min(YL3(idxZ))-buf, max(YL3(idxZ))+buf]);
hold off; xlabel('X [m]'); ylabel('Y [m]'); title('Tunnel Section Zoom-in');
legend('Location','best','FontSize',8); grid on; axis equal;
sgtitle('Task3 Late Fusion: L1/L2/L3 Path Comparison','FontWeight','bold');

%% Plot 2: Speed & Yaw Rate Comparison (Tunnel Section)
figure('Name','[LF] Velocity & Yaw','Position',[50 700 1400 500]);
idxS = max(1,tsL-600):min(NL,teL+600);
subplot(2,1,1); hold on;
plot(tL(idxS), spd2dL(idxS), 'k-', 'LineWidth',2, 'DisplayName','GPS Speed2D');
plot(tL(idxS), vL(idxS),     'r--','LineWidth',1.5,'DisplayName','v\_best (Task1 input)');
plot(tL(idxS), vL2(idxS),    'b-', 'LineWidth',1.2,'DisplayName','L2 EKF v');
plot(tL(idxS), vL3(idxS),    'g-', 'LineWidth',1.2,'DisplayName','L3 EKF v');
hold off; xlabel('Time [s]'); ylabel('[m/s]'); title('Speed Comparison (Before/After Tunnel)');
legend('Location','best'); grid on;

subplot(2,1,2); hold on;
plot(tL(idxS), yaw_imuL(idxS)*180/pi,'k-','LineWidth',1.5,'DisplayName','AngRateZ (raw)');
plot(tL(idxS), ywL(idxS)*180/pi,     'r--','LineWidth',1.5,'DisplayName','yaw\_best (Task2 input)');
hold off; xlabel('Time [s]'); ylabel('[deg/s]'); title('Yaw Rate Comparison (Before/After Tunnel)');
legend('Location','best'); grid on;
sgtitle('Late Fusion: Speed & Yaw Rate Comparison','FontWeight','bold');

%% Plot 3: L3 Bias Estimation Time Series
figure('Name','[LF] L3 Bias','Position',[50 1220 900 350]);
plot(tL/60, baL3, 'r-', 'LineWidth',1.2);
xlabel('Time [min]'); ylabel('[m/s²]'); title('L3 5-State EKF: IMU Acceleration Bias Estimation (b_a)');
grid on;

%% Plot 4: RMSE + Drift Benchmark
figure('Name','[LF] Benchmark','Position',[1000 50 600 500]);
rmseAllL  = [rL1, rL2, rL3];
driftAllL = [dL1, dL2, dL3];
bcolL = cell2mat(colL');

subplot(2,1,1);
bL1 = bar(rmseAllL,'FaceColor','flat');
for k=1:3, bL1.CData(k,:)=bcolL(k,:); end
set(gca,'XTickLabel',algLabL); ylabel('RMSE [m]'); title('2D Position RMSE'); grid on;
for k=1:3
    text(k, rmseAllL(k)+max(rmseAllL)*0.02, sprintf('%.1fm',rmseAllL(k)), ...
         'HorizontalAlignment','center','FontSize',9,'FontWeight','bold');
end

subplot(2,1,2);
bL2 = bar(driftAllL,'FaceColor','flat');
for k=1:3, bL2.CData(k,:)=bcolL(k,:); end
set(gca,'XTickLabel',algLabL); ylabel('Drift [m]'); title('Tunnel Final Drift'); grid on;
for k=1:3
    text(k, driftAllL(k)+max(driftAllL)*0.02, sprintf('%.1fm',driftAllL(k)), ...
         'HorizontalAlignment','center','FontSize',9,'FontWeight','bold');
end
sgtitle('Late Fusion Algorithm Benchmark','FontWeight','bold');

%% Plot 5: Failure Source Attribution Bar Chart (Log Scale)
figure('Name', '[LF] Failure Source Attribution', 'Position', [150, 150, 800, 500]);
b_attrL = bar(attrFinL, 'grouped');

% Align colors with L1, L2, L3
for aa = 1:3
    b_attrL(aa).FaceColor = colL{aa};
    b_attrL(aa).DisplayName = algLabL{aa};
end

set(gca, 'XTickLabel', rgnLabL, 'XTickLabelRotation', 15, 'FontSize', 10);

% Crucial: Apply Log Scale to Y-axis because L1 errors are massive (~3300m)
% compared to L2/L3 errors (~0.2m to 16m), which would otherwise be invisible.
set(gca, 'YScale', 'log');

ylabel('Final Position Error [m] (Log Scale)', 'FontWeight', 'bold');
title('Robustness Verification: Final Error by Failure Source (Late Fusion)', 'FontWeight', 'bold', 'FontSize', 12);
grid on; legend('Location', 'best');

% Add value labels on top of bars (Adjusted for Log Scale visual spacing)
for i = 1:size(attrFinL, 1)
    for j = 1:size(attrFinL, 2)
        if ~isnan(attrFinL(i,j))
            x_pos = b_attrL(j).XEndPoints(i);
            y_pos = attrFinL(i,j);
            % Use a multiplier for Y position due to log scale
            text(x_pos, y_pos * 1.3, sprintf('%.1f', y_pos), ...
                'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', ...
                'FontSize', 9, 'FontWeight', 'bold');
        end
    end
end

%% ── Export (For Task4 Comparison) ────────────────────────────────
lf_X     = XL3; lf_Y     = YL3; lf_Yaw   = YwL3;
lf_v     = vL3; lf_rmse  = rL3; lf_drift = dL3;
lf_bias_a  = baL3;
lf_algo_labels = algLabL;
lf_rmse_all    = rmseAllL;
lf_drift_all   = driftAllL;
lf_attr_final  = attrFinL;
lf_region_labels = rgnLabL;

fprintf('\n[Task3 Late Fusion] Complete.\n');
fprintf('  v_best input: Task1 / yaw_best input: Task2 (Decoupled)\n');
fprintf('  Best: L3 5-State EKF → RMSE=%.3f m, Drift=%.3f m\n', rL3, dL3);

%% ═══════════════════════════════════════════════════════════════
%  Internal Function 1: Late Fusion EKF Execution
%  nState=3 → L2 (X,Y,Yaw)
%  nState=5 → L3 (X,Y,Yaw,v,b_a)
%% ═══════════════════════════════════════════════════════════════
function [X,Y,Yaw,v_out,ba_out] = lf_ekf_run( ...
    mx,my,myaw,mv, whl, acc, v_ext, yw_ext, ...
    hdop, sats, dt, v0_idx, N, nState, param)

    X=zeros(N,1); Y=zeros(N,1); Yaw=zeros(N,1);
    v_out=zeros(N,1); ba_out=zeros(N,1);

    X(v0_idx)   = mx(v0_idx);
    Y(v0_idx)   = my(v0_idx);
    Yaw(v0_idx) = myaw(v0_idx);
    v_out(v0_idx) = max(mv(v0_idx), 0);

    % Parameters
    if nState==5 && ~isempty(param)
        R_gps_pos = max(param(1), 0.1);
        q_ba      = max(param(2), 1e-10);
    else
        R_gps_pos = 2.0;
        q_ba      = 1e-6;
    end

    % Initial Covariance & Process Noise
    P  = eye(nState) * 5;
    if nState==5, P(5,5)=0.01; end
    Q  = zeros(nState);
    Q(1,1)=1e-2; Q(2,2)=1e-2; Q(3,3)=1e-3;
    if nState>=4, Q(4,4)=5e-2; end
    if nState>=5, Q(5,5)=q_ba; end

    for k = v0_idx+1 : N
        % ── Prediction: Use v_ext, yw_ext as model inputs ──────
        if nState >= 4
            v_k   = v_out(k-1);
            ba_k  = (nState>=5) * ba_out(k-1);
            v_p   = v_k + (acc(k-1) - ba_k) * dt;
        else
            % Pure Late Fusion like L2 (3-State): Use v_best directly
            v_p   = v_ext(k-1);
        end
        v_p   = max(v_p, 0);
        yw_p  = Yaw(k-1) + yw_ext(k-1) * dt;        % Use Task2 yaw_best
        yw_p  = atan2(sin(yw_p), cos(yw_p));
        X_p   = X(k-1) + v_p * cos(yw_p) * dt;
        Y_p   = Y(k-1) + v_p * sin(yw_p) * dt;

        % Construct state prediction vector
        xp    = zeros(nState,1);
        xp(1) = X_p; xp(2) = Y_p; xp(3) = yw_p;
        if nState>=4, xp(4) = v_p; end
        if nState>=5, xp(5) = ba_k; end

        % Jacobian
        F      = eye(nState);
        F(1,3) = -v_p * sin(yw_p) * dt;
        F(2,3) =  v_p * cos(yw_p) * dt;
        if nState >= 4
            F(1,4) =  cos(yw_p) * dt;
            F(2,4) =  sin(yw_p) * dt;
        end
        if nState>=5
            F(1,5) = -cos(yw_p) * dt^2;
            F(2,5) = -sin(yw_p) * dt^2;
            F(4,5) = -dt;
        end

        Pp = F * P * F' + Q;
        Pp = (Pp + Pp') / 2;

        % ── Update ─────────────────────────────────────────────
        gps_ok = ~isnan(mx(k)) && ~isnan(my(k)) && ~isnan(myaw(k)) && ~isnan(mv(k));
        z_whl  = whl(k);
        is_stop= (z_whl < 0.1) && (isnan(mv(k)) || mv(k) < 0.1);

        if gps_ok
            gps_bad = (hdop(k)>3.0) || (sats(k)<4);
            if ~gps_bad && nState >= 4
                innov_v = mv(k) - xp(4);
                S_v = Pp(4,4) + 0.5;
                if (innov_v^2/S_v) > 9.0, gps_bad=true; end
            end
            if ~gps_bad
                if nState == 3
                    H = [1 0 0;
                         0 1 0;
                         0 0 1];
                    z = [mx(k); my(k); myaw(k)];
                    R = diag([R_gps_pos, R_gps_pos, 0.3]);
                else
                    H = [1 0 0 0 0;
                         0 1 0 0 0;
                         0 0 1 0 0;
                         0 0 0 1 0;
                         0 0 0 1 0];
                    H = H(1:5, 1:nState);
                    z = [mx(k); my(k); myaw(k); mv(k); z_whl];
                    R = diag([R_gps_pos, R_gps_pos, 0.3, 0.5, 0.5]);
                end
            else
                % GPS bad: Wheel speed + Task1 v_best correction
                if nState == 3
                    H = zeros(0,3);    z = zeros(0,1);    R = zeros(0,0);
                else
                    H = [0 0 0 1 0; 0 0 0 1 0];
                    H = H(:,1:nState);
                    z = [z_whl; v_ext(k)];    R = diag([0.5, 0.5]);
                end
            end
        else
            if nState == 3
                H = zeros(0,3);    z = zeros(0,1);    R = zeros(0,0);
            else
                H = [0 0 0 1 0; 0 0 0 1 0];
                H = H(:,1:nState);
                z = [z_whl; v_ext(k)];    R = diag([0.5, 0.5]);
            end
        end

        z_hat = H * xp;
        y_res = z - z_hat;
        if gps_ok && size(H,1)>=3
            y_res(3) = atan2(sin(y_res(3)), cos(y_res(3)));
        end

        S  = H*Pp*H' + R;
        S  = (S+S')/2;
        K  = Pp*H'/S;
        xn = xp + K*y_res;

        IKH = eye(nState) - K*H;
        P   = IKH*Pp*IKH' + K*R*K';
        P   = (P+P')/2;

        if is_stop && nState >= 4
            xn(4) = 0;
            P(4,:)=0; P(:,4)=0; P(4,4)=1e-6;
        end
        xn(3) = atan2(sin(xn(3)), cos(xn(3)));
        if nState>=4, xn(4) = max(xn(4),0); end

        X(k) = xn(1); Y(k) = xn(2); Yaw(k) = xn(3);
        if nState>=4, v_out(k)  = xn(4); else, v_out(k) = v_ext(k); end
        if nState>=5, ba_out(k) = xn(5); end
    end
end

%% ═══════════════════════════════════════════════════════════════
%  Internal Function 2: Cost Function (Using downsampled data)
%% ═══════════════════════════════════════════════════════════════
function cost = lf_ekf_cost(param, rx,ry, mx,my,myaw,mv,whl,acc,v_ext,yw_ext, ...
                              hdop,sats,dt,v0_idx,N, eval_mask, te_idx)
    try
        [X,Y,~,~,~] = lf_ekf_run(mx,my,myaw,mv,whl,acc,v_ext,yw_ext, ...
                                   hdop,sats,dt,v0_idx,N, 5, param);
        
        rmse_xy = sqrt(mean((X(eval_mask)-rx(eval_mask)).^2 + (Y(eval_mask)-ry(eval_mask)).^2));
        drift  = 0;
        if ~isempty(te_idx) && te_idx<N
            drift = sqrt((X(te_idx)-rx(te_idx))^2 + (Y(te_idx)-ry(te_idx))^2);
        end
        cost = rmse_xy + drift*5.0;
        if isnan(cost)||isinf(cost), cost=1e8; end
    catch
        cost = 1e8;
    end
end