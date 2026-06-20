%% =========================================================
%  Task6_ACC_3D_Sim_EarlyFusion.m  (v2)
%  Early Fusion (8-State) EKF Validation — Improved Scenarios + Tunnel Error Suppression
%
%  S1 (0~35s)    Highway Cruise Following (90 km/h)
%  S2 (35~72s)   Gradual Deceleration for Congestion → Recovery
%  S3 (72~108s)  Adjacent Lane Cut-in Response
%  S4 (108~150s) Tunnel GPS Outage → Exit GPS Recovery
% =========================================================
fprintf('=== Task6: ACC 3D Early Fusion Simulation v2 ===\n\n');

%% ── 1. Parameters ──────────────────────────────────────────
cfg.dt   = 0.05;
cfg.T    = 150;
cfg.t    = 0:cfg.dt:cfg.T;
cfg.N    = length(cfg.t);
cfg.skip = 3;
cfg.record_video = true;     % Set to true to save simulation as video
cfg.video_name   = 'EarlyFusion_Simulation_v2.mp4';


cfg.LW   = 3.7;
cfg.RW   = cfg.LW * 3; % 6 lanes (both directions)
cfg.RL   = 3800;
cfg.TXS  = 2400;  cfg.TXE = 3050;  cfg.TH = 5.5;
cfg.VL   = 5.0;   cfg.VW  = 1.9;   cfg.VH = 1.5;

% ACC
cfg.Vset  = 30;    cfg.Thw  = 1.8;   cfg.Dmin  = 5.0;
cfg.Amax  =  2.5;  cfg.Amin = -4.0;  cfg.Aemrg = -8.0;
cfg.Kv    = 0.5;   cfg.Kd   = 0.35;  cfg.Tdgr  = 0.7;

% EKF (8-State Early Fusion Parameters)
cfg.Qv = 5e-3; cfg.Qw = 1e-4; cfg.Qb = 1e-7; 
cfg.Qk = 1e-6; % Kinematic process noise (x, y, yaw)
cfg.Rgps = 2.0; cfg.Rwhl = 0.5;
cfg.Gstd  = 0.8;
cfg.laneY = -(cfg.LW / 2);   % Center of right lane Y

% Scenario boundaries
cfg.S1 = 35;  cfg.S2 = 72;  cfg.S3 = 108;
cfg.Snames = {
    'S1: Highway Cruise (90 km/h)'
    'S2: Congestion Approach & Recovery'
    'S3: Adjacent Lane Cut-in Response'
    'S4: Tunnel — GPS Outage / Dead Reckoning'
};
cfg.Scols = {[0.2 0.5 1],[1 0.55 0.1],[1 0.85 0.1],[0.55 0.55 0.55]};

%% ── 2. Vehicle Initialization ───────────────────────────────────────
ego   = veh_init(0,    cfg.laneY,      0, 22);
lead  = veh_init(80,   cfg.laneY,      0, 25);
cutin = veh_init(-999, -(cfg.LW*1.5),  0, 26);
lead_on = true;  cutin_on = false;  cutting = false;

% Background traffic (5 vehicles) — 4 passing in left lane + 1 following in right rear
bg.x    = [ 160   310  -90   250  -200];
bg.y    = [-(cfg.LW*1.5)  -(cfg.LW*2.5)  cfg.laneY  -(cfg.LW*1.5)  -(cfg.LW*2.5)];
bg.v    = [  30    28    19    30    32 ];
bg.cols = {[0.40 0.85 0.55],[0.85 0.50 0.35],[0.80 0.50 0.80],[0.85 0.78 0.28],[0.35 0.65 0.85]};
bg.v0   = bg.v; % Save initial/target speed
N_bg    = length(bg.x);

%% ── 3. EKF Initialization ───────────────────────────────────────
xhat = [ego.x; ego.y; ego.yaw; ego.v; 0; 0; 0; 0];
Pcov = eye(8) * 5; Pcov(6:8,6:8) = eye(3)*0.01;

%% ── 4. Log Arrays ─────────────────────────────────────────
Z = zeros(cfg.N,1);
logs.ex=Z; logs.ey=Z; logs.ev=Z; logs.ea=Z; logs.ejerk=Z; logs.ttc=Z;
logs.lx=Z; logs.lv=Z; logs.cx=Z; logs.cy=Z; logs.gap=Z;
logs.kx=Z; logs.ky=Z; logs.kv=Z; logs.kb=Z; logs.px=Z; logs.py=Z;
logs.gps=true(cfg.N,1); logs.st=Z; logs.scn=Z;

%% ── 5. Figure ─────────────────────────────────────────────
fig = figure('Name','Task6 ACC Early Fusion EKF v2','Position',[50 50 1600 900],'Color',[0.08 0.08 0.08]);
ax3   = axes(fig,'Position',[0.02 0.38 0.55 0.58]); init_3d(ax3);
axMap = axes(fig,'Position',[0.02 0.05 0.55 0.28]); init_map(axMap);
axV   = axes(fig,'Position',[0.62 0.72 0.36 0.24]); init_ax(axV,'Speed [km/h]','Speed Profile');
axG   = axes(fig,'Position',[0.62 0.39 0.36 0.24]); init_ax(axG,'Gap [m]','Inter-vehicle Distance');
axE   = axes(fig,'Position',[0.62 0.06 0.36 0.24]); init_ax(axE,'Error [m]','EKF Error & 3\sigma Bound');
ht = annotation(fig,'textbox',[0.02 0.90 0.55 0.08],'String','','Color','w','FontSize',11,...
    'FontWeight','bold','EdgeColor','none','BackgroundColor',[0 0 0 0.5],'FontName','Courier New');

if cfg.record_video
    vWriter = VideoWriter(cfg.video_name, 'MPEG-4');
    vWriter.FrameRate = 1 / (cfg.dt * cfg.skip); % 실시간 재생 속도에 맞춤
    open(vWriter);
    fprintf('Video recording enabled: %s\n', cfg.video_name);
end

%% ── 6. Main Loop ─────────────────────────────────────────
fprintf('Running simulation... (%d steps, %.0fs)\n', cfg.N, cfg.T);
prev_yaw   = ego.yaw;
prev_a_cmd = 0;

for k = 1:cfg.N
    t_sim = cfg.t(k);

    %% ── 6-a. Scenario Control ───────────────────────────────
    if t_sim < cfg.S1
        % S1: Highway Cruise Following
        scn = 1;  lead_on = true;  cutin_on = false;
        lead.v = 25;   % 90 km/h cruise

    elseif t_sim < cfg.S2
        % S2: Gradual Deceleration for Congestion → Recovery
        scn = 2;  lead_on = true;  cutin_on = false;
        t_rel = t_sim - cfg.S1;
        if t_rel < 8
            lead.v = 25;                             % Stable section
        elseif t_rel < 23
            lead.v = max(4, lead.v - 1.6*cfg.dt);   % Gradual deceleration ~-1.6 m/s²
        elseif t_rel < 30
            lead.v = 4;                              % Low speed congestion
        else
            lead.v = min(25, lead.v + 1.5*cfg.dt);  % Congestion cleared / Acceleration
        end

    elseif t_sim < cfg.S3
        % S3: Adjacent Lane Cut-in
        scn = 3;  lead_on = true;
        if ~cutin_on           % Deploy cut-in vehicle upon entering S3
            cutin.x = ego.x + 45;          % 기존 70m → 45m (더 가깝게 배치)
            cutin.y = -(cfg.LW * 1.5);
            cutin.v = lead.v;              % 선행차 속도로 초기화
            % 컷인 차량 스폰 시 주변 배경 차량이 겹치면 뒤로 밀어냄 (충돌 버그 수정)
            for b_idx = 1:N_bg
                if bg.y(b_idx) == cutin.y && abs(bg.x(b_idx) - cutin.x) < 30
                    bg.x(b_idx) = cutin.x - 30;
                end
            end
        end
        cutin_on = true;
        lead.v   = min(cfg.Vset-3, lead.v + 1.2*cfg.dt);  % Continuing S2 recovery
        t0 = cfg.S2 + 10;  t1 = cfg.S2 + 28;   % Cut-in trajectory section
        if t_sim < t0
            % 대기 구간: 자차가 25m 부근까지 따라붙도록 속도 조절
            cutting = false;
            cutin.v = max(10, ego.v - 2);
        elseif t_sim >= t0 && t_sim < t1
            % 컷인 진행 구간: Sinusoidal 궤적 유지
            cutting = true;
            frac    = (t_sim - t0) / (t1 - t0);
            cutin.y = -cfg.LW*1.5 + cfg.LW*(1-cos(pi*frac))/2;  % Sinusoidal trajectory
            cutin.v = cfg.Vset - 4;
        else
            % 컷인 완료
            cutting = false;
            cutin.y = cfg.laneY;
            cutin.v = cfg.Vset - 2;
        end

    else
        % S4: Tunnel GPS Outage
        scn = 4;  lead_on = false;  cutin_on = false;
    end
    logs.scn(k) = scn;

    %% Vehicle Position Update
    if lead_on,  lead.x  = lead.x  + lead.v  * cfg.dt; else, lead.x  = -9999; end
    if cutin_on, cutin.x = cutin.x + cutin.v * cfg.dt; else, cutin.x = -9999; end

    %% Background Traffic Update (Integrated validation)
    % Index 3 (Purple follower): Maintain natural gap with ego (Prevent yo-yo effect)
    bg_gap3 = ego.x - bg.x(3) - cfg.VL;
    if bg_gap3 < 20
        bg.v(3) = max(0, ego.v - 0.5); % Slight deceleration if too close
    elseif bg_gap3 < 40
        bg.v(3) = ego.v; % Perfect speed synchronization if at appropriate distance (Stable following)
    else
        bg.v(3) = min(25, bg.v(3) + 0.6*cfg.dt); % Accelerate up to 25m/s to catch up if falling behind
    end
    
    for i = 1:N_bg
        bg.x(i) = bg.x(i) + bg.v(i) * cfg.dt;
        % Wrap-around traffic: Spawn on the opposite side if moving out of screen (front or back)
        if bg.x(i) > ego.x + 400
            bg.x(i) = ego.x - 150 - i*20 - rand()*50;
            bg.v(i) = 22 + rand()*5;
            if i ~= 3, bg.y(i) = -cfg.LW * (1.5 + randi([0 1])); end
        elseif bg.x(i) < ego.x - 200
            if i ~= 3 % Purple follower (No. 3) stays as is even if falling behind (For natural behavior)
                bg.x(i) = ego.x + 300 + i*30 + rand()*100;
                bg.v(i) = 22 + rand()*5;
                bg.y(i) = -cfg.LW * (1.5 + randi([0 1]));
            end
        end
    end
    
    % Simple anti-overlap for background passing cars
    for i = 1:N_bg
        for j = 1:N_bg
            if i ~= j && i ~= 3 && j ~= 3 && bg.y(i) == bg.y(j)
                if bg.x(j) > bg.x(i) && (bg.x(j) - bg.x(i)) < 20
                    bg.v(i) = bg.v(j); % Match speed
                    bg.x(i) = bg.x(j) - 20; % Push back to maintain gap
                end
            end
        end
        % 컷인(Cut-in) 차량과 배경 차량의 겹침/통과 방지
        if cutin_on && i ~= 3 && bg.y(i) == cutin.y
            if cutin.x > bg.x(i) && (cutin.x - bg.x(i)) < 25
                bg.v(i) = min(bg.v(i), cutin.v); 
                bg.x(i) = cutin.x - 25; 
            elseif bg.x(i) > cutin.x && (bg.x(i) - cutin.x) < 25
                bg.x(i) = cutin.x + 25;
            end
        end
        % 선행(Lead) 차량과 배경 차량의 겹침 방지
        if lead_on && i ~= 3 && bg.y(i) == lead.y
            if lead.x > bg.x(i) && (lead.x - bg.x(i)) < 25
                bg.v(i) = min(bg.v(i), lead.v);
                bg.x(i) = lead.x - 25;
            end
        end
    end

    %% ── 6-b. GPS Availability (Position-based) ──────────────────
    in_tun      = (ego.x >= cfg.TXS) && (ego.x <= cfg.TXE);
    logs.gps(k) = ~in_tun;

    %% ── 6-c. Gap & ACC ───────────────────────────────────
    [gap, v_tgt] = calc_gap(ego, lead, cutin, lead_on, cutin_on, cfg);
    logs.gap(k)  = gap;
    [a_cmd_raw, st]  = acc_ctrl(ego.v, v_tgt, gap, cfg);
    
    % Jerk Limiter (Rate limiter for smooth acceleration/braking)
    max_jerk = 10.0; % [m/s^3] limits Jerk to a realistic max value
    if (a_cmd_raw - prev_a_cmd) > max_jerk * cfg.dt
        a_cmd = prev_a_cmd + max_jerk * cfg.dt;
    elseif (a_cmd_raw - prev_a_cmd) < -max_jerk * cfg.dt
        a_cmd = prev_a_cmd - max_jerk * cfg.dt;
    else
        a_cmd = a_cmd_raw;
    end
    logs.st(k)   = st;

    %% ── 6-d. Jerk & TTC ──────────────────────────────────
    jerk       = (a_cmd - prev_a_cmd) / cfg.dt;
    prev_a_cmd = a_cmd;
    if ego.v > v_tgt && gap < 200
        ttc = gap / max(0.01, ego.v - v_tgt);
    else
        ttc = 99;
    end
    logs.ea(k) = a_cmd;  logs.ejerk(k) = jerk;  logs.ttc(k) = ttc;

    %% ── 6-e. Ego Dynamics ────────────────────────────────
    ego.v = max(0, ego.v + a_cmd * cfg.dt);
    ego.x = ego.x + ego.v * cos(ego.yaw) * cfg.dt;
    ego.y = ego.y + ego.v * sin(ego.yaw) * cfg.dt;

    %% ── 6-f. Early Fusion 8-State EKF ─────────────────────────────
    dyaw     = atan2(sin(ego.yaw - prev_yaw), cos(ego.yaw - prev_yaw));
    true_yr  = dyaw / cfg.dt;
    prev_yaw = ego.yaw;
    z        = make_sensors(ego, cfg, in_tun, true_yr);
    [xhat, Pcov] = ekf_step(xhat, Pcov, z, a_cmd, in_tun, cfg);

    %% ── 6-g. Logging ───────────────────────────────────────
    logs.ex(k)=ego.x;   logs.ey(k)=ego.y;   logs.ev(k)=ego.v;
    logs.lx(k)=lead.x;  logs.lv(k)=lead.v * lead_on;
    logs.cx(k)=cutin.x; logs.cy(k)=cutin.y;
    logs.kx(k)=xhat(1); logs.ky(k)=xhat(2);
    logs.kv(k)=xhat(4); logs.kb(k)=xhat(6);
    logs.px(k)=Pcov(1,1); logs.py(k)=Pcov(2,2);

    %% ── 6-h. Rendering ─────────────────────────────────────
    if mod(k-1, cfg.skip) == 0
        pe = sqrt((logs.kx - logs.ex).^2 + (logs.ky - logs.ey).^2);
        render_frame(ax3, axMap, axV, axG, axE, ht, k, t_sim, ...
            ego, lead, cutin, xhat, Pcov, a_cmd, st, gap, ttc, in_tun, logs, pe, cfg, bg, v_tgt);
        if cfg.record_video
            drawnow;
            frame = getframe(fig);
            % 첫 프레임에서 비디오 해상도를 고정 (MPEG-4는 짝수 해상도 요구)
            if ~exist('vid_size', 'var')
                vid_size = [size(frame.cdata, 1), size(frame.cdata, 2)];
                if mod(vid_size(1), 2) ~= 0, vid_size(1) = vid_size(1) - 1; end
                if mod(vid_size(2), 2) ~= 0, vid_size(2) = vid_size(2) - 1; end
            end
            
            % 현재 프레임의 해상도가 다를 경우 강제로 맞춰줌 (에러 방지)
            if size(frame.cdata, 1) ~= vid_size(1) || size(frame.cdata, 2) ~= vid_size(2)
                img = zeros(vid_size(1), vid_size(2), 3, 'uint8');
                r = min(size(frame.cdata, 1), vid_size(1));
                c = min(size(frame.cdata, 2), vid_size(2));
                img(1:r, 1:c, :) = frame.cdata(1:r, 1:c, :);
                frame.cdata = img;
            end
            writeVideo(vWriter, frame);
        else
            drawnow limitrate;
        end
    end
end

if cfg.record_video
    close(vWriter);
    fprintf('\nVideo saved successfully: %s\n', cfg.video_name);
end

%% ── 7. Final Analysis ─────────────────────────────────────────
pe = sqrt((logs.kx - logs.ex).^2 + (logs.ky - logs.ey).^2);
im = logs.ex >= cfg.TXS & logs.ex <= cfg.TXE;

fprintf('\n══════════════════════════════════════════════\n');
fprintf(' [Early Fusion 8-State EKF Validation Results]\n');
fprintf('──────────────────────────────────────────────\n');
fprintf(' Total RMSE : %6.3f m\n', sqrt(mean(pe.^2)));
fprintf(' GPS Area RMSE : %6.3f m\n', sqrt(mean(pe(~im).^2)));
if any(im)
    ie = find(im,1,'last');
    fprintf(' Tunnel RMSE: %6.3f m  (DR+lane constraint)\n', sqrt(mean(pe(im).^2)));
    fprintf(' Tunnel Exit Drift: %6.3f m\n', pe(ie));
end
fprintf('\n [ACC Performance Summary]\n');
fprintf(' %-42s %10s %10s %14s\n','Scenario','Avg Gap','Min Gap','Avg Speed');
sv = {cfg.t<=cfg.S1, cfg.t>cfg.S1&cfg.t<=cfg.S2, cfg.t>cfg.S2&cfg.t<=cfg.S3, cfg.t>cfg.S3};
for s = 1:4
    ix = sv{s};
    if any(ix)
        fprintf(' %-42s %9.1fm %9.1fm %12.1fkm/h\n', cfg.Snames{s}, ...
            mean(logs.gap(ix)), min(logs.gap(ix)), mean(logs.ev(ix))*3.6);
    end
end
fprintf('══════════════════════════════════════════════\n');

show_summary(logs, pe, im, cfg);

%% ==========================================================
%  LOCAL FUNCTIONS
%% ==========================================================

function v = veh_init(x,y,yaw,spd)
    v.x=x; v.y=y; v.yaw=yaw; v.v=spd;
end

function init_3d(ax)
    set(ax,'Color',[0.10 0.10 0.10],'XColor','w','YColor','w','ZColor','w',...
        'GridColor',[0.35 0.35 0.35],'GridAlpha',0.35);
    hold(ax,'on'); grid(ax,'on');
    daspect(ax, [1 1 1]); % Enforce actual physical aspect ratio (Prevents vehicle stretching)
    xlabel(ax,'X [m]','Color','w'); ylabel(ax,'Y [m]','Color','w'); zlabel(ax,'Z [m]','Color','w');
end

function init_map(ax)
    set(ax,'Color',[0.10 0.10 0.10],'XColor','w','YColor','w',...
        'GridColor',[0.35 0.35 0.35],'GridAlpha',0.35);
    hold(ax,'on'); grid(ax,'on');
    daspect(ax, [1 1 1]); % Bird's eye view also uses 1:1 ratio
    xlabel(ax,'X [m]','Color','w'); ylabel(ax,'Y [m]','Color','w');
end

function init_ax(ax, ylab, ttl)
    set(ax,'Color',[0.12 0.12 0.12],'XColor','w','YColor','w',...
        'GridColor',[0.4 0.4 0.4],'GridAlpha',0.4);
    hold(ax,'on'); grid(ax,'on');
    xlabel(ax,'Time [s]','Color','w'); ylabel(ax,ylab,'Color','w');
    title(ax,ttl,'Color','w','FontSize',10,'FontWeight','bold');
end

function [gap, v_tgt] = calc_gap(ego, lead, cutin, lead_on, cutin_on, cfg)
    tol = cfg.LW * 0.6;
    g1 = inf; g2 = inf; v1 = cfg.Vset; v2 = cfg.Vset;
    if lead_on  && lead.x  > ego.x && abs(lead.y  - ego.y) < tol
        g1 = max(1, lead.x  - ego.x - cfg.VL);  v1 = lead.v;
    end
    if cutin_on && cutin.x > ego.x && abs(cutin.y - ego.y) < tol
        g2 = max(1, cutin.x - ego.x - cfg.VL);  v2 = cutin.v;
    end
    if g1 <= g2, gap = g1; v_tgt = v1; else, gap = g2; v_tgt = v2; end
    if isinf(gap), gap = 300; v_tgt = cfg.Vset; end
end

function [a_cmd, state] = acc_ctrl(v_ego, v_tgt, gap, cfg)
    dsafe   = cfg.Thw * v_ego + cfg.Dmin;
    ddanger = cfg.Tdgr * v_ego + cfg.Dmin;
    if gap < ddanger
        a_cmd = cfg.Aemrg;  state = 3;
    elseif gap < dsafe
        a_cmd = cfg.Kd*(gap-dsafe) + cfg.Kv*(v_tgt-v_ego);
        a_cmd = max(cfg.Amin, min(0, a_cmd));  state = 2;
    elseif gap < dsafe * 1.5
        a_cmd = cfg.Kd*(gap-dsafe)*0.5 + cfg.Kv*(v_tgt-v_ego);
        a_cmd = max(cfg.Amin, min(cfg.Amax, a_cmd));  state = 1;
    else
        a_cmd = cfg.Kv * (cfg.Vset - v_ego);
        a_cmd = max(cfg.Amin, min(cfg.Amax, a_cmd));  state = 0;
    end
end

function z = make_sensors(ego, cfg, in_tun, true_yr)
    whl = max(0, ego.v + randn*0.15);
    yaw_imu = true_yr + randn*0.005;
    if in_tun
        z = [NaN; NaN; NaN; NaN; whl; yaw_imu];
    else
        z = [ego.x + randn*cfg.Gstd;
             ego.y + randn*cfg.Gstd;
             ego.yaw + randn*0.008;
             ego.v + randn*0.2;
             whl;
             yaw_imu];
    end
end

function [xn, Pn] = ekf_step(xhat, P, z, u_acc, in_tun, cfg)
    dt = cfg.dt;
    vp = max(0, xhat(4) + (u_acc - xhat(6)) * dt);
    yp = xhat(3) + xhat(5) * dt;
    xp = [xhat(1)+vp*cos(yp)*dt;
          xhat(2)+vp*sin(yp)*dt;
          yp; vp; xhat(5); xhat(6); xhat(7); xhat(8)];
    
    F = eye(8);
    F(1,3) = -vp*sin(yp)*dt;  F(1,4) = cos(yp)*dt;
    F(1,5) = -vp*sin(yp)*dt^2; F(1,6) = -cos(yp)*dt^2;
    F(2,3) =  vp*cos(yp)*dt;  F(2,4) = sin(yp)*dt;
    F(2,5) =  vp*cos(yp)*dt^2; F(2,6) = -sin(yp)*dt^2;
    F(3,5) =  dt;
    F(4,6) = -dt;

    Q = diag([cfg.Qk, cfg.Qk, cfg.Qk, cfg.Qv, cfg.Qw, cfg.Qb, cfg.Qb, cfg.Qb]);
    Pp = F*P*F' + Q;  Pp = (Pp+Pp')/2;

    H = [1 0 0 0 0 0 0 0;
         0 1 0 0 0 0 0 0;
         0 0 1 0 0 0 0 0;
         0 0 0 1 0 0 0 0;
         0 0 0 1 0 0 1 0;
         0 0 0 0 1 0 0 1];
         
    R = diag([cfg.Rgps, cfg.Rgps, 0.3, 0.5, cfg.Rwhl, 0.1]);
    
    if in_tun || isnan(z(1))
        R(1,1) = 1e9; R(2,2) = 1e9; R(3,3) = 1e9; R(4,4) = 1e9;
    end
    
    % NaN Handling for Innovation
    yr = z;
    if isnan(yr(1)), yr(1) = xp(1); end
    if isnan(yr(2)), yr(2) = xp(2); end
    if isnan(yr(3)), yr(3) = xp(3); end
    if isnan(yr(4)), yr(4) = xp(4); end
    
    yr = yr - H*xp;
    yr(3) = atan2(sin(yr(3)), cos(yr(3)));

    S   = H*Pp*H' + R;  S = (S+S')/2;
    K   = Pp*H' / S;
    xn  = xp + K*yr;
    IKH = eye(8) - K*H;
    Pn  = IKH*Pp*IKH' + K*R*K';  Pn = (Pn+Pn')/2;
    
    xn(4) = max(0, xn(4));
    xn(3) = atan2(sin(xn(3)), cos(xn(3)));
end

% ----------------------------------------------------------
function render_frame(ax3, axMap, axV, axG, axE, ht, k, t_sim, ...
        ego, lead, cutin, xhat, Pcov, a_cmd, st, gap, ttc, in_tun, logs, pe, cfg, bg, v_tgt)
    if ~ishghandle(ax3,'axes'), return; end
    
    % Full Screen Red Warning Effect
    if st == 3 || a_cmd < -2.0 || ttc < 8.0
        bg_r = 0.15 + 0.35*abs(sin(k*0.5));
        set(ax3.Parent, 'Color', [bg_r 0.02 0.02]);
        set(ax3, 'Color', [bg_r+0.1 0.05 0.05]);
        set(axMap, 'Color', [bg_r 0.02 0.02]);
    else
        set(ax3.Parent, 'Color', [0.08 0.08 0.08]);
        set(ax3, 'Color', [0.15 0.15 0.15]);
        set(axMap, 'Color', [0.08 0.08 0.08]);
    end
    
    idx  = 1:k;
    SLBL = {'CRUISE','FOLLOWING','BRAKING','EMERGENCY'};
    SCOL = {[0.2 0.8 1],[0.3 1 0.4],[1 0.7 0.2],[1 0.2 0.2]};

    x0 = max(0, ego.x-60);
    x1 = min(cfg.RL, ego.x+220);

    %% 3D Chase Cam
    cla(ax3);  view(ax3,-25,20); % Slightly lower angle
    set(ax3,'CameraPosition',[ego.x-35 ego.y-10 12],...
            'CameraTarget',[ego.x+60 ego.y 1],'CameraUpVector',[0 0 1]);
    set(ax3,'CameraViewAngle', 14); % Fix zoom-in (Remove empty space)

    patch(ax3,[x0 x1 x1 x0],[-cfg.RW -cfg.RW cfg.RW cfg.RW],[0 0 0 0],...
          [0.17 0.17 0.17],'EdgeColor','none');
    y_lanes = -cfg.LW*2 : cfg.LW : cfg.LW*2;
    for y_l = y_lanes
        for xd = floor(x0/9)*9 : 9 : x1
            if y_l == 0
                plot3(ax3,[xd min(xd+6.0,x1)],[y_l y_l],[0.05 0.05],'Color',[0.9 0.8 0.2],'LineWidth',2); % Centerline
            else
                plot3(ax3,[xd min(xd+4.5,x1)],[y_l y_l],[0.05 0.05],'w-','LineWidth',2); % Normal lane
            end
        end
    end
    plot3(ax3,[x0 x1],[cfg.RW cfg.RW],[0.1 0.1],'Color',[0.7 0.7 0.7],'LineWidth',2);
    plot3(ax3,[x0 x1],[-cfg.RW -cfg.RW],[0.1 0.1],'Color',[0.7 0.7 0.7],'LineWidth',2);

    if ego.x+220 > cfg.TXS && ego.x-60 < cfg.TXE
        draw_tunnel(ax3, cfg, x0, x1);
    end

    % Background Vehicles (3D) — Lightweight Rendering
    for i = 1:length(bg.x)
        if bg.x(i) > x0-10 && bg.x(i) < x1+10
            bv.x=bg.x(i); bv.y=bg.y(i); bv.yaw=0; bv.v=bg.v(i);
            draw_car_bg(ax3, bv, bg.cols{i}, cfg);
        end
    end
    % Main Vehicles (3D) — Full Detail
    draw_car(ax3, ego,  [0.15 0.55 1.00], cfg);
    if lead.x  > x0-10 && lead.x  < x1+10, draw_car(ax3, lead,  [1.00 0.25 0.25], cfg); end
    if cutin.x > x0-10 && cutin.x < x1+10, draw_car(ax3, cutin, [1.00 0.80 0.10], cfg); end
    plot3(ax3, xhat(1), xhat(2), cfg.VH+0.5, 'g+','MarkerSize',14,'LineWidth',2.5);
    
    % Radar Sensor FOV (Ego Vehicle)
    radar_len = min(120, gap);
    r_th = linspace(-pi/8, pi/8, 15);
    rx = ego.x + cfg.VL/2 + radar_len * cos(ego.yaw + r_th);
    ry = ego.y + radar_len * sin(ego.yaw + r_th);
    
    % Warning Color & Flashing effect for Danger State (st == 3 or Hard Brake or low TTC)
    if st == 3 || a_cmd < -2.0 || ttc < 8.0
        r_col = 'r';
        r_alpha = 0.35 + 0.15*abs(sin(k*0.5)); % Flashing
        text(ax3, ego.x + 10, ego.y, 4.5, '⚠️ COLLISION WARNING', 'Color', 'r', 'FontSize', 14, 'FontWeight', 'bold', 'BackgroundColor', [0 0 0 0.6], 'EdgeColor', 'r');
    else
        r_col = 'c';
        r_alpha = 0.15;
    end
    
    patch(ax3, [ego.x+cfg.VL/2, rx], [ego.y, ry], 0.2*ones(1,16), r_col, ...
          'FaceAlpha', r_alpha, 'EdgeColor', r_col, 'EdgeAlpha', r_alpha + 0.25);

    if in_tun
        dist_out = cfg.TXE - ego.x;
        text(ax3, ego.x+15, ego.y, cfg.TH+1.2,...
             sprintf('GPS OUTAGE  (%.0f m to exit)', dist_out),...
             'Color','r','FontSize',13,'FontWeight','bold');
    end
    title(ax3, sprintf('t = %.1fs  |  %s', t_sim, cfg.Snames{logs.scn(k)}),...
          'Color','w','FontSize',13,'FontWeight','bold');
    xlim(ax3,[x0 x1]); ylim(ax3,[-(cfg.RW+2) 2]); zlim(ax3,[0 8]);

    %% 2D Top View
    cla(axMap);
    patch(axMap,[x0 x1 x1 x0],[-cfg.RW -cfg.RW cfg.RW cfg.RW],[0.15 0.15 0.15],'EdgeColor','none');
    yline(axMap,0,'Color',[0.9 0.8 0.2],'LineWidth',1.5);
    for lane = 1:2
        yline(axMap,-lane*cfg.LW,'w--','LineWidth',1.0);
        yline(axMap,lane*cfg.LW,'w--','LineWidth',1.0);
    end

    tail = max(1, k-180);
    plot(axMap, logs.ex(tail:k), logs.ey(tail:k),'c-','LineWidth',1.5);
    plot(axMap, logs.kx(tail:k), logs.ky(tail:k),'g--','LineWidth',1.5);

    % Background Vehicles (2D)
    for i = 1:length(bg.x)
        if bg.x(i) > x0 && bg.x(i) < x1
            bv.x=bg.x(i); bv.y=bg.y(i); bv.yaw=0;
            draw_car_2d(axMap, bv, bg.cols{i}, cfg);
        end
    end
    draw_car_2d(axMap, ego,  [0.15 0.55 1.00], cfg);
    if lead.x  > x0 && lead.x  < x1, draw_car_2d(axMap, lead,  [1.00 0.25 0.25], cfg); end
    if cutin.x > x0 && cutin.x < x1, draw_car_2d(axMap, cutin, [1.00 0.80 0.10], cfg); end

    [V,D] = eig(Pcov(1:2,1:2));
    th = linspace(0,2*pi,40);
    el = V * [3*sqrt(max(0,D(1,1)))*cos(th); 3*sqrt(max(0,D(2,2)))*sin(th)];
    plot(axMap, xhat(1)+el(1,:), xhat(2)+el(2,:),'r-','LineWidth',1.2);
    
    % 2D Radar FOV
    patch(axMap, [ego.x+cfg.VL/2, rx], [ego.y, ry], r_col, 'FaceAlpha', r_alpha, 'EdgeColor', r_col);
    if st == 3 || a_cmd < -2.0 || ttc < 8.0
        text(axMap, ego.x - 5, ego.y + cfg.LW*1.8, '⚠️ BRAKE!', 'Color', 'r', 'FontSize', 12, 'FontWeight', 'bold', 'BackgroundColor', [0 0 0 0.6], 'EdgeColor', 'r');
    end

    if in_tun
        txs = max(x0,cfg.TXS);  txe = min(x1,cfg.TXE);
        if txe > txs
            patch(axMap,[txs txe txe txs],[-cfg.RW-2 -cfg.RW-2 2 2],...
                  [0 0 0],'FaceAlpha',0.45,'EdgeColor','none');
        end
    end
    % Zoom around vehicle for 2D map (Avoids invisibility due to 1:1 ratio)
    mx0 = ego.x - 30; mx1 = ego.x + 120;
    xlim(axMap,[mx0 mx1]); ylim(axMap,[-(cfg.RW+2) 2]);
    title(axMap,"Bird's Eye View & EKF Cov (\pm3\sigma)",'Color','w','FontSize',10);

    %% Speed
    cla(axV); scn_band(axV, cfg, cfg.T, 120);
    plot(axV, cfg.t(idx), logs.ev(idx)*3.6,'c-','LineWidth',2);
    lv = logs.lv; lv(lv<=0)=NaN;
    plot(axV, cfg.t(idx), lv(idx)*3.6,'r-','LineWidth',1.5);
    yline(axV, cfg.Vset*3.6,'w--');
    xline(axV, t_sim,'y-','LineWidth',1.5);
    xlim(axV,[0 cfg.T]); ylim(axV,[0 120]);
    legend(axV,{'Ego','Lead','V_{set}'},'TextColor','w','Location','southwest','Color','none');

    %% Inter-vehicle Gap
    cla(axG); scn_band(axG, cfg, cfg.T, 160);
    plot(axG, cfg.t(idx), logs.gap(idx),'c-','LineWidth',2);
    plot(axG, cfg.t(idx), cfg.Thw*logs.ev(idx)+cfg.Dmin,'r--','LineWidth',1.5);
    xline(axG, t_sim,'y-','LineWidth',1.5);
    xlim(axG,[0 cfg.T]); ylim(axG,[0 160]);
    legend(axG,{'Gap','Safe Gap'},'TextColor','w','Location','southwest','Color','none');

    %% EKF Error
    cla(axE);
    ymax_e = max(8, max(pe(idx))*1.3);
    scn_band(axE, cfg, cfg.T, ymax_e);
    area(axE, cfg.t(idx), pe(idx),'FaceColor',[0.25 0.75 0.45],'FaceAlpha',0.6,'EdgeColor','none');
    sig3 = 3*sqrt(max(0, logs.px(idx)+logs.py(idx)));
    plot(axE, cfg.t(idx), sig3,'m--','LineWidth',1.5);
    tun_pe = pe .* (logs.ex>=cfg.TXS & logs.ex<=cfg.TXE);
    if any(tun_pe(idx)>0)
        area(axE, cfg.t(idx), tun_pe(idx),'FaceColor',[1 0.2 0.2],'FaceAlpha',0.7,'EdgeColor','none');
    end
    xline(axE, t_sim,'y-','LineWidth',1.5);
    xlim(axE,[0 cfg.T]); ylim(axE,[0 ymax_e]);
    legend(axE,{'Error','3\sigma','Tunnel (DR)'},'TextColor','w','Location','northwest','Color','none');

    %% HUD & Additional Info Dashboard
    if ttc < 10, t_str=sprintf('\\color{red}%.1fs\\color{white}',ttc);
    else,        t_str=sprintf('%.0fs',ttc); end
    gps_str=''; if in_tun, gps_str=' \\color{red}[GPS OUTAGE]\\color{white}'; end

    str = sprintf([' TIME: %5.1fs   |   MODE: \\color[rgb]{%f,%f,%f}%-10s\\color{white}%s\n'...
                   ' EGO: %5.1f km/h  |  ACCEL: %+5.2f m/s^2  |  TTC: %s\n'...
                   ' EKF: Err %5.2f m  |  sx=%.2fm  sy=%.2fm  |  Bias=%+.4f m/s^2'],...
        t_sim, SCOL{st+1}(1),SCOL{st+1}(2),SCOL{st+1}(3), SLBL{st+1}, gps_str,...
        ego.v*3.6, a_cmd, t_str, pe(k), sqrt(Pcov(1,1)), sqrt(Pcov(2,2)), xhat(6));
    set(ht,'String',str);
    
    % Additional Radar info on 2D map top space
    radar_str = sprintf('▶ RADAR TRACKING\n   Target Dist: %.1f m\n   Target Spd: %.1f km/h\n   Ego Spd: %.1f km/h', ...
                        gap, v_tgt*3.6, ego.v*3.6);
    text(axMap, mx0 + 5, cfg.RW*2.5, radar_str, 'Color', 'c', 'FontSize', 11, 'FontName', 'Courier New', 'FontWeight', 'bold', 'BackgroundColor', [0 0 0 0.6]);
end

% ----------------------------------------------------------
function draw_tunnel(ax, cfg, x0, x1)
    xs=cfg.TXS; xe=cfg.TXE; H=cfg.TH; W=cfg.RW;
    
    % Side translucent glass walls
    patch(ax,[xs xe xe xs],[W W W W],[0 0 H H],   'c','EdgeColor','none','FaceAlpha',0.05);
    patch(ax,[xs xe xe xs],[-W -W -W -W],[0 0 H H],'c','EdgeColor','none','FaceAlpha',0.05);
    
    % Arch wireframe and lighting (25m intervals)
    th = linspace(0, pi, 25);
    y_arch = W * cos(th);
    z_arch = H * sin(th);
    
    % Align arches to 25m grid to prevent sliding visual artifact
    start_arch = max(xs, ceil(x0/25)*25);
    end_arch   = min(xe, floor(x1/25)*25);
    for x_arch = start_arch:25:end_arch
        plot3(ax, x_arch*ones(1,25), y_arch, z_arch, 'Color', [0.5 0.5 0.5], 'LineWidth', 2);
        % Ceiling center yellow light
        plot3(ax, x_arch, 0, H, 'y.', 'MarkerSize', 15);
    end
    
    % Entrance pillars
    plot3(ax,[xs xs],[-W W],[H H],'Color',[0.8 0.8 0.8],'LineWidth',3);
    plot3(ax,[xe xe],[-W W],[H H],'Color',[0.8 0.8 0.8],'LineWidth',3);
    
    % TUNNEL IN / OUT Signboards
    text(ax,xs-10, 0, H+1.5, 'TUNNEL IN',  'Color','y','FontWeight','bold','FontSize',11,'HorizontalAlignment','center');
    text(ax,xe+10, 0, H+1.5, 'TUNNEL OUT', 'Color','y','FontWeight','bold','FontSize',11,'HorizontalAlignment','center');
end

% ── Full Detail Sedan (ego / lead / cutin) ──────────────────────
function draw_car(ax, veh_s, col, cfg)
    x0=veh_s.x; y0=veh_s.y; yaw=veh_s.yaw;
    L=cfg.VL/2; W=cfg.VW/2; H=cfg.VH;
    lh = H*0.50;        % Lower body height
    wR = H*0.215;       % Wheel radius
    wT = W*0.26;        % Wheel thickness (half)
    wCol = [0.06 0.10 0.20];   % Window color
    ec   = [0 0 0];

    R3 = [cos(yaw) -sin(yaw) 0; sin(yaw) cos(yaw) 0; 0 0 1];
    function v = T(p), v = (R3*p')' + [x0 y0 0]; end

    % ── Lower body ──────────────────────────────────────────
    lb = T([-L -W 0; L -W 0; L W 0; -L W 0;
            -L -W lh; L -W lh; L W lh; -L W lh]);
    f6 = [1 2 3 4; 5 6 7 8; 1 2 6 5; 4 3 7 8; 1 4 8 5; 2 3 7 6];
    c6 = {col*0.20, col*0.90, col, col, col, col};
    for fi=1:6
        patch(ax,'Vertices',lb,'Faces',f6(fi,:),'FaceColor',c6{fi},...
              'EdgeColor',ec,'FaceAlpha',1,'LineWidth',0.25);
    end

    % ── Hood (Front slope) ──────────────────────────────────
    hbx = -L*0.28;
    ph = T([-L -W lh*0.62; hbx -W lh; hbx W lh; -L W lh*0.62]);
    patch(ax,ph(:,1),ph(:,2),ph(:,3),col*0.94,'EdgeColor',ec,'FaceAlpha',1,'LineWidth',0.25);

    % ── Trunk (Rear slope) ────────────────────────────────
    tbx = L*0.30;
    pt = T([tbx -W lh; L -W lh*0.65; L W lh*0.65; tbx W lh]);
    patch(ax,pt(:,1),pt(:,2),pt(:,3),col*0.94,'EdgeColor',ec,'FaceAlpha',1,'LineWidth',0.25);

    % ── Cabin ──────────────────────────────────────────────
    cx1=-L*0.28; cx2=L*0.30; cy=W*0.82;
    ctx1=cx1+L*0.30; ctx2=cx2-L*0.16; cty=cy*0.88;
    cab = T([cx1 -cy lh; cx2 -cy lh; cx2 cy lh; cx1 cy lh;
             ctx1 -cty H; ctx2 -cty H; ctx2 cty H; ctx1 cty H]);
    patch(ax,'Vertices',cab,'Faces',[5 6 7 8],'FaceColor',col*0.55,...
          'EdgeColor',ec,'FaceAlpha',1,'LineWidth',0.25);            % Roof
    patch(ax,'Vertices',cab,'Faces',[1 2 6 5],'FaceColor',wCol,...
          'EdgeColor',[0.20 0.30 0.50],'FaceAlpha',0.78,'LineWidth',0.25); % Right window
    patch(ax,'Vertices',cab,'Faces',[4 3 7 8],'FaceColor',wCol,...
          'EdgeColor',[0.20 0.30 0.50],'FaceAlpha',0.78,'LineWidth',0.25); % Left window
    patch(ax,'Vertices',cab,'Faces',[1 4 8 5],'FaceColor',wCol,...
          'EdgeColor',[0.20 0.30 0.50],'FaceAlpha',0.72,'LineWidth',0.25); % Front windshield
    patch(ax,'Vertices',cab,'Faces',[2 3 7 6],'FaceColor',wCol,...
          'EdgeColor',[0.20 0.30 0.50],'FaceAlpha',0.72,'LineWidth',0.25); % Rear windshield

    % ── Headlights ────────────────────────────────────────
    for sg=[-1 1]
        phl=T([-L sg*(W*0.44) lh*0.33; -L sg*(W*0.80) lh*0.33;
               -L sg*(W*0.80) lh*0.78; -L sg*(W*0.44) lh*0.78]);
        patch(ax,phl(:,1),phl(:,2),phl(:,3),[1.0 0.96 0.70],'EdgeColor','none','FaceAlpha',1);
    end

    % ── Taillights ────────────────────────────────────────
    for sg=[-1 1]
        ptl=T([L sg*(W*0.44) lh*0.33; L sg*(W*0.80) lh*0.33;
               L sg*(W*0.80) lh*0.78; L sg*(W*0.44) lh*0.78]);
        patch(ax,ptl(:,1),ptl(:,2),ptl(:,3),[1.0 0.07 0.07],'EdgeColor','none','FaceAlpha',1);
    end

    % ── Wheels (Circular disk + Hubcap) ──────────────────────
    nw=14; thw=linspace(0,2*pi,nw+1); thw=thw(1:nw);
    xwc=wR*sin(thw)'; zwc=wR*(1-cos(thw))';
    axle_x = [-L*0.62, L*0.58];
    for fx=axle_x
        for sg=[-1 1]
            wy = sg*(W+wT);
            % Outer tire (Thick black disk)
            pw=T([xwc+fx, repmat(wy+wT,nw,1), zwc]);
            patch(ax,pw(:,1),pw(:,2),pw(:,3),[0.10 0.10 0.10],...
                  'EdgeColor',[0.28 0.28 0.28],'FaceAlpha',1,'LineWidth',0.3);
            % Inner tire
            piw=T([xwc+fx, repmat(wy-wT,nw,1), zwc]);
            patch(ax,piw(:,1),piw(:,2),piw(:,3),[0.10 0.10 0.10],...
                  'EdgeColor','none','FaceAlpha',1);
            % Tire side (Outer ring stripes)
            for ii=1:nw
                jj=mod(ii,nw)+1;
                brl=T([xwc(ii)+fx wy+wT zwc(ii); xwc(jj)+fx wy+wT zwc(jj);
                       xwc(jj)+fx wy-wT zwc(jj); xwc(ii)+fx wy-wT zwc(ii)]);
                patch(ax,brl(:,1),brl(:,2),brl(:,3),[0.14 0.14 0.14],'EdgeColor','none','FaceAlpha',1);
            end
            % Hubcap (Bright circle)
            hr=wR*0.42;
            phub=T([hr*sin(thw)'+fx, repmat(wy+wT+0.005,nw,1), (wR-hr*cos(thw))']);
            patch(ax,phub(:,1),phub(:,2),phub(:,3),[0.58 0.60 0.68],'EdgeColor','none','FaceAlpha',1);
        end
    end
end

% ── Lightweight background vehicle (Cabin bump only) ─────────────────────────
function draw_car_bg(ax, veh_s, col, cfg)
    x0=veh_s.x; y0=veh_s.y; yaw=veh_s.yaw;
    L=cfg.VL/2; W=cfg.VW/2; H=cfg.VH;
    lh=H*0.50; ec=[0 0 0];
    R3=[cos(yaw) -sin(yaw) 0; sin(yaw) cos(yaw) 0; 0 0 1];
    function v=T(p), v=(R3*p')'+[x0 y0 0]; end

    % Lower body
    lb=T([-L -W 0; L -W 0; L W 0; -L W 0;
          -L -W lh; L -W lh; L W lh; -L W lh]);
    f6=[1 2 3 4; 5 6 7 8; 1 2 6 5; 4 3 7 8; 1 4 8 5; 2 3 7 6];
    c6={col*0.20, col*0.90, col, col, col, col};
    for fi=1:6
        patch(ax,'Vertices',lb,'Faces',f6(fi,:),'FaceColor',c6{fi},...
              'EdgeColor',ec,'FaceAlpha',1,'LineWidth',0.20);
    end

    % Hood slope
    ph=T([-L -W lh*0.65; -L*0.28 -W lh; -L*0.28 W lh; -L W lh*0.65]);
    patch(ax,ph(:,1),ph(:,2),ph(:,3),col*0.93,'EdgeColor',ec,'FaceAlpha',1,'LineWidth',0.20);

    % Cabin (Simplified: Roof+Sides only)
    cx1=-L*0.28; cx2=L*0.30; cy=W*0.82;
    ctx1=cx1+L*0.28; ctx2=cx2-L*0.14; cty=cy*0.88;
    cab=T([cx1 -cy lh; cx2 -cy lh; cx2 cy lh; cx1 cy lh;
           ctx1 -cty H; ctx2 -cty H; ctx2 cty H; ctx1 cty H]);
    patch(ax,'Vertices',cab,'Faces',[5 6 7 8],'FaceColor',col*0.55,...
          'EdgeColor',ec,'FaceAlpha',1,'LineWidth',0.20);
    patch(ax,'Vertices',cab,'Faces',[1 2 6 5],'FaceColor',[0.08 0.12 0.22],...
          'EdgeColor',[0.2 0.3 0.5],'FaceAlpha',0.80,'LineWidth',0.20);
    patch(ax,'Vertices',cab,'Faces',[4 3 7 8],'FaceColor',[0.08 0.12 0.22],...
          'EdgeColor',[0.2 0.3 0.5],'FaceAlpha',0.80,'LineWidth',0.20);

    % Simplified wheel (Outer disk only)
    nw=10; thw=linspace(0,2*pi,nw+1); thw=thw(1:nw);
    xwc=H*0.215*sin(thw)'; zwc=H*0.215*(1-cos(thw))';
    wT=W*0.22;
    for fx=[-L*0.62, L*0.58]
        for sg=[-1 1]
            pw=T([xwc+fx, repmat(sg*(W+wT),nw,1), zwc]);
            patch(ax,pw(:,1),pw(:,2),pw(:,3),[0.10 0.10 0.10],...
                  'EdgeColor',[0.28 0.28 0.28],'FaceAlpha',1,'LineWidth',0.3);
        end
    end
end

% ── 2D Top View Vehicle ─────────────────────────────────────────
function draw_car_2d(ax, veh_s, col, cfg)
    x0=veh_s.x; y0=veh_s.y; yaw=veh_s.yaw;
    L=cfg.VL/2; W=cfg.VW/2;
    R2=[cos(yaw) -sin(yaw); sin(yaw) cos(yaw)];
    function v=T2(p), v=(R2*p')'+[x0 y0]; end

    % Body outline
    body=T2([-L -W; L -W; L W; -L W]);
    patch(ax,body(:,1),body(:,2),col,'EdgeColor','w','LineWidth',0.8,'FaceAlpha',1);

    % Cabin (Dark interior)
    cab2=T2([-L*0.28 -W*0.80; L*0.30 -W*0.80; L*0.30 W*0.80; -L*0.28 W*0.80]);
    patch(ax,cab2(:,1),cab2(:,2),col*0.45,'EdgeColor','none','FaceAlpha',0.9);

    % Front bumper line (Direction indicator)
    front=T2([L-0.18 -W; L -W; L W; L-0.18 W]);
    patch(ax,front(:,1),front(:,2),[1 1 1],'EdgeColor','none','FaceAlpha',0.75);
end

function scn_band(ax, cfg, T, ymax)
    cols   = {[0.2 0.5 1],[1 0.55 0.1],[1 0.85 0.1],[0.55 0.55 0.55]};
    bounds = [0 cfg.S1; cfg.S1 cfg.S2; cfg.S2 cfg.S3; cfg.S3 T];
    for s = 1:4
        patch(ax,[bounds(s,1) bounds(s,2) bounds(s,2) bounds(s,1)],...
              [0 0 ymax ymax], cols{s},'FaceAlpha',0.10,'EdgeColor','none');
    end
end

function scn_band_sym(ax, cfg, T, ymax)
    cols   = {[0.2 0.5 1],[1 0.55 0.1],[1 0.85 0.1],[0.55 0.55 0.55]};
    bounds = [0 cfg.S1; cfg.S1 cfg.S2; cfg.S2 cfg.S3; cfg.S3 T];
    for s = 1:4
        patch(ax,[bounds(s,1) bounds(s,2) bounds(s,2) bounds(s,1)],...
              [-ymax -ymax ymax ymax], cols{s},'FaceAlpha',0.08,'EdgeColor','none');
    end
    ylim(ax,[-ymax ymax]);
end

% ----------------------------------------------------------
function show_summary(logs, pe, im, cfg)
    figure('Name','Task6 Early Fusion Summary','Position',[80 80 1400 900],'Color','w');

    % 1. Speed Profile
    ax1=subplot(2,3,1); hold on; grid on; box on;
    scn_band(ax1, cfg, cfg.T, 115);
    plot(cfg.t, logs.ev*3.6,'b-','LineWidth',2,'DisplayName','$v_\mathrm{ego}$');
    lv=logs.lv; lv(lv<=0)=NaN;
    plot(cfg.t, lv*3.6,'r-','LineWidth',1.5,'DisplayName','$v_\mathrm{lead}$');
    plot(cfg.t, logs.kv*3.6,'g--','LineWidth',1.5,'DisplayName','$\hat{v}_\mathrm{EKF}$');
    yline(cfg.Vset*3.6,'k:','LineWidth',1,'HandleVisibility','off');
    ylabel('Speed [km/h]','Interpreter','latex');
    xlabel('Time [s]','Interpreter','latex');
    title('Speed Profile','Interpreter','latex');
    legend('Interpreter','latex','Location','best');
    set(ax1,'TickLabelInterpreter','latex','FontSize',10);

    % 2. Inter-vehicle Gap
    ax2=subplot(2,3,2); hold on; grid on; box on;
    scn_band(ax2, cfg, cfg.T, 180);
    plot(cfg.t, logs.gap,'k-','LineWidth',2,'DisplayName','Gap');
    plot(cfg.t, cfg.Thw*logs.ev+cfg.Dmin,'r--','LineWidth',1.5,'DisplayName','Safe Gap');
    ylabel('Distance [m]','Interpreter','latex');
    xlabel('Time [s]','Interpreter','latex');
    title('Inter-vehicle Gap','Interpreter','latex');
    legend('Interpreter','latex','Location','best');
    set(ax2,'TickLabelInterpreter','latex','FontSize',10);

    % 3. Acceleration & Jerk
    ax3=subplot(2,3,3); hold on; grid on; box on;
    scn_band_sym(ax3, cfg, cfg.T, 5);
    plot(cfg.t, logs.ea,'b-','LineWidth',1.5,'DisplayName','Accel');
    plot(cfg.t, logs.ejerk*0.1,'r-','LineWidth',1,'DisplayName','Jerk/10');
    yline(0,'k-','LineWidth',0.5,'HandleVisibility','off');
    ylabel('[$\mathrm{m/s}^2$]','Interpreter','latex');
    xlabel('Time [s]','Interpreter','latex');
    title('Acceleration \& Jerk','Interpreter','latex');
    legend('Interpreter','latex','Location','best');
    set(ax3,'TickLabelInterpreter','latex','FontSize',10);

    % 4. EKF Position Error
    ax4=subplot(2,3,4); hold on; grid on; box on;
    ymx=max(pe)*1.3;
    scn_band(ax4, cfg, cfg.T, ymx);
    area(cfg.t, pe,'FaceColor',[0.2 0.7 0.3],'FaceAlpha',0.5,'EdgeColor','none','DisplayName','Total Error');
    tun=pe; tun(~im)=NaN;
    plot(cfg.t, tun,'r-','LineWidth',2,'DisplayName','Tunnel (DR)');
    plot(cfg.t, 3*sqrt(logs.px+logs.py),'m--','LineWidth',1.5,'DisplayName','$3\sigma$');
    ylabel('Position Error [m]','Interpreter','latex');
    xlabel('Time [s]','Interpreter','latex');
    title('EKF Position Error','Interpreter','latex');
    legend('Interpreter','latex','Location','best');
    set(ax4,'TickLabelInterpreter','latex','FontSize',10);

    % 5. EKF Covariance σ_x / σ_y
    ax5=subplot(2,3,5); hold on; grid on; box on;
    ymx5=max(sqrt(logs.px+logs.py))*1.3;
    scn_band(ax5, cfg, cfg.T, ymx5);
    plot(cfg.t, sqrt(logs.px),'b-','LineWidth',1.5,'DisplayName','$\sigma_x$');
    plot(cfg.t, sqrt(logs.py),'r-','LineWidth',1.5,'DisplayName','$\sigma_y$');
    ylabel('Std Dev [m]','Interpreter','latex');
    xlabel('Time [s]','Interpreter','latex');
    title('EKF Position Uncertainty','Interpreter','latex');
    legend('Interpreter','latex','Location','best');
    set(ax5,'TickLabelInterpreter','latex','FontSize',10);

    % 6. IMU Bias Estimation
    ax6=subplot(2,3,6); hold on; grid on; box on;
    ymx6=max(abs(logs.kb))*1.5+0.002;
    scn_band_sym(ax6, cfg, cfg.T, ymx6);
    plot(cfg.t, logs.kb,'b-','LineWidth',1.5);
    yline(0,'k--','LineWidth',0.5);
    ylabel('Bias [$\mathrm{m/s}^2$]','Interpreter','latex');
    xlabel('Time [s]','Interpreter','latex');
    title('IMU Accel Bias Estimate','Interpreter','latex');
    set(ax6,'TickLabelInterpreter','latex','FontSize',10);

    sgtitle('\textbf{Task 5 - Late Fusion ACC Evaluation (v2)}',...
        'Interpreter','latex','FontSize',16);
end