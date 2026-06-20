%% Task2_PathPrediction_BestVsWorst.m
% Path Prediction Comparison: Best Combination vs Worst Combination

fprintf('\n=========================================================\n');
fprintf(' Path Prediction Analysis: Best vs Worst Combination\n');
fprintf('=========================================================\n\n');

% Check required variables
required = {'t','dt','N','accel','data','v_best','yaw_best'};
for i = 1:length(required)
    if ~exist(required{i},'var')
        error('Missing required variable ''%s''. Please run Task_run_all.m first.', required{i});
    end
end

% 1. Ground Truth GPS (for reference)
lat = data.PosLat(:);
lon = data.PosLon(:);
v0_idx = find(lat > 0 & data.Speed2D(:) > 1.0, 1, 'first');
if isempty(v0_idx), v0_idx = 1; end

lat0 = lat(v0_idx);
lon0 = lon(v0_idx);
Re = 6371000;
gps_x = Re * cos(lat0*pi/180) .* (lon - lon0) * (pi/180);
gps_y = Re * (lat - lat0) * (pi/180);

%% 1. Data Definition
fprintf('[1/3] Defining Best and Worst combinations...\n');

% [Best Combination] 
% Speed: Optmized v_best
% Yaw Rate: Optimized yaw_best
v_b = v_best(:);
w_b = -yaw_best(:) * (pi/180); % Convert deg/s to rad/s (ENU)

% [Worst Combination]
% Worst Speed: Raw Integration of IMU acceleration (Drift accumulates heavily)
v_w = zeros(N,1);
v_w(v0_idx) = v_b(v0_idx);
for k = v0_idx+1:N
    v_w(k) = v_w(k-1) + accel(k-1) * dt;
end

% Worst Yaw Rate: Numerical differentiation of AngleHeading (Amplifies noise)
w_w = zeros(N,1);
heading_rad = -data.AngleHeading(:) * (pi/180);
for k = v0_idx+1:N
    w_w(k) = (heading_rad(k) - heading_rad(k-1)) / dt;
    % Fix heading wrapping
    if w_w(k) > pi/dt, w_w(k) = w_w(k) - 2*pi/dt; end
    if w_w(k) < -pi/dt, w_w(k) = w_w(k) + 2*pi/dt; end
end

%% 2. Path Prediction (CTRV Model)
fprintf('[2/3] Calculating Path Prediction...\n');
X_best = zeros(N,1); Y_best = zeros(N,1); Yaw_best = zeros(N,1);
X_worst = zeros(N,1); Y_worst = zeros(N,1); Yaw_worst = zeros(N,1);

% Initialization
X_best(v0_idx) = gps_x(v0_idx); 
Y_best(v0_idx) = gps_y(v0_idx);
Yaw_best(v0_idx) = pi/2 - deg2rad(data.AngleHeading(v0_idx));

X_worst(v0_idx) = gps_x(v0_idx); 
Y_worst(v0_idx) = gps_y(v0_idx);
Yaw_worst(v0_idx) = Yaw_best(v0_idx);

for k = v0_idx+1:N
    % Best Path (CTRV)
    Yaw_best(k) = Yaw_best(k-1) + w_b(k-1) * dt;
    X_best(k)   = X_best(k-1)   + v_b(k-1) * cos(Yaw_best(k)) * dt;
    Y_best(k)   = Y_best(k-1)   + v_b(k-1) * sin(Yaw_best(k)) * dt;
    
    % Worst Path (CTRV)
    Yaw_worst(k) = Yaw_worst(k-1) + w_w(k-1) * dt;
    X_worst(k)   = X_worst(k-1)   + v_w(k-1) * cos(Yaw_worst(k)) * dt;
    Y_worst(k)   = Y_worst(k-1)   + v_w(k-1) * sin(Yaw_worst(k)) * dt;
end

%% 3. Visualization
fprintf('[3/3] Generating Comparison Plot...\n');
figure('Name', 'Path Prediction: Best vs Worst', 'Position', [150, 150, 1200, 600]);

subplot(1,2,1);
hold on;
plot(gps_x, gps_y, '.', 'Color', [0.7 0.7 0.7], 'MarkerSize', 3, 'DisplayName', 'GPS Truth');
plot(X_best, Y_best, 'b-', 'LineWidth', 2, 'DisplayName', 'Best (v_{best} + yaw_{best})');
plot(X_worst, Y_worst, 'r--', 'LineWidth', 1.5, 'DisplayName', 'Worst (IMU Int. + Heading Diff)');
hold off;
xlabel('Local X [m]'); ylabel('Local Y [m]');
title('Path Prediction: Full Trajectory');
legend('Location', 'best');
axis equal; grid on;
% Limit axes to the Best trajectory bounds to prevent the exploding Worst path or GPS outliers from ruining the scale
valid_x = X_best;
valid_y = Y_best;
buf = 300;
xlim([min(valid_x)-buf, max(valid_x)+buf]);
ylim([min(valid_y)-buf, max(valid_y)+buf]);

subplot(1,2,2);
hold on;
plot(gps_x, gps_y, '.', 'Color', [0.7 0.7 0.7], 'MarkerSize', 3, 'DisplayName', 'GPS Truth');
plot(X_best, Y_best, 'b-', 'LineWidth', 2, 'DisplayName', 'Best (v_{best} + yaw_{best})');
plot(X_worst, Y_worst, 'r--', 'LineWidth', 1.5, 'DisplayName', 'Worst (IMU Int. + Heading Diff)');
hold off;
xlabel('Local X [m]'); ylabel('Local Y [m]');
title('Zoom-in: End of the Trajectory');
% Focus on the end part of the BEST trajectory (where drift is clear)
idxZ = N-min(1000, N):N;
xlim([min(X_best(idxZ))-50, max(X_best(idxZ))+50]);
ylim([min(Y_best(idxZ))-50, max(Y_best(idxZ))+50]);
legend('Location', 'best');
grid on;

fprintf('\n[Complete] Script executed successfully.\n');
