%% =========================================================
%  Task1_main.m
%  Part 2 - Task 1: Speed Data Selection and Comparison
%  Data Load and Preprocessing
%  =========================================================
% clear; clc; close all; % (clear is commented out to retain variables in run_all.m)

%% ── 1. Load Data ────────────────────────────────────────
fprintf('=== Loading data ... ===\n');
data = load('testset1.mat');

%% ── 2. Extract Core Variables ────────────────────────────────────
% Time (100 Hz, Δt = 0.01 s)
t       = data.Time(:);           % [s]
dt      = mean(diff(t));          % ≈ 0.01 s
fs      = 1 / dt;                 % ≈ 100 Hz

% IMU Forward Acceleration
accel   = data.AccelForward(:);   % [m/s²]

% GPS Speed (Reference ①)
spd2d   = data.Speed2D(:);        % [m/s]

% --- [Modified] Remove Bias (Referencing teammate's code) ---
% Calculate bias with early data clearly in a stopped state (first 10s, 1000 samples)
head_n = min(1000, length(accel));
accel_bias = mean(accel(1:head_n));
accel = accel - accel_bias;

spd2d_bias = mean(spd2d(1:head_n));
spd2d = max(0, spd2d - spd2d_bias);
% ---------------------------------------------

% 4 Wheel Speeds (Unit conversion needed: km/h → m/s)
whl_fl  = data.WHL_SPD_FL(:) / 3.6;   % [m/s]
whl_fr  = data.WHL_SPD_FR(:) / 3.6;
whl_rl  = data.WHL_SPD_RL(:) / 3.6;
whl_rr  = data.WHL_SPD_RR(:) / 3.6;

% Yaw Rate (Also utilized in Task 2)
yaw_imu = data.AngRateZ(:);       % [deg/s]  IMU
yaw_sen = data.YAW_RATE(:);       % [deg/s]  Vehicle Sensor

%% ── 3. Unify Index Length ──────────────────────────────────
% Time/IMU/Speed2D: 243766 samples
% WHL_SPD:          243771 samples  → Trim front part
N = length(t);   % Reference length (243766)

whl_fl = whl_fl(1:N);
whl_fr = whl_fr(1:N);
whl_rl = whl_rl(1:N);
whl_rr = whl_rr(1:N);
yaw_imu = yaw_imu(1:N);   % [Modified] Align to reference length as it is used in Task2
yaw_sen = yaw_sen(1:N);

% Average wheel speed (Reference ②)
whl_avg = (whl_fl + whl_fr + whl_rl + whl_rr) / 4;

%% ── 4. Set Initial Speed (Integration Reference Point) ─────────────────────
v0 = whl_avg(1);   % Initial speed = average of first wheel speeds [m/s]

%% ── 5. Print Basic Statistics ────────────────────────────────────
fprintf('\n=== Basic Data Information ===\n');
fprintf('Sample count : %d\n', N);
fprintf('Sampling freq: %.0f Hz (dt = %.4f s)\n', fs, dt);
fprintf('Total driv. time: %.1f sec (%.1f min)\n', t(end), t(end)/60);
fprintf('\n--- Speed Statistics [m/s] ---\n');
fprintf('Speed2D  : %.3f ~ %.3f (Mean %.3f)\n', min(spd2d), max(spd2d), mean(spd2d));
fprintf('WHL avg  : %.3f ~ %.3f (Mean %.3f)\n', min(whl_avg), max(whl_avg), mean(whl_avg));
fprintf('AccelFwd : %.3f ~ %.3f [m/s²]\n', min(accel), max(accel));

%% ── 6. Save Workspace Variables (To be used in other scripts) ──────
fprintf('\nData load complete. Please run Task2_yaw_diff_final.m.\n');

% The variables below remain in the workspace and are shared across Task1_*.m:
%   t, dt, N, v0, accel, spd2d,
%   whl_fl, whl_fr, whl_rl, whl_rr, whl_avg,
%   yaw_imu, yaw_sen