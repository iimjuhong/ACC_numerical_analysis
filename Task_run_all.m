%% =========================================================
%  Task_run_all.m  (V9)
%  Full automatic execution script from start to finish
%
%  Execution Order:
%   STEP 1  : Task1_main.m                     (Load Data)
%   STEP 2  : Task1_integration.m              (Velocity Integration Comparison)
%   STEP 3  : Task1_comparison.m               (Velocity Differentiation Comparison)
%   STEP 4  : Task1_advanced.m                 (5-Type Velocity Filter Optimization)
%   STEP 5  : Task2_yaw_diff_final.m           (Yaw Differentiation Comparison)
%   STEP 6  : Task2_yaw_int_final.m            (Yaw Integration Comparison)
%   STEP 7  : Task2_yaw_advanced_metrics_bias.m (5-Type Yaw Filter Optimization)
%   STEP 8  : Task2_yaw_path_eval.m            (Yaw Path Evaluation)
%   STEP 9  : Task3_LateFusion.m               (Late Fusion)
%   STEP 10 : Task3_EarlyFusion_Auto.m         (Early Fusion)
%   STEP 11 : Task4_comparison.m               (Final Comparison)
%   STEP 12 : Export_SelfVehicle.m             (Data Export)
%   STEP 13 : Save PDF
%  =========================================================

clear; clc; close all;

%% ── Fix Execution Folder ─────────────────────────────────
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir)
    script_dir = pwd;
end
cd(script_dir);

%% ── Optimization Speed Settings (Customizable) ───────────
% OPT_ITER_Y: Number of Yaw filter optimization iterations
%   150 = For final presentation (Accurate, Slow)
%    20 = For fast validation
OPT_ITER_Y = 20;   % ← Change to 20 for validation, 150 for final submission
DS_Y       = 10;   % Downsample ratio (Do not modify)

%% ── Execution Status Tracking ────────────────────────────
step_names = {
    'Task1_main (Load Data)'
    'Task1_integration (Velocity Integration)'
    'Task1_comparison (Velocity Differentiation)'
    'Task1_advanced (Velocity Filter Optimization)'
    'Task2_yaw_diff_final (Yaw Differentiation)'
    'Task2_yaw_int_final (Yaw Integration)'
    'Task2_yaw_advanced_metrics_bias (Yaw Filter Optimization)'
    'Task2_yaw_path_eval (Yaw Path Evaluation)'
    'Task3_LateFusion (Late Fusion)'
    'Task3_EarlyFusion_Auto (Early Fusion)'
    'Task4_comparison (Final Comparison)'
    'Task5_ACC_3D_Sim (ACC 3D Late Fusion Simulation)'
    'Task6_ACC_3D_Sim_EarlyFusion (ACC 3D Early Fusion Simulation)'
    'Export_SelfVehicle'
};
n_steps    = length(step_names);
step_ok    = false(n_steps, 1);
step_time  = zeros(n_steps, 1);
t_total    = tic;

fprintf('=========================================================\n');
fprintf(' Vehicle Numerical Analysis Sensor Fusion Integrated Simulation (V9)\n');
fprintf(' Optimization Iterations: OPT_ITER_Y=%d  Downsample: DS_Y=%d\n', OPT_ITER_Y, DS_Y);
fprintf(' Execution Folder: %s\n', script_dir);
fprintf('=========================================================\n\n');

%% ── Helper: Safe execution function definition is at the bottom ──
% (MATLAB script internal functions must be located at the bottom of the file)

%% ─────────────────────────────────────────────────────────
%  STEP 1: Load Data
%% ─────────────────────────────────────────────────────────
step = 1;
fprintf('\n[STEP %d/%d] %s\n', step, n_steps, step_names{step});
ts = tic;
try
    run('Task1_main.m');
    % Restore cd (may change inside Task1_main)
    cd(script_dir);
    step_ok(step) = true;
    fprintf('  ✓ Completed (%.1f sec)\n', toc(ts));
catch ME
    fprintf('  ✗ Error: %s\n', ME.message);
    fprintf('  → Data load failed. Aborting execution.\n');
    print_summary(step_names, step_ok, step_time, toc(t_total));
    return;
end
step_time(step) = toc(ts);

%% ─────────────────────────────────────────────────────────
%  STEP 2~4: Task1 Analysis
%% ─────────────────────────────────────────────────────────
step = 2;
fprintf('\n[STEP %d/%d] %s\n', step, n_steps, step_names{step});
ts = tic;
try
    run('Task1_integration.m');
    step_ok(step) = true;
    fprintf('  ✓ Completed (%.1f sec)\n', toc(ts));
catch ME
    fprintf('  ✗ Error: %s  (Continuing execution)\n', ME.message);
end
step_time(step) = toc(ts);

step = 3;
fprintf('\n[STEP %d/%d] %s\n', step, n_steps, step_names{step});
ts = tic;
try
    run('Task1_comparison.m');
    step_ok(step) = true;
    fprintf('  ✓ Completed (%.1f sec)\n', toc(ts));
catch ME
    fprintf('  ✗ Error: %s  (Continuing execution)\n', ME.message);
end
step_time(step) = toc(ts);

step = 4;
fprintf('\n[STEP %d/%d] %s\n', step, n_steps, step_names{step});
ts = tic;
try
    run('Task1_advanced.m');
    step_ok(step) = true;
    fprintf('  ✓ Completed (%.1f sec)\n', toc(ts));
catch ME
    fprintf('  ✗ Error: %s\n', ME.message);
    fprintf('  → Failed to generate v_best. Cannot execute Task3 onwards.\n');
end
step_time(step) = toc(ts);

%% ─────────────────────────────────────────────────────────
%  STEP 5~8: Task2 Analysis
%% ─────────────────────────────────────────────────────────
step = 5;
fprintf('\n[STEP %d/%d] %s\n', step, n_steps, step_names{step});
ts = tic;
try
    run('Task2_yaw_diff_final.m');
    step_ok(step) = true;
    fprintf('  ✓ Completed (%.1f sec)\n', toc(ts));
catch ME
    fprintf('  ✗ Error: %s  (Continuing execution)\n', ME.message);
end
step_time(step) = toc(ts);

step = 6;
fprintf('\n[STEP %d/%d] %s\n', step, n_steps, step_names{step});
ts = tic;
try
    run('Task2_yaw_int_final.m');
    step_ok(step) = true;
    fprintf('  ✓ Completed (%.1f sec)\n', toc(ts));
catch ME
    fprintf('  ✗ Error: %s  (Continuing execution)\n', ME.message);
end
step_time(step) = toc(ts);

step = 7;
fprintf('\n[STEP %d/%d] %s\n', step, n_steps, step_names{step});
ts = tic;
try
    run('Task2_yaw_advanced_metrics_bias.m');
    step_ok(step) = true;
    fprintf('  ✓ Completed (%.1f sec)\n', toc(ts));
catch ME
    fprintf('  ✗ Error: %s\n', ME.message);
    fprintf('  → Failed to generate yaw_best. Cannot execute Task3 LateFusion.\n');
end
step_time(step) = toc(ts);

step = 8;
fprintf('\n[STEP %d/%d] %s\n', step, n_steps, step_names{step});
ts = tic;
try
    run('Task2_yaw_path_eval.m');
    step_ok(step) = true;
    fprintf('  ✓ Completed (%.1f sec)\n', toc(ts));
catch ME
    fprintf('  ✗ Error: %s  (Continuing execution)\n', ME.message);
end
step_time(step) = toc(ts);

%% ─────────────────────────────────────────────────────────
%  STEP 9: Task3 Late Fusion
%% ─────────────────────────────────────────────────────────
step = 9;
fprintf('\n[STEP %d/%d] %s\n', step, n_steps, step_names{step});
ts = tic;
try
    run('Task3_LateFusion.m');
    step_ok(step) = true;
    fprintf('  ✓ Completed (%.1f sec)\n', toc(ts));
catch ME
    fprintf('  ✗ Error: %s  (Continuing Early Fusion)\n', ME.message);
end
step_time(step) = toc(ts);

%% ─────────────────────────────────────────────────────────
%  STEP 10: Task3 Early Fusion
%% ─────────────────────────────────────────────────────────
step = 10;
fprintf('\n[STEP %d/%d] %s\n', step, n_steps, step_names{step});
ts = tic;
try
    run('Task3_EarlyFusion_Auto.m');
    step_ok(step) = true;
    fprintf('  ✓ Completed (%.1f sec)\n', toc(ts));
catch ME
    fprintf('  ✗ Error: %s  (Continuing execution)\n', ME.message);
end
step_time(step) = toc(ts);

%% ─────────────────────────────────────────────────────────
%  STEP 11: Task4 Comparison
%% ─────────────────────────────────────────────────────────
step = 11;
fprintf('\n[STEP %d/%d] %s\n', step, n_steps, step_names{step});
ts = tic;
try
    run('Task4_comparison.m');
    step_ok(step) = true;
    fprintf('  ✓ Completed (%.1f sec)\n', toc(ts));
catch ME
    fprintf('  ✗ Error: %s  (Continuing execution)\n', ME.message);
end
step_time(step) = toc(ts);

%% ─────────────────────────────────────────────────────────
%  STEP 12: Task5 ACC 3D Simulation
%% ─────────────────────────────────────────────────────────
step = 12;
fprintf('\n[STEP %d/%d] %s\n', step, n_steps, step_names{step});
ts = tic;
try
    run('Task5_ACC_3D_Sim.m');
    step_ok(step) = true;
    fprintf('  ✓ Completed (%.1f sec)\n', toc(ts));
catch ME
    fprintf('  ✗ Error: %s  (Continuing execution)\n', ME.message);
end
step_time(step) = toc(ts);

%% ─────────────────────────────────────────────────────────
%  STEP 13: Task6 ACC 3D Early Fusion Simulation
%% ─────────────────────────────────────────────────────────
step = 13;
fprintf('\n[STEP %d/%d] %s\n', step, n_steps, step_names{step});
ts = tic;
try
    run('Task6_ACC_3D_Sim_EarlyFusion.m');
    step_ok(step) = true;
    fprintf('  ✓ Completed (%.1f sec)\n', toc(ts));
catch ME
    fprintf('  ✗ Error: %s  (Continuing execution)\n', ME.message);
end
step_time(step) = toc(ts);

%% ─────────────────────────────────────────────────────────
%  STEP 14: Export
%% ─────────────────────────────────────────────────────────
step = 14;
fprintf('\n[STEP %d/%d] %s\n', step, n_steps, step_names{step});
ts = tic;
try
    run('Export_SelfVehicle.m');
    step_ok(step) = true;
    fprintf('  ✓ Completed (%.1f sec)\n', toc(ts));
catch ME
    fprintf('  ✗ Error: %s  (Continuing execution)\n', ME.message);
end
step_time(step) = toc(ts);

%% ─────────────────────────────────────────────────────────
%  STEP 15: Save PDF
%% ─────────────────────────────────────────────────────────
fprintf('\n[STEP 15/%d] Save PDF\n', n_steps);
if exist('save_all_open_figures_as_pdf','file') == 2
    try
        save_all_open_figures_as_pdf('Final_Report_PDF');
        fprintf('  ✓ PDF Save Completed\n');
    catch ME
        fprintf('  ✗ PDF Save Failed: %s\n', ME.message);
    end
else
    fprintf('  - save_all_open_figures_as_pdf function not found, skipping\n');
end

%% ─────────────────────────────────────────────────────────
%  Final Summary Output
%% ─────────────────────────────────────────────────────────
print_summary(step_names, step_ok, step_time, toc(t_total));

%% ═══════════════════════════════════════════════════════
%  Internal Function: Execution Result Summary Output
%% ═══════════════════════════════════════════════════════
function print_summary(names, ok, elapsed, total_sec)
    n = length(names);
    fprintf('\n=========================================================\n');
    fprintf(' Execution Result Summary\n');
    fprintf('---------------------------------------------------------\n');
    for i = 1:n
        if ok(i)
            status = '✓';
        else
            status = '✗';
        end
        fprintf('  %s  STEP %2d  %-45s  %.1f sec\n', status, i, names{i}, elapsed(i));
    end
    fprintf('---------------------------------------------------------\n');
    n_ok   = sum(ok);
    n_fail = n - n_ok;
    fprintf('  Success: %d/%d   Fail: %d/%d   Total Elapsed: %.1f sec (%.1f min)\n', ...
            n_ok, n, n_fail, n, total_sec, total_sec/60);
    if n_fail == 0
        fprintf('  ★ Full pipeline completed successfully!\n');
    else
        fprintf('  ⚠ Some steps failed. Please check the errors in the ✗ items above.\n');
    end
    fprintf('=========================================================\n');
end