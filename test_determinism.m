clear; clc; close all;
rng(1); % Test if it's deterministic
Task_run_all;
ef_1 = ef_rmse;
lf_1 = lf_rmse_all;

clear; clc; close all;
rng(2);
Task_run_all;
ef_2 = ef_rmse;
lf_2 = lf_rmse_all;

fprintf('\n=== DETERMINISM TEST ===\n');
fprintf('EF_1: %f, EF_2: %f\n', ef_1, ef_2);
fprintf('LF_1: '); disp(lf_1);
fprintf('LF_2: '); disp(lf_2);
if ef_1 == ef_2
    fprintf('Result: DETERMINISTIC\n');
else
    fprintf('Result: NON-DETERMINISTIC\n');
end
