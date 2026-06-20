%% =========================================================
%  Task2_run_only_metrics_bias_path_savepdf.m
%  Task 2 전용 실행 + Metrics + Sensor Preprocessing + Path-level 평가 + PDF 저장
%  =========================================================
clear; clc; close all;

%% 실행 파일이 있는 폴더를 기준 폴더로 고정
% MATLAB 현재 폴더가 다른 곳으로 잡혀 있어도,
% 결과 MAT/PDF가 이 파일이 들어 있는 압축 해제 폴더 안에 저장되도록 함.
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir)
    script_dir = pwd;
end
cd(script_dir);

fprintf('=========================================================\n');
fprintf(' Task 2 전용 실행 시작 (METRICS + SENSOR PREPROCESSING + PATH EVAL + SAVE PDF)\n');
fprintf(' 실행 기준 폴더: %s\n', script_dir);
fprintf('=========================================================\n');

%% 1. 공통 데이터 로드
% 주의: Task1_main_final.m 내부에 clear가 있으므로,
% 실행 파일에서 필요한 설정값/저장경로 변수는 Task1 실행 후 다시 정의해야 함.
run('Task1_main_final.m');

%% Task1_main_final.m의 clear 이후 실행 설정 재정의
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir)
    script_dir = pwd;
end
cd(script_dir);

result_mat_file = fullfile(script_dir, 'task2_only_results_metrics_bias_path.mat');
pdf_output_dir  = fullfile(script_dir, 'Task2_Figures_PDF');

% 최종 결과용: 150 권장 / 빠른 테스트용: 20~50
OPT_ITER_Y = 150;
DS_Y = 10;

%% 2. Yaw 미분/적분 비교
fprintf('\n[1] Yaw 미분 비교: Task2_yaw_diff_final.m\n');
run('Task2_yaw_diff_final.m');

fprintf('\n[2] Yaw 적분 비교: Task2_yaw_int_final.m\n');
run('Task2_yaw_int_final.m');

%% 3. Yaw 필터 5종 평가
fprintf('\n[3] Yaw 필터 5종 최적화: Task2_yaw_advanced_metrics_bias.m\n');
run('Task2_yaw_advanced_metrics_bias.m');

%% 4. Path-level 평가 및 robust best 재선정
fprintf('\n[4] YF1~YF5 경로 기반 평가: Task2_yaw_path_eval.m\n');
run('Task2_yaw_path_eval.m');

%% 5. 결과 저장
% 혹시 하위 스크립트에서 같은 이름의 변수가 사라지더라도 안전하도록 저장 직전 재정의
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir)
    script_dir = pwd;
end
cd(script_dir);
result_mat_file = fullfile(script_dir, 'task2_only_results_metrics_bias_path.mat');
pdf_output_dir  = fullfile(script_dir, 'Task2_Figures_PDF');

save(result_mat_file,'-v7.3');

%% 6. 열린 Figure 자동 PDF 저장
save_all_open_figures_as_pdf(pdf_output_dir);

fprintf('\n=========================================================\n');
fprintf(' Task 2 전용 실행 완료 (METRICS + SENSOR PREPROCESSING + PATH EVAL + SAVE PDF)\n');
fprintf(' 저장 파일: %s\n', result_mat_file);
fprintf(' PDF 저장 폴더: %s\n', pdf_output_dir);

if exist('yaw_best_label','var') && exist('yaw_best_rmse','var')
    fprintf(' yaw_best: %s (RMSE = %.4f deg/s)\n', yaw_best_label, yaw_best_rmse);
else
    fprintf(' yaw_best: 변수 없음\n');
end

if exist('yaw_best_global_label','var') && exist('yaw_best_global_rmse','var')
    fprintf(' yaw_best_global: %s (RMSE = %.4f deg/s)\n', yaw_best_global_label, yaw_best_global_rmse);
end

if exist('yaw_best_robust_label','var') && exist('yaw_best_robust_score','var')
    fprintf(' yaw_best_robust: %s (score = %.4f)\n', yaw_best_robust_label, yaw_best_robust_score);
end

fprintf(' 생성 그래프 수: %d\n', length(findall(0,'Type','figure')));
fprintf('=========================================================\n');
