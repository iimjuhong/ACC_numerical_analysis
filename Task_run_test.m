%% =========================================================
%  Task_run_test.m (Merged V6 + Task2-only Final)
%  전체 통합 테스트 실행 스크립트
%
%  구성 기준:
%   - Task1_main은 Task2-only에서 수정된 Task1_main_final 반영
%   - Task1_integration / Task1_comparison / Task1_advanced는 V6 버전 사용
%   - Task2는 Task2-only 최종 버전 사용
%   - Task3_2D_Fusion / Task4_comparison은 V6 버전 사용
%
%  실행 순서:
%   1. Task1_main_final
%   2. Task1_integration
%   3. Task1_comparison
%   4. Task1_advanced
%   5. Task2_yaw_diff_final
%   6. Task2_yaw_int_final
%   7. Task2_yaw_advanced_metrics_bias
%   8. Task2_yaw_path_eval
%   9. Task3_2D_Fusion
%  10. Task4_comparison
%  =========================================================
clear; clc; close all;

script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir)
    script_dir = pwd;
end
cd(script_dir);

fprintf('=========================================================\n');
fprintf(' 차량 수치해석 센서퓨전 통합 시뮬레이션 시작\n');
fprintf(' 실행 기준 폴더: %s\n', script_dir);
fprintf('=========================================================\n\n');

% Task 1: 속도 분석
fprintf('\n[STEP 1] 데이터 로드 (Task2-only 수정 Task1_main_final 반영)...\n');
run('Task1_main_final.m');

% Task1_main_final.m 내부 clear 이후 실행 설정 재정의
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir)
    script_dir = pwd;
end
cd(script_dir);

fprintf('\n[STEP 2] 속도 적분 비교 (V6 Task1_integration)...\n');
run('Task1_integration.m');

fprintf('\n[STEP 3] GPS 속도 미분 + Speed2D vs Wheel 비교 (V6 Task1_comparison)...\n');
run('Task1_comparison.m');

fprintf('\n[STEP 4] 속도 필터 5종 자동 최적화 (V6 Task1_advanced)...\n');
run('Task1_advanced.m');

% Task 2: Yaw 분석 (Task2-only final)
fprintf('\n[STEP 5] Yaw 미분 비교 (Task2_yaw_diff_final)...\n');
run('Task2_yaw_diff_final.m');

fprintf('\n[STEP 6] Yaw 적분 비교 (Task2_yaw_int_final)...\n');
run('Task2_yaw_int_final.m');

fprintf('\n[STEP 7] Yaw 필터 5종 평가 + 센서고장 구간 (Task2_yaw_advanced_metrics_bias)...\n');
% 최종 결과용: 150 권장 / 빠른 테스트용: 20~50
if ~exist('OPT_ITER_Y','var')
    OPT_ITER_Y = 150;
end
if ~exist('DS_Y','var')
    DS_Y = 10;
end
run('Task2_yaw_advanced_metrics_bias.m');

fprintf('\n[STEP 8] YF1~YF5 경로 기반 평가 및 robust best 갱신 (Task2_yaw_path_eval)...\n');
run('Task2_yaw_path_eval.m');

% Task 3: 2D 통합
fprintf('\n[STEP 9] 2D EKF + Joint Optimization (V6 Task3_2D_Fusion)...\n');
run('Task3_2D_Fusion.m');

% Task 4: 최종 비교
fprintf('\n[STEP 10] Decoupled vs Joint 비교 (V6 Task4_comparison)...\n');
run('Task4_comparison.m');

fprintf('\n=========================================================\n');
fprintf(' 모든 분석 완료\n');
fprintf(' 총 그래프 수: %d\n', length(findall(0,'Type','figure')));
if exist('yaw_best_label','var')
    fprintf(' 최종 yaw_best: %s\n', yaw_best_label);
end
fprintf(' Export: fusion_complete_payload.mat, decoupled_vs_joint.mat\n');
fprintf('=========================================================\n');
