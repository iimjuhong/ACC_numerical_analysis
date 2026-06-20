# Task3 위치 추정 융합(Fusion) 흐름도

본 문서는 자율주행 차량의 2D 위치 추정을 위해 구현된 **두 가지 융합 전략(Early Fusion vs Late Fusion)**의 스크립트 실행 흐름과 차이점을 설명합니다.

---

## 1. Early Fusion 방식 (`Task3_EarlyFusion_Auto.m`)
**원시 센서 데이터(IMU, 휠속도, GPS)를 하나의 필터에 직접 결합하여 모든 상태를 동시 추정하는 방식입니다.**

### 주요 특징
- **8-State EKF 모델 적용**: `[X, Y, Yaw, v, ω(요레이트), b_a, b_w, b_yaw]`
  - 요레이트(ω)를 별도의 상태 변수로 편입한 Constant Turn Rate(CTR) 역학 모델을 사용합니다.
- **동적 ZUPT/DR 전환**: 터널 구간(GPS 음영) 진입 시 GPS의 관측 오차(R 행렬)에 막대한 페널티(`1e9`)를 부여하여, 필터가 자연스럽게 예측(Dead Reckoning) 모드로 전환되도록 설계되었습니다.
- **자동 최적화 (Auto-Tuning)**: `fminsearch`를 통해 5개의 핵심 노이즈 파라미터를 완전 자동으로 최적화합니다. 비용함수는 **2D 유클리드 RMSE + 터널 Drift × 5** 입니다.
- **수치적 안정성**: 필터 공분산 업데이트 시 **Joseph Form** 공식을 적용하여 행렬의 대칭성과 양의 정부호(Positive Definite) 속성을 강제 보장합니다.

### 실행 흐름
1. **데이터 준비**: 각종 변수를 로드하고 위경도 GPS 좌표를 로컬 직교 좌표(X, Y)로 변환합니다. Task1에서 파생된 터널 마스크를 가져와 결측치를 `NaN`으로 마스킹합니다.
2. **다운샘플링 & 최적화**: 연산 속도를 위해 데이터를 1/10으로 압축하며, **rx/ry(기준 GPS)도 동일하게 다운샘플링**하여 비용함수 내 차원 불일치가 없습니다. `fminsearch` 기반 비용함수(위치 RMSE + 터널 Drift 최소화)로 5가지 최적 파라미터(`Q_v, Q_omega, Q_bias, R_gps, R_whl`)를 계산합니다.
3. **8-State EKF 실행**: 계산된 최적 파라미터를 이용해 Full-scale 데이터에 대해 8-State EKF를 수행합니다. 이를 통해 위치, 속도, 각속도, 센서 편향(Bias) 상태를 통합 추정합니다.
4. **Late Fusion 비교군(DR) 생성**: Task1, Task2에서 넘겨받은 `v_best`, `yaw_best`를 단순히 수학적으로 적분하여 베이스라인 경로를 만듭니다.
5. **시각화**: Early Fusion이 추정한 궤적과 단순 Late Fusion 궤적을 지도상에 플로팅하여 터널 구간 등에서의 강건성을 직관적으로 보여줍니다.

---

## 2. Late Fusion 방식 (`Task3_LateFusion.m`)
**Task1(최적 속도: `v_best`)과 Task2(최적 요레이트: `yaw_best`)에서 독립적으로 정제된 결과를 입력으로 받아 GPS와 결합하는 분리형(Decoupled) 전략입니다.**

### 주요 특징
- **높은 모듈성**: 하위 Task에서 이미 센서 이상이 보정된 값(`v_best`, `yaw_best`)을 사용하기 때문에 위치 추정 필터의 구조가 비교적 단순화됩니다.
- **단계별 알고리즘 고도화 및 검증**:
  - `L1`: 필터 없는 순수 DR (v_best + yaw_best 직접 적분)
  - `L2 (3-State EKF)`: `[X, Y, Yaw]` 상태만 추정하며 GPS로 보정
  - `L3 (5-State EKF)`: `[X, Y, Yaw, v, b_a]`를 추정 (가속도 편향 보정까지 포함)

### 실행 흐름
1. **데이터 준비 및 마스크 생성**: GPS 데이터를 직교 좌표계로 변환하고, 터널 구간과 GPS 단독 고장 구간 등을 구별하는 마스크들을 생성합니다.
2. **L1 (Pure DR) 궤적 생성**: 어떠한 보정도 없이 `v_best`와 `yaw_best`만으로 기준 주행 경로를 적분 생성합니다.
3. **L2 (3-State EKF) 실행**: 속도와 헤딩 변화량은 사전 최적값에 전적으로 의존하고, X, Y, Yaw 위치만 GPS 관측치로 갱신하는 가벼운 필터를 돌립니다.
4. **L3 (5-State EKF) 자동 최적화 및 실행**: L3 모델의 성능 극대화를 위해 `fminsearch`로 `R_GPS`와 `Q_ba` 파라미터를 먼저 튜닝한 후 전체 데이터를 대상으로 5-State 필터를 실행합니다. 비용함수는 **2D 유클리드 RMSE + 터널 Drift × 5** 로 Early Fusion과 동일한 기준을 사용합니다.
5. **정량 평가 (에러 분석)**: L1, L2, L3 알고리즘에 대해 위치 RMSE 및 터널 누적 오차(Drift)를 산출합니다. 더 나아가 (터널 / GPS 단독 고장 / Yaw 단독 고장 / 복합 고장) 상황별로 최종 오차를 세밀하게 테이블화하여 분석합니다.
6. **시각화 및 Export**:
   - 2D 경로 비교도, 터널 내 속도/요레이트 상세 비교, 추정된 가속도 Bias 시계열 추이, 성능 벤치마크 막대그래프를 렌더링합니다.
   - 마지막으로 Task4 (종합 비교 분석 단계)로 값을 넘기기 위해 결과물(`lf_X, lf_Y, lf_rmse` 등)을 작업 공간(Workspace)에 내보냅니다.

---

## 요약 및 차이점 분석

| 비교 항목 | `Task3_EarlyFusion_Auto.m` (Early Fusion) | `Task3_LateFusion.m` (Late Fusion) |
| :--- | :--- | :--- |
| **주요 입력 변수** | IMU(가속도, Yaw), 휠속도 등 원시 데이터 | Task1(`v_best`), Task2(`yaw_best`) 처리 결과물 |
| **추정 상태 공간** | 8개 (`X, Y, Yaw, v, ω, b_a, b_w, b_yaw`) | 최대 5개 (`X, Y, Yaw, v, b_a`) |
| **공분산 업데이트** | Joseph Form (수치 안정) | Joseph Form (수치 안정) |
| **비용함수 기준** | 2D 유클리드 RMSE + Drift×5 | 2D 유클리드 RMSE + Drift×5 |
| **전략적 장점** | 센서 결합(Coupling) 시너지를 통한 정밀도 및 강건성 상승 | 하위 모듈의 신뢰성을 바탕으로 한 빠른 연산 및 높은 직관성 |
| **자동 튜닝(최적화)** | 5가지 파라미터 | 2가지 파라미터 (L3 EKF 모델에 한정) |

---

## 버그 수정 이력

| 날짜 | 파일 | 수정 내용 |
| :--- | :--- | :--- |
| 2026-05-23 | `Task3_LateFusion.m` | **[Critical]** L3 비용함수 lambda에서 `gpsXL`/`gpsYL` → `gpsXL(dsIdx)`/`gpsYL(dsIdx)` 로 수정. 차원 불일치로 try/catch가 항상 `cost=1e8`을 반환하여 L3 최적화가 완전히 무력화되던 문제 해결. |
| 2026-05-23 | `Task3_LateFusion.m` | **[Significant]** L2 예측 시 `v_ext(k)` → `v_ext(k-1)` 로 수정. 현재 스텝의 속도를 look-ahead로 참조하던 off-by-one 오류 수정. |
| 2026-05-23 | `Task3_LateFusion.m` | **[Minor]** 비용함수를 `rmse_x + rmse_y` (1D 합산) → `sqrt(mean(dx²+dy²))` (2D 유클리드) 로 통일하여 Early Fusion과 동일한 최적화 기준 적용. |
| 2026-05-23 | `Task3_2D_Fusion.m` | **[Significant]** 7-State EKF 공분산 업데이트를 표준형 `(I-KH)P` → **Joseph Form** `(I-KH)P(I-KH)' + KRK'` 으로 교체. 수치 불안정으로 인한 공분산 발산 가능성 제거. |
| 2026-05-25 | `Task3_EarlyFusion_Auto.m` | **[Critical]** 8-State EKF Jacobian 미분 체인룰 누락 항 `F(1,6)`, `F(2,6)` 보충 (`b_a`가 위치에 미치는 영향). 최적화 수렴성 정상화. |
| 2026-05-25 | `Task3_LateFusion.m` | **[Critical]** 5-State EKF Jacobian 미분 누락 항 `F(1,5)`, `F(2,5)` 보충. `lf_ekf_cost` 내부 Drift 기준점을 터널 출구로 올바르게 재조정. |
| 2026-05-25 | `Task4_comparison.m` | **[Significant]** 배열 길이 `N` vs `NL` 불일치에 대한 런타임 오류 방어 추가 및 레이블 `7-State` → `8-State` 정정. |
| 2026-05-25 | `Task5_ACC_3D_Sim.m` | **[Major]** 배경 차량 다차선 배치 및 Anti-Overlap 추돌 방지 로직 적용. |
| 2026-05-25 | `Task5_ACC_3D_Sim.m` | **[Major]** 3D ACC 긴급 상황(TTC < 8.0초 또는 제동명령 < -2.0) 시 시각적 경고등(Warning Light) 및 레이더 컬러 점멸 렌더링 적용. |
