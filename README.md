<div align="center">

# 🚗 자율주행 차량 위치 추정 및 적응형 순항 제어 시뮬레이션

**Autonomous Vehicle Localization & Adaptive Cruise Control Simulation**

수치해석(Numerical Analysis) 기반 센서 융합 파이프라인

![MATLAB](https://img.shields.io/badge/MATLAB-R2023b+-orange?logo=mathworks)
![License](https://img.shields.io/badge/License-MIT-blue)
![Status](https://img.shields.io/badge/Status-Completed-brightgreen)

</div>

---

## 📋 목차

- [프로젝트 개요](#-프로젝트-개요)
- [전체 파이프라인 구조](#-전체-파이프라인-구조)
- [Task 1: 종방향 속도 추정](#-task-1-종방향-속도-추정)
- [Task 2: 요레이트 및 헤딩 추정](#-task-2-요레이트-및-헤딩-추정)
- [Task 3: 2D 위치 추정 (센서 융합)](#-task-3-2d-위치-추정-센서-융합)
- [Task 4: 알고리즘 벤치마크](#-task-4-알고리즘-벤치마크)
- [Task 5 & 6: 3D ACC 시뮬레이션](#-task-5--6-3d-acc-시뮬레이션)
- [수학적 기반 상세](#-수학적-기반-상세)
- [실행 방법](#-실행-방법)
- [파일 구조](#-파일-구조)
- [핵심 최적화 및 버그 수정 이력](#-핵심-최적화-및-버그-수정-이력)

---

## 🎯 프로젝트 개요

본 프로젝트는 **자율주행 차량**의 **정밀 위치 추정(Localization)**과 **적응형 순항 제어(ACC, Adaptive Cruise Control)**를 다루는 통합 시뮬레이션 시스템입니다.

실제 차량에서 수집된 100Hz 센서 데이터(IMU, GPS, 휠스피드, 자이로스코프 등)를 기반으로, 아래와 같은 복잡한 주행 시나리오에서 강건한 성능을 확보합니다:

| 시나리오 | 설명 |
|:---|:---|
| 🏔️ **터널 진입** | GPS 신호가 완전히 차단되는 음영 구간 |
| 📡 **GPS 단독 고장** | GPS만 블로킹되고 나머지 센서는 정상 |
| 🔄 **Yaw 센서 고장** | 자이로/요레이트 센서 측정 업데이트 차단 |
| 🚙 **컷인 대응** | 인접 차선 차량의 갑작스러운 끼어들기 |
| 🚦 **교통 체증** | 선행차 급감속 → 저속 정체 → 재가속 |

### 핵심 기술 스택

- **수치 미분** (Forward/Backward/Central 2-pt, 3-pt, 5-point stencil, Richardson Extrapolation)
- **수치 적분** (Left/Right Rectangle, Trapezoidal, Simpson 1/3 & 3/8, Gauss-Legendre 2-pt, RK2, RK4)
- **칼만 필터** (1D KF, 2-State KF, 3-State AKF with bias estimation)
- **확장 칼만 필터** (3-State, 5-State, 8-State EKF)
- **자동 파라미터 최적화** (`fminbnd`, `fminsearch`)
- **Joseph Form** 공분산 업데이트 (수치 안정성 보장)
- **Mahalanobis Distance** 기반 이상치 게이팅

---

## 🔗 전체 파이프라인 구조

```
┌─────────────────────────────────────────────────────────────┐
│                    Raw Sensor Data (100 Hz)                  │
│   AccelForward, WHL_SPD×4, Speed2D, AngRateZ, YAW_RATE,   │
│   AngAccelZ, AngleHeading, PosLat, PosLon, HDOP, NumSats   │
└────────────┬──────────────────────────────┬─────────────────┘
             │                              │
     ┌───────▼───────┐             ┌───────▼───────┐
     │   Task 1      │             │   Task 2      │
     │ Speed Filter  │             │  Yaw Filter   │
     │ (5 Algorithms)│             │ (5 Algorithms)│
     │   → v_best    │             │  → yaw_best   │
     └───────┬───────┘             └───────┬───────┘
             │                              │
             └──────────┬───────────────────┘
                        │
          ┌─────────────▼──────────────┐
          │        Task 3              │
          │  ┌─────────┐ ┌──────────┐  │
          │  │  Late    │ │  Early   │  │
          │  │  Fusion  │ │  Fusion  │  │
          │  │ 5-State  │ │ 8-State  │  │
          │  │   EKF    │ │   EKF    │  │
          │  └────┬─────┘ └────┬─────┘  │
          └───────┼────────────┼────────┘
                  │            │
          ┌───────▼────────────▼────────┐
          │        Task 4               │
          │  Quantitative Benchmark     │
          │  (RMSE, Drift Comparison)   │
          └─────────────┬───────────────┘
                        │
          ┌─────────────▼───────────────┐
          │      Task 5 & 6             │
          │  3D ACC Simulation          │
          │  (4 Driving Scenarios)      │
          │  + Real-time 3D Rendering   │
          └─────────────────────────────┘
```

---

## 📊 Task 1: 종방향 속도 추정

> **목적**: IMU 가속도계와 휠스피드 센서로부터 정밀한 종방향 속도 `v_best`를 추정

### 1-1. 데이터 전처리 (`Task1_main.m`)

```matlab
% 정지 구간(최초 10초)에서 센서 바이어스 자동 추정 및 제거
head_n = min(1000, length(accel));
accel_bias = mean(accel(1:head_n));
accel = accel - accel_bias;
```

- 100Hz 샘플링 데이터(약 243,766 샘플, ~40분 주행)를 로드
- IMU 가속도, GPS Speed2D, 4륜 휠스피드 추출
- **정지 구간 바이어스 자동 제거**: 최초 10초(1000 샘플)의 평균값을 차감

### 1-2. 수치 적분 비교 (`Task1_integration.m`)

IMU 가속도를 적분하여 속도를 복원하고, **9가지 수치 적분법**의 정확도를 비교합니다:

| 방법 | 차수 | 수식 |
|:---|:---:|:---|
| Left Rectangle (Forward Euler) | O(h) | $v_{k+1} = v_k + a_k \cdot \Delta t$ |
| Right Rectangle | O(h) | $v_{k+1} = v_k + a_{k+1} \cdot \Delta t$ |
| Midpoint (Linear Interpolation) | O(h²) | $v_{k+1} = v_k + \frac{a_k + a_{k+1}}{2} \cdot \Delta t$ |
| Trapezoidal Rule | O(h²) | $v_{k+1} = v_k + \frac{a_k + a_{k+1}}{2} \cdot \Delta t$ |
| Simpson's 1/3 Rule | O(h⁴) | $\int \approx \frac{h}{3}(f_0 + 4f_1 + f_2)$ |
| Simpson's 3/8 Rule | O(h⁴) | $\int \approx \frac{3h}{8}(f_0 + 3f_1 + 3f_2 + f_3)$ |
| Gauss-Legendre 2-pt | O(h⁴) | 3차 Lagrange 보간 기반 Gauss 노드에서의 가중합 |
| RK2 (Midpoint Method) | O(h²) | 보간된 중점 가속도 사용 |
| RK4 (4th-order Runge-Kutta) | O(h⁴) | $v_{k+1} = v_k + \frac{\Delta t}{6}(k_1 + 2k_2 + 2k_3 + k_4)$ |

**Gauss-Legendre 보간 노드 계산**:
```matlab
cg1 = 0.5 - 1/(2*sqrt(3));   % ≈ 0.2113 (왼쪽 Gauss 노드)
cg2 = 0.5 + 1/(2*sqrt(3));   % ≈ 0.7887 (오른쪽 Gauss 노드)
% 3차 Lagrange 다항식으로 Gauss 노드 위치의 가속도를 보간
```

### 1-3. 수치 미분 비교 (`Task1_comparison.m`)

GPS Speed2D를 미분하여 가속도를 역산하고, **7가지 수치 미분법**의 정확도를 IMU AccelForward와 비교합니다:

| 방법 | 차수 | 수식 |
|:---|:---:|:---|
| Forward 2-pt | O(h) | $f'(x) \approx \frac{f(x+h) - f(x)}{h}$ |
| Forward 3-pt | O(h²) | $f'(x) \approx \frac{-3f(x) + 4f(x+h) - f(x+2h)}{2h}$ |
| Backward 2-pt | O(h) | $f'(x) \approx \frac{f(x) - f(x-h)}{h}$ |
| Backward 3-pt | O(h²) | $f'(x) \approx \frac{3f(x) - 4f(x-h) + f(x-2h)}{2h}$ |
| Central 2-pt | O(h²) | $f'(x) \approx \frac{f(x+h) - f(x-h)}{2h}$ |
| Central 4-pt (5-point stencil) | O(h⁴) | $f'(x) \approx \frac{-f(x+2h) + 8f(x+h) - 8f(x-h) + f(x-2h)}{12h}$ |
| Richardson Extrapolation | O(h⁴) | $f'(x) \approx \frac{4D(h) - D(2h)}{3}$ |

### 1-4. 5가지 필터 자동 최적화 (`Task1_advanced.m`)

5가지 센서 융합 필터를 병렬로 자동 최적화하여 최적의 속도 추정 알고리즘을 선택합니다:

| 필터 | 상태 변수 | 최적화 파라미터 | 최적화 방법 |
|:---|:---|:---|:---|
| **F1** Complementary Filter | - | α ∈ [0.5, 0.999] | `fminbnd` |
| **F2** 1D Kalman Filter | x = [v] | R ∈ [0.01, 10] | `fminbnd` |
| **F3** 2-State Standard KF | x = [v, b_a] | [R_gps, R_whl] | `fminsearch` |
| **F4** 2-State Adaptive KF | x = [v, b_a] | [SlipW, MahaThr, Q_ba] | `fminsearch` |
| **F5** 3-State Adaptive KF | x = [v, b_a, b_w] | [SlipW, MahaThr, Q_ba, Q_bw] | `fminsearch` |

**핵심 기법들**:

- **Mahalanobis Distance 기반 이상치 거부**: 관측 혁신(innovation)이 임계값을 초과하면 해당 센서의 R을 1e9로 증가시켜 자동 차단
- **HDOP/위성 수 기반 GPS 품질 판단**: HDOP > 3.0 또는 위성 수 < 4이면 GPS 관측 비활성화
- **슬립 감지 기반 동적 R 조정**: 4륜 휠스피드 편차가 5%를 초과하면 휠 관측 신뢰도 감소
- **ZUPT (Zero Velocity Update)**: 정지 시 속도 상태를 0으로 강제 리셋
- **Joseph Form 공분산 업데이트**: $P = (I-KH)P(I-KH)^T + KRK^T$로 수치 안정성 보장
- **가상 터널/GPS 장애 구간 자동 탐색**: 최대 곡률 지점을 기준으로 터널 마스크 생성

**자동 선별 로직**:
```
복합 점수 = 0.7 × max(터널 Drift, GPS-only Drift) + 0.3 × 글로벌 RMSE
→ RMSE < 0.01인 과적합 필터는 자동 제외
→ 최소 점수 필터를 v_best로 선정
```

---

## 🔄 Task 2: 요레이트 및 헤딩 추정

> **목적**: 자이로스코프(AngRateZ)와 차량 센서(YAW_RATE)를 융합하여 최적 요레이트 `yaw_best` 추정

### 2-1. AngleHeading 수치 미분 (`Task2_yaw_diff_final.m`)

GPS AngleHeading(0°~360° 방위각)을 미분하여 요레이트를 역산합니다:

- **360° ↔ 0° 불연속 처리**: `unwrap()` 적용
- **저속 GPS 헤딩 불안정 처리**: 속도 < 3 m/s 구간의 헤딩을 NaN 마스킹 후 선형 보간
- **전처리**: `movmedian(5)` → `movmean(11)` 순차 적용으로 미분 노이즈 저감
- 7가지 미분법 적용 후 RMSE 기준 최적 방법 자동 선택

### 2-2. AngAccelZ 수치 적분 (`Task2_yaw_int_final.m`)

각가속도(AngAccelZ)를 적분하여 요레이트를 복원합니다:

- **정지 구간 바이어스 제거**: 휠속도 < 0.3 m/s 구간의 AngAccelZ 평균을 바이어스로 추정
- **Yaw-ZUPT**: 정지 시 요레이트를 0으로 리셋
- 9가지 적분법 적용 (Task 1과 동일한 방법론)

### 2-3. 5가지 Yaw 필터 자동 최적화 (`Task2_yaw_advanced_metrics_bias.m`)

| 필터 | 상태 변수 | 관측 | 특징 |
|:---|:---|:---|:---|
| **YF1** Complementary Filter | - | AngRateZ + YAW_RATE 평균 | 예측: AngAccelZ 적분 |
| **YF2** 1D Kalman Filter | x = [ω] | AngRateZ | 가장 단순 |
| **YF3** 2-State Standard KF | x = [ω, b_imu] | AngRateZ, YAW_RATE | IMU 바이어스 추정 |
| **YF4** 2-State Adaptive KF | x = [ω, b_imu] | AngRateZ, YAW_RATE | Mahalanobis 게이트 |
| **YF5** 3-State Adaptive KF | x = [ω, b_imu, b_sen] | AngRateZ, YAW_RATE | 이중 바이어스 + 센서 불일치 게이트 |

**YF5 핵심 기법들**:

1. **센서 부호 자동 보정**: YAW_RATE와 AngRateZ의 상관 방향을 내적으로 판별하여 자동 부호 반전
2. **시간 지연 자동 보정**: 기본 상관 분석으로 YAW_RATE의 시간 지연을 추정하고 보간으로 보정
3. **Hampel + 이동평균 전처리**: 입력 센서의 스파이크/노이즈를 선제적으로 저감
4. **센서 불일치 게이트**: |AngRateZ_pre - YAW_RATE_pre| > 4.0 deg/s 시 YAW_RATE 관측 R을 1e9로 증가
5. **가상 Yaw 센서 고장 테스트**: 최대 곡률 2개 구간에서 센서 측정 업데이트를 차단하여 강건성 검증

### 2-4. 경로 수준 평가 (`Task2_yaw_path_eval.m`)

요레이트의 점별(Point-wise) RMSE만으로는 실제 주행 경로 정확도를 대변할 수 없으므로, **경로 적분 후 GPS 궤적과 비교**합니다:

- **Full Pure DR**: 전체 주행을 리셋 없이 Dead Reckoning (누적 오차 참조용)
- **30초 Piecewise DR**: 30초마다 GPS 위치/헤딩으로 리셋 후 적분 (실용적 성능 평가)
- **Failure Path Drift**: 가상 센서 고장 구간에서의 경로 오차 평가

**Robust Best 선택 로직**:
```
Robust Score = 0.50 × norm(Failure Path FinalAbs)
             + 0.30 × norm(Failure Path RMSE)
             + 0.20 × norm(Failure Yaw FinalAbs)
→ 단순 RMSE 최저(YF2)가 아닌 실용적 강건성 기준으로 yaw_best 선정
```

---

## 🗺️ Task 3: 2D 위치 추정 (센서 융합)

> **목적**: 센서 데이터를 융합하여 2D 평면상의 (X, Y) 궤적을 추정

### 3-1. Late Fusion — 분리형 전략 (`Task3_LateFusion.m`)

Task 1, 2에서 이미 정제된 `v_best`, `yaw_best`를 입력으로 받아 GPS와 결합합니다.

**3단계 점진적 고도화**:

| 알고리즘 | 상태 | 설명 |
|:---|:---|:---|
| **L1** Pure DR | - | v_best + yaw_best 직접 적분 (베이스라인) |
| **L2** 3-State EKF | [X, Y, Yaw] | GPS 위치/헤딩으로 보정 |
| **L3** 5-State EKF | [X, Y, Yaw, v, b_a] | GPS + 가속도 바이어스 실시간 추정 |

**L3 EKF 상세 구조**:

**예측 단계**:
$$v_p = v_{k-1} + (a_{k-1} - b_{a,k-1}) \cdot \Delta t$$
$$\psi_p = \psi_{k-1} + \dot{\psi}_{best,k-1} \cdot \Delta t$$
$$X_p = X_{k-1} + v_p \cos(\psi_p) \cdot \Delta t$$
$$Y_p = Y_{k-1} + v_p \sin(\psi_p) \cdot \Delta t$$

**Jacobian** $F$:
$$F = \begin{bmatrix} 1 & 0 & -v_p \sin\psi_p \Delta t & \cos\psi_p \Delta t & -\cos\psi_p \Delta t^2 \\ 0 & 1 & v_p \cos\psi_p \Delta t & \sin\psi_p \Delta t & -\sin\psi_p \Delta t^2 \\ 0 & 0 & 1 & 0 & 0 \\ 0 & 0 & 0 & 1 & -\Delta t \\ 0 & 0 & 0 & 0 & 1 \end{bmatrix}$$

**관측 모델** (GPS 정상 시):
$$z = [x_{GPS}, y_{GPS}, \psi_{GPS}, v_{GPS}, v_{whl}]^T$$

**GPS 음영/고장 시**: R 행렬의 GPS 항목에 $10^9$ 페널티 부여 → 자연스러운 DR 모드 전환

**자동 최적화**: `fminsearch`로 `R_GPS`와 `Q_ba`를 최적화. 비용함수:
$$\text{Cost} = \text{RMSE}_{XY} + 5 \times \text{Drift}_{tunnel}$$

### 3-2. Early Fusion — 통합형 전략 (`Task3_EarlyFusion_Auto.m`)

IMU, 휠스피드, GPS 원시 데이터를 **단일 8-State EKF**에 직접 입력하여 상태 변수 간의 결합(Coupling) 시너지를 극대화합니다.

**8-State 벡터**:
$$\mathbf{x} = [X, Y, \psi, v, \omega, b_a, b_w, b_{yaw}]^T$$

| 상태 | 의미 |
|:---|:---|
| X, Y | 2D 위치 (로컬 좌표) |
| ψ | 헤딩 각도 |
| v | 종방향 속도 |
| ω | 요레이트 (Constant Turn Rate 모델) |
| b_a | IMU 가속도 바이어스 |
| b_w | 휠스피드 바이어스 |
| b_yaw | 요레이트 센서 바이어스 |

**CTR(Constant Turn Rate) 역학 모델**:
$$v_p = v_{k-1} + (a_{k-1} - b_{a,k-1}) \cdot \Delta t$$
$$\psi_p = \psi_{k-1} + \omega_{k-1} \cdot \Delta t$$
$$X_p = X_{k-1} + v_p \cos(\psi_p) \cdot \Delta t$$
$$Y_p = Y_{k-1} + v_p \sin(\psi_p) \cdot \Delta t$$

**8×8 Jacobian 핵심 항**:
| 위치 | 값 | 물리적 의미 |
|:---:|:---|:---|
| F(1,3) | $-v_p \sin\psi_p \Delta t$ | 헤딩이 X 위치에 미치는 영향 |
| F(1,5) | $-v_p \sin\psi_p \Delta t^2$ | 요레이트가 X 위치에 미치는 2차 영향 |
| F(1,6) | $-\cos\psi_p \Delta t^2$ | **가속도 바이어스가 위치에 미치는 체인룰 항** |
| F(2,6) | $-\sin\psi_p \Delta t^2$ | **가속도 바이어스가 위치에 미치는 체인룰 항** |
| F(4,6) | $-\Delta t$ | 바이어스가 속도에 미치는 영향 |

> ⚠️ **F(1,6)과 F(2,6)** 항은 $b_a$가 속도를 거쳐 위치에 미치는 편미분 체인룰(Chain Rule) 항으로, 초기 구현에서 누락되어 최적화 수렴이 불안정했던 핵심 버그를 수정한 부분입니다.

**관측 모델 (6개 관측)**:
$$z = [x_{GPS}, y_{GPS}, \psi_{GPS}, v_{GPS}, v_{whl}, \omega_{IMU}]^T$$

**5개 파라미터 자동 최적화**: `[Q_v, Q_ω, Q_bias, R_gps, R_whl]`을 `fminsearch`로 역산

### Early vs Late 비교

| 비교 항목 | Late Fusion (L3) | Early Fusion (E3) |
|:---|:---|:---|
| 입력 | Task1/2의 정제된 v_best, yaw_best | IMU/휠/GPS 원시 데이터 |
| 상태 공간 | 5개 (X, Y, ψ, v, b_a) | 8개 (X, Y, ψ, v, ω, b_a, b_w, b_yaw) |
| 모듈성 | 높음 (하위 Task 독립) | 낮음 (단일 필터) |
| 결합 시너지 | 없음 | 있음 (상태 간 상호 보완) |
| 연산 부하 | 낮음 | 높음 |
| 자동 최적화 | 2개 파라미터 | 5개 파라미터 |
| 공분산 업데이트 | Joseph Form | Joseph Form |
| 비용함수 | RMSE + Drift×5 | RMSE + Drift×5 |

---

## 📈 Task 4: 알고리즘 벤치마크

> **목적**: Late Fusion과 Early Fusion의 성능을 정량적으로 비교

`Task4_comparison.m`에서 계산하는 주요 지표:

| 지표 | 설명 |
|:---|:---|
| **RMSE_XY** | GPS 유효 구간의 2D 유클리드 위치 오차 평균 |
| **Tunnel Drift** | 터널 출구 시점의 누적 위치 오차 |
| **Improvement (%)** | Late 대비 Early의 개선율 |

4개 장애 시나리오별 세분화 평가:
1. 터널/GPS 음영 (GPS + Yaw 모두 차단은 아님)
2. GPS 단독 고장
3. Yaw 센서 단독 고장
4. GPS + Yaw 복합 고장

---

## 🎮 Task 5 & 6: 3D ACC 시뮬레이션

> **목적**: 위치 추정 EKF와 ACC 제어기를 통합하여 현실적 3D 주행 시뮬레이션 수행

### 4가지 주행 시나리오 (150초)

| 구간 | 시간 | 시나리오 | 주요 이벤트 |
|:---:|:---:|:---|:---|
| S1 | 0~35s | 고속도로 순항 추종 | 90 km/h 정속 주행, 선행차 추종 |
| S2 | 35~72s | 교통 체증 접근 & 회복 | 선행차 급감속 → 저속 정체(4 m/s) → 재가속 |
| S3 | 72~108s | 인접 차선 컷인 대응 | Sinusoidal 궤적 차선 변경, 급격한 Gap 축소 |
| S4 | 108~150s | 터널 GPS 음영 | Dead Reckoning + 차선 중심 유사 관측 |

### ACC 제어 로직

```
if gap < D_danger:
    a_cmd = A_emergency (-8.0 m/s²)        → EMERGENCY
elif gap < D_safe:
    a_cmd = Kd·(gap-D_safe) + Kv·(v_tgt-v_ego)  → BRAKING
elif gap < 1.5·D_safe:
    a_cmd = 0.5·Kd·(gap-D_safe) + Kv·(v_tgt-v_ego)  → FOLLOWING
else:
    a_cmd = Kv·(V_set - v_ego)              → CRUISE
```

여기서:
- $D_{safe} = T_{hw} \cdot v_{ego} + D_{min}$ (동적 안전 거리)
- $D_{danger} = T_{dgr} \cdot v_{ego} + D_{min}$ (위험 거리)
- $TTC = \frac{gap}{\max(0.01, v_{ego} - v_{tgt})}$ (충돌 잔여 시간)

### EKF 통합

시뮬레이션 내 5-State EKF가 실시간으로 동작:
- **GPS 구간**: 전체 5-상태 관측 (위치, 헤딩, 속도, 휠스피드)
- **터널 구간**: 휠스피드 + 차선 중심 유사 관측 (lateral road constraint)으로 y축 공분산 폭발 방지

### 3D 렌더링 특징

- **차량 모델링**: 세단형 3D 모델 (하부 차체, 후드 슬로프, 캐빈, 헤드/테일라이트, 휠+허브캡)
- **터널 구조물**: 아치형 와이어프레임 + 천장 조명
- **배경 차량**: 5대 (다차선 분산 배치, Anti-Overlap 로직)
- **레이더 FOV 시각화**: 전방 ±π/8 라디안 부채꼴
- **경고 시스템**: TTC < 8초 또는 a_cmd < -2.0 시 레이더 콘 적색 점멸 + 화면 붉은색 플래시

---

## 📐 수학적 기반 상세

### Joseph Form 공분산 업데이트

표준 칼만 업데이트 $P = (I-KH)P$는 부동소수점 오차로 인해 대칭성과 양의 정부호(Positive Definite) 속성이 깨질 수 있습니다. **Joseph Form**을 사용하여 이를 방지합니다:

$$P^+ = (I - KH) P^- (I - KH)^T + K R K^T$$

이 공식은 수학적으로 동치이면서도, 행렬 곱의 구조상 대칭성이 자동 보장됩니다.

### Mahalanobis Distance 게이트

관측 혁신(innovation) $\nu = z - Hx_p$의 통계적 이상치를 판별합니다:

$$d_M = \sqrt{\frac{\nu^2}{HPH^T + R}}$$

$d_M > \text{threshold}$이면 해당 관측의 R을 $10^9$으로 설정하여 사실상 무시합니다. 이는 GPS 멀티패스나 센서 스파이크에 대한 방어 기제입니다.

### Richardson Extrapolation

두 스텝 크기의 중심 차분을 결합하여 고차 정확도를 달성합니다:

$$f'(x) \approx \frac{4 D(h) - D(2h)}{3}, \quad D(h) = \frac{f(x+h) - f(x-h)}{2h}$$

O(h²)인 중심 차분을 결합하면 O(h⁴)의 정확도를 얻습니다.

---

## 🚀 실행 방법

### 사전 요구사항

- MATLAB R2023b 이상
- Signal Processing Toolbox (선택사항)
- 데이터 파일: `testset1.mat` (프로젝트 루트에 위치)

### 전체 파이프라인 한 번에 실행

```matlab
>> Task_run_all
```

이 스크립트가 Task 1 ~ Task 6까지 순차적으로 실행하며, 각 단계의 성공/실패 여부와 소요 시간을 추적합니다.

### 개별 Task 실행

```matlab
>> Task1_main              % 데이터 로드 (필수 선행)
>> Task1_integration       % 적분법 비교
>> Task1_comparison        % 미분법 비교
>> Task1_advanced          % 속도 필터 최적화
>> Task2_yaw_diff_final    % Yaw 미분법 비교
>> Task2_yaw_int_final     % Yaw 적분법 비교
>> Task2_yaw_advanced_metrics_bias  % Yaw 필터 최적화
>> Task2_yaw_path_eval     % 경로 수준 평가
>> Task3_LateFusion        % Late Fusion
>> Task3_EarlyFusion_Auto  % Early Fusion
>> Task4_comparison        % 최종 비교
>> Task5_ACC_3D_Sim        % Late Fusion ACC 3D 시뮬레이션
>> Task6_ACC_3D_Sim_EarlyFusion  % Early Fusion ACC 3D 시뮬레이션
```

> **참고**: `testset1.mat`와 `ego_vehicle_payload.mat`는 용량이 크므로 (각 ~49MB, ~32MB) Git 저장소에 포함되지 않습니다. 별도로 준비해주세요.

---

## 📁 파일 구조

```
team1_matlab_code/
│
├── Task_run_all.m                          # 전체 파이프라인 자동 실행 스크립트
├── Task_run_test.m                         # 테스트용 실행 스크립트
│
├── Task1_main.m                            # [STEP 1] 데이터 로드 및 전처리
├── Task1_integration.m                     # [STEP 2] 9가지 수치 적분법 비교
├── Task1_comparison.m                      # [STEP 3] 7가지 수치 미분법 비교
├── Task1_advanced.m                        # [STEP 4] 5가지 속도 필터 자동 최적화
│
├── Task2_yaw_diff_final.m                  # [STEP 5] 7가지 Yaw 미분법 비교
├── Task2_yaw_int_final.m                   # [STEP 6] 9가지 Yaw 적분법 비교
├── Task2_yaw_advanced_metrics_bias.m       # [STEP 7] 5가지 Yaw 필터 자동 최적화
├── Task2_yaw_path_eval.m                   # [STEP 8] 경로 수준 Yaw 평가
├── Task2_PathPrediction_BestVsWorst.m      # Yaw 경로 예측 Best vs Worst 비교
├── Task2_run_only.m                        # Task2 단독 실행 스크립트
│
├── Task3_LateFusion.m                      # [STEP 9] Late Fusion (5-State EKF)
├── Task3_EarlyFusion_Auto.m                # [STEP 10] Early Fusion (8-State EKF)
├── Task3_EarlyFusion_Auto_old.m            # Early Fusion 이전 버전 (참조용)
├── Task3_Fusion_Flow.md                    # 융합 전략 설명 문서
│
├── Task4_comparison.m                      # [STEP 11] Late vs Early 정량 비교
│
├── Task5_ACC_3D_Sim.m                      # [STEP 12] Late Fusion ACC 3D 시뮬레이션
├── Task6_ACC_3D_Sim_EarlyFusion.m          # [STEP 13] Early Fusion ACC 3D 시뮬레이션
│
├── save_all_open_figures_as_pdf.m          # 열려있는 Figure → PDF 자동 저장
├── test_determinism.m                      # 재현성 테스트
│
├── V10_FINAL_Summary.md                    # 프로젝트 최종 요약 문서
├── .gitignore                              # Git 제외 파일 설정
│
├── testset1.mat                            # 센서 데이터 (~49 MB, Git 미포함)
├── ego_vehicle_payload.mat                 # 자차 데이터 (~32 MB, Git 미포함)
├── EarlyFusion_Simulation_v2.mp4           # 시뮬레이션 녹화 영상
└── Final_Report_PDF/                       # 생성된 PDF 보고서 폴더
```

---

## 🔧 핵심 최적화 및 버그 수정 이력

| 날짜 | 파일 | 심각도 | 수정 내용 |
|:---|:---|:---:|:---|
| 2026-05-23 | `Task3_LateFusion.m` | 🔴 Critical | L3 비용함수 내 `gpsXL`/`gpsYL`를 `gpsXL(dsIdx)`/`gpsYL(dsIdx)`로 수정. 차원 불일치로 L3 최적화가 완전히 무력화되던 문제 해결 |
| 2026-05-23 | `Task3_LateFusion.m` | 🟠 Significant | L2 예측 시 `v_ext(k)` → `v_ext(k-1)`로 수정. 현재 스텝 속도를 look-ahead로 참조하던 off-by-one 오류 수정 |
| 2026-05-23 | `Task3_LateFusion.m` | 🟡 Minor | 비용함수를 `rmse_x + rmse_y` (1D 합산) → `sqrt(mean(dx²+dy²))` (2D 유클리드)로 통일 |
| 2026-05-23 | `Task3_2D_Fusion.m` | 🟠 Significant | 공분산 업데이트를 표준형 `(I-KH)P` → **Joseph Form** `(I-KH)P(I-KH)' + KRK'`으로 교체 |
| 2026-05-25 | `Task3_EarlyFusion_Auto.m` | 🔴 Critical | 8-State EKF Jacobian의 체인룰 누락 항 `F(1,6)`, `F(2,6)` 보충 (b_a → 위치 영향) |
| 2026-05-25 | `Task3_LateFusion.m` | 🔴 Critical | 5-State EKF Jacobian 미분 누락 항 `F(1,5)`, `F(2,5)` 보충. Drift 기준점 터널 출구로 재조정 |
| 2026-05-25 | `Task4_comparison.m` | 🟠 Significant | 배열 길이 불일치 방어 코드 추가, 레이블 `7-State` → `8-State` 정정 |
| 2026-05-25 | `Task5_ACC_3D_Sim.m` | 🔴 Major | 배경 차량 다차선 분산 배치 + Anti-Overlap 추돌 방지 로직 적용 |
| 2026-05-25 | `Task5_ACC_3D_Sim.m` | 🔴 Major | TTC < 8.0 또는 제동 명령 < -2.0 시 시각적 경고등 + 레이더 컬러 점멸 시스템 구현 |

---

<div align="center">

**Made with ❤️ by Team 1**

*수치해석 프로젝트 — 2026*

</div>
