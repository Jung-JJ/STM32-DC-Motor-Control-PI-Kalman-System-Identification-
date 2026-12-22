# DC Motor Precision Speed Control using PI Controller and Kalman Filter

## 프로젝트 소개

STM32F767ZI를 이용하여 DC 기어모터의 정밀 속도 제어 시스템을 구현하였습니다.

엔코더를 이용하여 모터의 회전 속도를 측정하고, MATLAB System Identification Toolbox를 이용하여 실제 모터의 전달함수를 추정하였습니다.

초기에 추정한 전달함수를 기반으로 MATLAB Control System Designer(SISOTOOL)에서 PI Controller를 설계하였으며, Tustin(Bilinear) 변환을 통해 디지털 PI Controller를 구현하여 STM32에 적용하였습니다.

또한 엔코더의 양자화 오차와 측정 노이즈를 감소시키기 위해 1차 Kalman Filter를 구현하고, 저장한 속도 로그에 적용해 변동이 줄어드는 것을 MATLAB에서 확인하였습니다.

## 사진

<p align="center">
<img src="images/hardware_setup.jpg" width="700">
</p>

---

## 시스템 블록도

<p align="center">
<img src="images/system_block.png" width="900">
</p>

---

## 프로젝트 목표

* 목표 속도 **0.2 m/s** 추종
* PI Controller를 이용한 속도 제어
* System Identification을 이용한 Plant 모델링
* Tustin(Bilinear) 기반 Digital PI 구현
* Kalman Filter를 이용한 속도 추정
* 실제 시스템 기반 제어 성능 검증

---

## 시스템 구성

| Item              | Specification                           |
| ----------------- | --------------------------------------- |
| MCU               | STM32F767ZI                             |
| Motor             | JGA25-371 DC Geared Motor (1:34)        |
| Encoder           | 12 CPR (X4 Quadrature, 1632 Counts/Rev) |
| PWM               | TIM1 Center-Aligned PWM                 |
| Encoder Interface | TIM3 Encoder Mode                       |
| Control Period    | 10 ms                                   |

---

## STM32 Peripheral Configuration

TIM1을 이용하여 Center-Aligned PWM을 생성하였으며, TIM3 Encoder Interface를 이용하여 엔코더의 회전 속도를 실시간으로 계산하였습니다.

<p align="center">
<img src="images/cubemx_pwm.png" width="900">
</p>

---

# Controller Design

## 1. System Identification

일정한 PWM(CCR) Step 입력을 인가하여 모터의 속도 응답 데이터를 CSV 형태로 저장하였습니다.

수집한 입력(PWM)과 출력(속도) 데이터를 MATLAB System Identification Toolbox를 이용하여 분석하고, 모터를 1차 선형 전달함수로 모델링하였습니다.

### Estimated Plant Model

모터의 입력(PWM)과 출력(속도) 데이터를 기반으로 다음과 같은 1차 전달함수를 도출하였습니다.

```math
G(s)=\frac{0.0053}{0.04s+1}
```
입력은 PWM 듀티(%), 출력은 속도(m/s)입니다. CCR 0에서 3000까지의 스텝 응답을 다시 분석한 값입니다.

PI Controller는 초기 추정 모델 `0.00507 / (0.135s + 1)`로 설계하였습니다. 이후 스텝 데이터를 재분석해 위 모델로 수정하였습니다.

---

## 2. PI Controller Design

MATLAB Control System Designer(SISOTOOL)를 이용하여 PI Controller를 설계하였습니다.

설계한 연속시간 PI Controller를 Tustin(Bilinear) 변환을 이용하여 Digital PI Controller로 변환한 후 STM32에 구현하였습니다.

또한 Step Response와 Phase Margin을 기준으로 제어 성능을 분석하였으며, 실제 구동 결과를 기반으로 PI Gain을 추가적으로 Fine-Tuning하여 최종 제어기를 완성하였습니다.

<p align="center">
<img src="images/sisotool.png" width="900">
</p>

위 화면은 초기 모델 기준입니다. 모델의 입력은 듀티(%)인데 코드의 출력은 CCR(0~5400)이라, 실제 루프 이득이 설계의 1/54이었습니다.

---

## 3. Kalman Filter

엔코더 속도는 Tick 기반 계산으로 인해 양자화 오차와 측정 노이즈가 발생합니다.

이를 보완하기 위해 1차 Kalman Filter를 적용하여 속도 추정값을 계산하였으며, MATLAB에서 Raw Encoder 속도와 Kalman Filter 적용 후 속도를 비교하여 노이즈 감소 효과를 확인하였습니다.

<p align="center">
<img src="images/kalman_result.png" width="900">
</p>

저장한 속도 로그에 MATLAB으로 필터를 적용한 결과입니다.

---

# Experimental Result

PI 제어로 평균 속도 **0.2 m/s**를 유지하였습니다. 그래프는 필터를 적용하기 전의 엔코더 속도입니다.

여러 시험 중 가장 좋은 결과이며, 공개 코드와 게인이 다를 수 있습니다.

<p align="center">
<img src="images/final_response.png" width="900">
</p>

### Performance

| 항목                    | 결과                          |
| --------------------- | --------------------------- |
| 목표 속도                 | **0.200 m/s**               |
| 평균 정상상태 속도            | **약 0.2 m/s**               |
| 평균 정상상태 오차            | **0.1 % 이내**                 |
| 목표 속도 도달 시간 (Reach Time) | **약 0.86 s**                |
| 최대 속도                 | **약 0.2126 m/s**            |
| 최대 오버슈트               | **약 6.3 % (엔코더 1카운트)**     |
| 제어 주기                 | **10 ms**                   |
| 기록한 속도                | **엔코더 측정값 (필터 전)**       |

---

## 구현 내용

* TIM1 Center-Aligned PWM 생성
* TIM3 Encoder Interface
* 엔코더 기반 실시간 속도 계산
* MATLAB System Identification
* PI Controller 설계
* Tustin(Bilinear) 기반 Digital PI 구현
* Digital PI Difference Equation 구현
* 1차 Kalman Filter 구현
* UART 기반 CSV Logging
* MATLAB 기반 제어 성능 분석

---

## 사용 기술

* STM32 HAL
* Timer (PWM)
* Encoder Interface
* PI Control
* Kalman Filter
* MATLAB
* System Identification Toolbox
* Control System Designer (SISOTOOL)
* Tustin (Bilinear Transform)
* CSV Data Analysis

---

## Project Highlights

* 실제 모터의 속도 응답 데이터를 이용하여 System Identification 수행
* MATLAB Control System Designer를 이용한 PI Controller 설계
* Tustin(Bilinear) 변환을 통한 Digital PI Controller 구현
* Kalman Filter를 이용한 엔코더 속도 노이즈 감소 (MATLAB에서 확인)
* STM32F767ZI 기반 실시간 폐루프 속도 제어 시스템 구현
* 실제 실험을 통한 제어 성능 검증 및 Fine-Tuning 수행

---
# Demo

https://youtu.be/58KGEQGptdk

실제 STM32F767ZI 기반 DC Motor Speed Control System의 동작 영상입니다.

- PI Controller
- Kalman Filter
- Encoder Feedback
- STM32CubeMonitor 실시간 속도 모니터링

---
## Technical Report

프로젝트의 설계 과정과 실험 결과는 아래 보고서에 정리되어 있습니다.

* PWM 및 Timer 설정
* 엔코더 속도 계산
* MATLAB System Identification
* PI Controller 설계
* Digital PI(Tustin) 구현
* Kalman Filter 구현
* 실험 결과 및 제어 성능 분석

📁 **docs/Report.pdf**

