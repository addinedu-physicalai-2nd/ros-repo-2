# ros-repo-2
자율주행 프로젝트 2조 저장소. 핑키토랑

# 🍽️ 핑키토랑 (PinkyTorang)

**자율주행 로봇 3대가 한 팀으로 움직이는 레스토랑 서빙 · 안내 관제 시스템**

![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-22314E?logo=ros&logoColor=white)
![C++17](https://img.shields.io/badge/C++-17-00599C?logo=cplusplus&logoColor=white)
![Python](https://img.shields.io/badge/Python-3.12-3776AB?logo=python&logoColor=white)
![Nav2](https://img.shields.io/badge/Nav2-AMCL_·_RPP-0A7BBB)
![YOLOv8](https://img.shields.io/badge/YOLOv8n-custom-00FFFF)
![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-F58113)
![SQLite](https://img.shields.io/badge/SQLite-003B57?logo=sqlite&logoColor=white)

[[발표자료](https://docs.google.com/presentation/d/1HlKkLFiS-oykost9p5Qoy1QOoIDx2T1Yiw6V8xtc9EU)]

![전체 시스템 시연](./assets/demo_full_system.gif)

> 손님이 키오스크에서 자리를 고르면 입구 로봇이 안내하고, 테이블에서 주문하면 다른 로봇이 주방 픽업대에서 음식을 받아 서빙합니다.
> 세 대는 1차선 통로를 나눠 쓰고, **누가 · 어디로 · 언제 갈지는 C++ 관제 서버가 모두 정합니다.**

| 로봇 | 매장 | 노드 그래프 | 관제 서버 | 로봇 에이전트 | 단위 테스트 |
|:---:|:---:|:---:|:---:|:---:|:---:|
| Pinky Pro × 3 | 2.5 × 2.0 m | 노드 27 · 엣지 60 | C++17 약 5.2k줄 | Python 약 10k줄 | 168개 통과 (ROS 없이 실행) |

# 📚 목차

- [1. 프로젝트 개요](#1-프로젝트-개요)
- [2. 기술 스택](#2-기술-스택)
- [3. 시스템 설계](#3-시스템-설계)
- [4. 주요 기능](#4-주요-기능)
- [5. 통신 인터페이스](#5-통신-인터페이스)
- [6. 핵심 기술과 설계 선택](#6-핵심-기술과-설계-선택)
- [7. 기술적 문제 및 해결](#7-기술적-문제-및-해결)
- [8. 디지털 트윈 (Gazebo)](#8-디지털-트윈-gazebo)
- [9. 실행 방법](#9-실행-방법)
- [10. 한계와 다음 단계](#10-한계와-다음-단계)

---

# 1. 프로젝트 개요

> ⏰ 프로젝트 기간: 2026.10.21 ~ 2026.11.05 (Physical AI Engineer 부트캠프 Project 3, ROS 2 자율주행)

## 문제

서빙 로봇은 서빙만, 안내 로봇은 안내만 하는 것이 보통입니다. 좁은 매장에 로봇을 여러 대 넣으면 세 가지 문제가 생깁니다.

| 문제 | 핑키토랑의 답 |
|---|---|
| **길이 막힌다** — 1차선 통로에서 마주치면 둘 다 멈춤 | 노드 · 엣지 **잠금(lock)** 으로 서버가 교통 정리, 교착이면 우회 · 비켜 주기 |
| **할 일이 계속 바뀐다** — 한가하면 안내, 만석이면 서빙 | 테이블 상태에 따라 서버가 **로봇 역할을 실시간으로 바꿈** (만석이면 3대 모두 서빙) |
| **정확히 서야 한다** — 픽업대 · 도크 · 테이블에 cm 단위 | Nav2는 근처까지, 마지막은 **마커 · LiDAR 벽 · 바닥 IR** 로 정밀 정차 |

## 설계 원칙: 판단은 서버, 주행은 로봇

- **서버**는 노드 그래프를 들고 작업 배정 · 경로 · 잠금 · 타이머 · LCD 문구를 모두 정합니다.
- **로봇**은 노드 그래프를 모릅니다. 받은 노드까지만 달리고, 노드마다 도착을 보고하고, 정확히 섭니다.
- 그래서 로봇을 늘려도 로봇 코드는 그대로이고, `ROS_DOMAIN_ID`와 `robot_id`만 다릅니다.

## 팀 구성

| 이름 | 담당 |
|---|---|
| **문상민** (팀장) | 시스템 설계 · 관제 서버(main_service, C++) 구축 · fleet_msgs 인터페이스 · 시스템 통합 · 관제 GUI |
| 구본학 | 안내 주행 · 장애물 회피 · 손님 인식 |
| 이준엽 | D1~D3 도킹 · 언도킹 · 주방 통로 후진 주행 · 입구 통로 로직 · 주방 GUI |
| 홍유수 | 테이블 도킹 · 테이블 정지선 정차 |

---

# 2. 기술 스택

| 구분 | 사용 기술 |
|---|---|
| 로봇 | Pinky Pro (Raspberry Pi 5) · LiDAR · 카메라 · 바닥 IR 3개 · LCD |
| ROS | ROS 2 Jazzy · Nav2 (AMCL · RPP) · `domain_bridge` · 커스텀 메시지 `fleet_msgs` |
| 관제 서버 | C++17 · rclcpp · Crow (HTTP · WebSocket) · yaml-cpp · SQLite3 |
| 로봇 에이전트 | Python · rclpy · OpenCV (마커) · YOLOv8n (매장 데이터로 직접 학습) |
| 웹 UI | HTML · CSS · JavaScript (매장 관제 · 입구 키오스크 · 고객 주문) |
| 시뮬레이션 | Gazebo Harmonic (실제 매장을 옮긴 디지털 트윈) |
| 협업 | GitHub · Confluence |

---

# 3. 시스템 설계

## 시스템 아키텍처

![시스템 아키텍처](./assets/system_architecture.png)

| 계층 | 구성 | 연결 |
|---|---|---|
| **Interface** | 고객 테이블 UI(QR) · 매장 관리 UI · 입구 키오스크 | HTTP · WebSocket `:8080` |
| **Service** | 관제 서버(프로세스 하나) + SQLite + `domain_bridge` | ROS 2 도메인 50 |
| **HW** | Pinky × 3: Fleet Agent · Nav2 · Docking · Detect | ROS 2 도메인 51 ~ 53 |

- 로봇마다 **도메인을 나눴습니다.** 로봇 3대의 Nav2 · tf · LiDAR 토픽이 한 도메인에 섞이면 네트워크가 무거워지기 때문입니다.
  `domain_bridge`가 fleet 토픽만 골라 서버 쪽에 `/pinkyN/fleet/*` 이름으로 넘겨 줍니다.

## 관제 서버 (main_service, C++)

스레드 3개(0.1초 tick · ROS spin · HTTP/WS)가 **mutex 하나로 보호되는 TaskManager** 를 부르는 구조입니다.

```
 [고객 UI] [매장 UI] [키오스크]                [pinky1 ~ 3]
        │ HTTP / WS                           │ ROS 2 (fleet_msgs)
 ClientLinkManager                     FleetLinkManager (또는 SimFleet)
        └──────────────┐          ┌──────────┘
                       ▼          ▼
 ┌──────────────── TaskManager (작업 상태기계) ────────────────┐
 │  DispatchManager (누가 할지)      TrafficManager (길 · 잠금 · Move) │
 └──────────────┬──────────────────────────────┬──────────────┘
            MapManager (노드 그래프 · 다익스트라)    DBManager (SQLite)
```

| 모듈 | 역할 |
|---|---|
| `TaskManager` | 서빙 · 안내 작업 상태기계. 상태가 바뀔 때마다 `afterChange()`에서 재배정 · 대기 배치 · 만석 운영 |
| `DispatchManager` | 픽업까지 **실제 경로가 가장 짧은 로봇** 선택, 빈 도크 고르기 |
| `TrafficManager` | 앞 2칸만 잠그고 Move 발행, 우회 · 교착 처리, 전진/후진 구간마다 Move 나누기 |
| `MapManager` | 노드 그래프 로드 · 검증, 다익스트라 최단 경로 (뺄 노드 목록 반영) |
| `FleetLinkManager` | 로봇별 `move · control · display` 발행, `state · event` 구독, 3초 무응답이면 통신 끊김 |
| `ClientLinkManager` | REST `/api/*`, WebSocket `/ws/store` · `/ws/customer`, 웹 파일 제공 |
| `SimFleet` | ROS 없이 가상 로봇 3대 (UI · 관제 로직 검증용, 배속 실행) |
| `DBManager` | 작업 · 이력 · 테이블 상태 기록, **재시작 때 상태 복구** |

## 로봇 쪽 (fleet_agent, Python)

| 노드 | 하는 일 |
|---|---|
| `fleet_agent` | Move를 StepQueue에 쌓고 노드 하나씩 Nav2로 주행, 후진 · 회전은 `/cmd_vel` 직접, 노드마다 `NODE_REACHED` |
| `docking` | 정밀 정차 (마커 · LiDAR 벽 · 바닥 IR 테이프), 결과는 `~/dock_logs/summary.csv`에 매번 기록 |
| `obstacle` | 진행 방향 LiDAR 부채꼴로 막힘 판단 |
| `guide` | YOLO로 안내 손님 확인 · 앞 사람 확인, 도착 효과(LCD · LED · 부저) |
| `camera_node` | 카메라를 혼자 열고 발행 → 나머지는 구독만 (장치 충돌 방지) |

## 노드 맵

![노드 맵](./assets/node_map.png)

- SLAM 맵(2.5 cm) 위에 길을 **노드**로 깔았습니다. 이름은 하는 일 기준: `N` 길 · `T` 테이블 · `P` 픽업 · `D` 도킹.
- **홀**: 양방향 1차선 격자. 교차점마다 잠금.
- **주방 통로**: `N13 → N14 → N15 → N16 → P2 → P1 → N4` 일방통행, `N14 ~ P1`은 **후진**(바구니가 로봇 뒤에 있어 뒤를 픽업대에 넣어야 함).
- **도킹**: 입구 D1(안내 로봇 대기) · 주방 D2 · D3(서빙 로봇 대기). 후진 진입 · 전진 출차.
- 로봇은 몸체 12 cm + 바구니 9 cm = **길이 21 cm, 회전 지름 약 31 cm**라 1차선에서 돌 자리가 빠듯합니다. footprint에 바구니를 넣고, 크게 돌기 전 12 cm 후진합니다.

## 작업 흐름

```mermaid
stateDiagram-v2
    direction LR
    state "서빙" as S {
        COOKING --> WAITING: 조리 완료
        WAITING --> ASSIGNED: 로봇 배정
        ASSIGNED --> TO_PICKUP
        TO_PICKUP --> AT_PICKUP
        AT_PICKUP --> TO_TABLE: 적재 완료
        TO_TABLE --> AT_TABLE
        AT_TABLE --> TO_DOCK: 수령 / 30초
        TO_DOCK --> DONE
    }
```

```mermaid
stateDiagram-v2
    direction LR
    state "안내" as G {
        [*] --> WAITING: 키오스크에서 테이블 선택
        WAITING --> ASSIGNED: 입구 로봇
        ASSIGNED --> TO_TABLE: 손님 확인(YOLO)
        TO_TABLE --> AT_TABLE
        AT_TABLE --> TO_DOCK: 착석 / 15초
        TO_DOCK --> DONE
    }
```

테이블은 `FREE → RESERVED(키오스크에서 고름) → OCCUPIED(착석) → FREE(직원 정리 완료)` 로 관리합니다.

<details>
<summary>로봇 상태 다이어그램</summary>

![로봇 상태 다이어그램](./assets/robot_state_diagram.png)

</details>

## 데이터베이스

**판단은 메모리, DB는 기록과 복구용**입니다. 실시간 판단은 TaskManager가 들고 있는 상태로 하고, DB는 같은 프로세스 안의 SQLite에 남깁니다.
메뉴 · 테이블 배치 · 노드 그래프는 yaml 설정으로 관리합니다.

| 테이블 | 내용 |
|---|---|
| `tasks` | 작업 종류(SERVE / GUIDE) · 테이블 · 주문 · 단계 · 로봇 · 품목 |
| `history` | 작업 · 주문 · 알림 · 교통 이력 (매장 화면에서 조회 · CSV 내보내기) |
| `table_state` | 테이블 상태. 재시작 때 `OCCUPIED`만 유지하고 안내 중이던 자리는 풀어 줌 |

<details>
<summary>초기 설계 ERD (구현에서는 위 3개 테이블로 단순화)</summary>

![초기 설계 ERD](./assets/erd_design.png)

</details>

---

# 4. 주요 기능

## 안내 · 서빙: 입구부터 수령까지

![안내 · 서빙 시연](./assets/demo_guide_serve.gif)

1. 키오스크에서 테이블 선택 → 입구 로봇이 카메라(YOLO)로 손님을 확인하고 출발
2. 테이블 화면(QR)에서 주문 → 조리 완료 시 **픽업대까지 가장 가까운 로봇** 배정
3. 주방 통로를 후진으로 올라가 픽업대에 바구니를 넣고, 적재 완료 후 테이블로
4. LCD 30초 카운트다운 · 손님 '수령 완료' 또는 시간 초과 → 빈 도크로 복귀
5. 같은 테이블 주문은 한 로봇이 **최대 3건까지 묶어서** 배달

## 교통 관제 · 장애물: 세 대가 1차선을 나눠 쓴다

![장애물 대응 시연](./assets/demo_obstacle.gif)

- 앞 2칸만 잠그고 거기까지만 이동, 지나간 칸은 풀고 다음 칸을 이어 붙임
- 앞 로봇이 서 있으면 바로 우회, 움직이는 중이면 우회가 **+1 m 이하**일 때만, 아니면 **8초** 기다린 뒤 우회
- 서로 기다리는 교착이면 바로 우회, 길이 없으면 한 대가 옆 칸으로 비켜 줌
- 장애물: 정지 → 3초 뒤 LCD '지나갈게요' → 10초 안 비키면 서버가 그 노드를 빼고 새 길. 멈춘 순간 카메라 사진이 관제 화면에 뜸

## 화면

| 매장 관제 `/store` | 입구 키오스크 `/kiosk` | 고객 주문 `/c?table=T2` |
|:---:|:---:|:---:|
| <img src="./assets/ui_store.png" width="420"> | <img src="./assets/ui_kiosk.png" width="300"> | <img src="./assets/ui_customer.png" width="150"> |
| 로봇 위치 · 잠근 노드 · 경로, 확인 버튼, 전체 정지 | 빈자리 배치도에서 직접 선택 (7인치 1024×600) | 메뉴 주문 · 진행 상태 · 수령 확인 |

> 화면 캡처는 가상 로봇(`main_service_sim`)으로 서버를 띄워 찍었습니다.

---

# 5. 통신 인터페이스

## 구간별 프로토콜

| 구간 | 방식 | 내용 |
|---|---|---|
| 웹 화면 ↔ 서버 | HTTP `/api/*` | 주문 · 안내 요청 · 확인 버튼 · 로봇 제어 |
| 서버 → 매장 · 고객 화면 | WebSocket `/ws/store` · `/ws/customer` | 로봇 · 작업 · 테이블 스냅샷 실시간 |
| 서버 ↔ DB | SQLite (같은 프로세스) | 작업 · 이력 · 테이블 상태 |
| 서버 ↔ 브리지 | ROS 2 도메인 50 | `/pinkyN/fleet/*` |
| 브리지 ↔ 로봇 | ROS 2 도메인 51 ~ 53 | `/fleet/*` (fleet 토픽만 통과) |

## fleet_msgs (서버 ↔ 로봇 규약)

| 토픽 | 방향 | 내용 | QoS |
|---|---|---|---|
| `fleet/move` | 서버 → 로봇 | 갈 노드들 · 전진/후진 · 교체(REPLACE)/이어 붙이기(APPEND) · 최종 도착지 · 안내 여부 | Reliable |
| `fleet/control` | 서버 → 로봇 | 정지 · 재개 · 취소 · 위치 맞추기 | Reliable |
| `fleet/display` | 서버 → 로봇 | LCD 문구 · 카운트다운 | Reliable · Transient Local |
| `fleet/state` | 로봇 → 서버 | 위치 · 상태 · 배터리 (5 Hz) | Best Effort |
| `fleet/event` | 로봇 → 서버 | 노드 도착 · 완료 · 실패 · 막힘 · 도킹 | Reliable |

```mermaid
sequenceDiagram
    participant S as 관제 서버
    participant R as pinky1
    S->>R: Move(REPLACE, FORWARD, [N1, N2])
    R-->>S: NODE_REACHED N1
    Note over S: 지난 칸 풀고 다음 칸 잠금
    S->>R: Move(APPEND, FORWARD, [N5])
    R-->>S: NODE_REACHED ... N14
    S->>R: Move(APPEND, REVERSE, [N15])
    Note over R: N14에서 멈춰 돌고 후진
    R-->>S: NODE_REACHED N15 · N16 · P2
    R-->>S: CMD_DONE P1 (정밀 정차 끝)
    S->>R: Display("음식을 올려 주세요")
```

전체 규약 · 서버 규칙 · 로봇 규칙은 [`fleet_msgs/README.md`](./ros_ws/src/fleet_msgs/README.md), HTTP API 목록은 [`main_service/README.md`](./ros_ws/src/main_service/README.md)에 있습니다.

---

# 6. 핵심 기술과 설계 선택

## 1) 교통 관제: 잠근 칸까지만 보낸다

- Move는 **항상 잠금을 잡은 노드에서 끝납니다.** 다음 칸을 못 잡으면 명령을 늘리지 않으므로 로봇은 자연스럽게 기다립니다.
- 노드뿐 아니라 그 칸으로 가는 **엣지도 같이 잠가** 마주 오는 로봇이 같은 길에 들어오지 못하게 했습니다.
- 잠금 해제는 로봇이 **다음 노드에 도착했을 때** 합니다. 로봇 길이(21 cm) 때문에 노드에 닿은 순간에는 몸이 아직 걸쳐 있기 때문입니다.
- 테이블에 들어갈 때는 나갈 반대편 칸도 함께 잠가, 나가는 로봇과 들어오는 로봇의 교착을 막았습니다.

## 2) 경로: 왜 다익스트라인가

| 알고리즘 | 판단 |
|---|---|
| BFS | ✕ 칸 수만 세서 노드 간 거리가 다르면 최단이 아님 |
| **다익스트라** | ✓ **채택.** 거리(m) 기준, 막힌 · 잠긴 노드를 뺄 목록에 넣고 매번 다시 계산해도 27노드라 충분히 빠름 |
| A\* | △ 결과가 같고 이 규모에서는 이점이 거의 없음 |
| 플로이드-워셜 | ✕ 뺄 목록이 매번 바뀌어 미리 계산이 무의미 |
| D\* Lite · MAPF | ✕ 로봇 도착 시간 예측이 부정확해 시간 예약이 과함 |

**길은 다익스트라로 구하고, 시간 충돌은 노드 잠금으로 막습니다.** 같은 거리값을 로봇 배정과 우회 판단(+1 m)에도 씁니다.

> 예: pinky1 도킹 복귀 `N4 → D3` 기본 경로 2.29 m. pinky2가 N7을 잠그고 있어 빼고 다시 계산하면 4.15 m(+1.86 m) → 바로 돌지 않고 대기 → 8초가 지나도 안 풀려 우회.

## 3) 작업 배정: 상황에 따라 역할을 바꾼다

| 규칙 | 값 |
|---|---|
| 서빙 로봇 | 픽업대까지 **경로가 가장 짧은 로봇** (입구 대기 로봇은 +1.5 m 불리하게) |
| 입구 대기 | 빈자리 있으면 1대 안내 대기, **만석이면 0대 → 3대 모두 서빙** |
| 같은 테이블 묶음 | 최대 3건, 적재 전이면 나중 주문도 끼워 넣음 |
| 고장 · 통신 끊김 | 10초 넘으면 적재 전 작업은 다른 로봇에 재배정, 적재 후는 직원 호출 |
| 배터리 | 작업 끝날 때 30% 미만이면 배정 제외 |
| 이어받기 | 도크로 돌아가는 로봇도 새 서빙을 바로 받음 |

## 4) 정밀 정차: Nav2는 근처까지, 마지막 몇 cm는 센서로

| 자리 | 방법 |
|---|---|
| D1 입구 도크 | 마커 두 개의 교점에서 돌고 법선을 따라 후진 주차 |
| N14 통로 입구 | 마커 4 → 우 90° → 마커 5로 후진 축 정렬 |
| N14 → P1 주방 통로 | LiDAR로 양옆 벽과 평행하게 후진, **바닥 가로선을 밟을 때마다 노드 도착 보고** (서지 않고 이어 달림) |
| P1 픽업대 | E자 바닥 테이프를 IR 3개로 읽어 바구니를 픽업대에 넣음 |
| D2 · D3 주방 도크 | 도크 마커로 줄 자세를 맞추고 후면 주차, LiDAR 스캔 정합으로 보정 |
| T1 ~ T6 테이블 | 테이블 다리 마커로 차선 복원 → 차선에 올라타 → 바닥 정지선에서 정차 |

정밀 동작마다 결과 · 소요 시간 · 실패 이유를 `summary.csv`에 남겨 로그를 보고 튜닝했습니다.

## 5) 사람 인식: 우리 매장 전용 YOLO

- 로봇 카메라 녹화 → 프레임 추출 → labelme 라벨링 → **YOLOv8n 학습** → 로봇 3대 배포
- 클래스 3개: `toy_person`(레고 손님) · `table` · `pinky`
- 용도별 기준: 손님 찾기는 너그럽게(0.5), 주행 중 멈춤은 깐깐하게(0.7)
- 확인이 필요할 때만 추론해 주행을 막지 않음. 30초 안에 손님을 못 찾으면 안내 실패 → 예약 해제 → 도크 복귀

---

# 7. 기술적 문제 및 해결

## 1) 레고 손님을 밀고 지나감

**문제**: 장애물 감지를 LiDAR로만 했더니 레고 손님을 그대로 밀고 지나갔습니다.

**원인**: 손님 인형이 LiDAR 스캔 높이보다 낮아 아예 보이지 않았습니다.

**해결**: 앞으로 가는 동안 카메라(YOLO)로 바로 앞 사람을 확인해 멈추게 했습니다. 사람이면 우회하지 않고 '지나갈게요'를 띄우며 기다립니다.

## 2) 같은 기록인데 로봇마다 정차 위치가 어긋남

**문제**: pinky1로 기록한 도킹 목표를 다른 로봇이 쓰면 옆으로 비껴 섰습니다.

**원인**: 카메라가 로봇마다 조금씩 돌아가 달려 있었습니다. pinky3은 **+4.58°** 로, 0.36 m 거리에서 약 **2.5 cm** 차이입니다. 초점거리도 로봇마다 달라(513 ~ 532 px) 3% 오차면 30 cm에서 9 mm가 틀립니다.

**해결**: odom 10 cm 이동 대비 카메라 거리 변화로 초점거리를, 15 · 30 cm 지그로 장착 오프셋(dy · dyaw)을 로봇마다 재서 `records/cam/<hostname>.json`에 저장했습니다. 모든 마커 측정을 기준 로봇 값으로 바꿔 주므로 **기록 하나를 세 대가 같이 씁니다.**

## 3) 바닥 선을 잘못 읽음

**문제**: 주방 통로에서 없는 선을 선으로 인식해 엉뚱한 노드 도착을 보고했습니다.

**원인**: 테이프 가장자리에서 값이 깜빡이고, 통로 바닥이 약 20 cm마다 한 번씩 3개 센서 모두 ~3500으로 튀었습니다. 배터리가 낮을 때 더 심했습니다.

**해결**: 검정 기준을 3800으로 올리고, **센서 조건이 연속으로 맞을 때만** 선으로 봤습니다. 예상 거리의 절반도 안 갔는데 나온 선은 무시하고, 예상 + 10 cm까지 안 나오면 거리로 노드를 칩니다.

## 4) 테이블에서 정지선을 놓쳐 실패

**문제**: 정렬 시작부터 센 두 번째 선에서 서게 했더니, 첫 선을 놓치면 끝까지 가서 실패했습니다.

**원인**: 첫 선이 노드 바로 앞이라 비스듬히 0.08 m/s로 지나가면 IR에 2 ~ 3프레임밖에 안 잡혔습니다.

**해결**: 선 간격이 25 cm로 고정인 점을 이용해, 정렬 끝 15 cm까지의 선은 무시하고 **그 뒤 처음 밟는 선에서 정차**하도록 바꿨습니다. 시작선을 놓쳐도, 정렬 중에 밟아도 정지선에서 섭니다.

## 5) 180° 회전할 때 좌우로 흔들림

**문제**: 제자리에서 반 바퀴 돌 때 로봇이 좌우로 왔다 갔다 했습니다.

**원인**: 목표와의 각도 오차가 ±180° 근처에서 부호가 뒤집혀 회전 방향이 매 순간 바뀌었습니다.

**해결**: 회전을 시작할 때 정한 방향으로만 돌도록 고정했습니다.

## 6) 관제 서버 교착 (C++ 멀티스레드)

**문제**: 로봇 이벤트와 웹 요청이 겹치면 서버가 멈출 수 있는 구조였습니다.

**원인**: TaskManager는 자기 mutex를 쥔 채로 Link의 `sendMove` · `pushSnapshot`을 부르는데, Link가 자기 mutex를 쥔 채로 TaskManager를 부르면 서로 기다립니다.

**해결**: **자물쇠 순서를 한 방향으로 고정**했습니다. FleetLink · SimFleet은 자기 자물쇠 안에서 이벤트를 모으기만 하고, 자물쇠를 푼 뒤 TaskManager를 부릅니다.

## 7) 시뮬레이션에서 Move가 계속 취소됨

**문제**: Gazebo에서 로봇이 출발했다 멈췄다를 반복했습니다.

**원인**: 서버는 `fleet/state`를 벽시계 3초로 감시하는데, 로봇이 sim 시간을 쓰면 시뮬이 느릴 때 state가 늦어져 통신 끊김 → Move 재전송 → Nav2 목표 취소가 반복됐습니다. 또 Gazebo LiDAR는 0°가 로봇 뒤라 뒤의 바구니를 앞 장애물로 봤습니다.

**해결**: 시뮬 전용 설정에서 fleet_agent는 `use_sim_time: false`, `scan_yaw_offset: π` 로 맞췄습니다.

## 개선 결과

| 대상 | 개선 | 효과 |
|---|---|---|
| 픽업 | 통로 내내 저속 → 픽업대 앞 마지막 10 cm만 감속 | P2 → P1 약 9초 → 약 6초 **(-35%)** |
| D1 언도킹 | 멈춰서 재는 횟수 2 ~ 3번 → 1번 | 출차 시간 단축 |
| D2 · D3 도킹 | 칸 LiDAR 스캔 정합 추가 | 사람 · 물건이 있어도 정확도 유지 |
| 대기 배치 | 만석 · 자리 남에 따라 입구 · 주방 대기 로봇을 바로 재배치 | 만석 시 3대 모두 서빙 |

---

# 8. 디지털 트윈 (Gazebo)

<img src="./ros_ws/src/pinkytorang_gz/docs/gazebo_persp.png" width="640">

- 실제 매장의 SLAM 맵(2.5 cm)을 벽 박스로, 실제 테이블 도면(STL)을 모델로 옮겼습니다. **Gazebo world 프레임 = map 프레임**이라 노드 좌표를 그대로 씁니다.
- 로봇마다 도메인(51 ~ 53)을 나눈 구조도 실제와 같아서, **관제 서버를 바꾸지 않고** 시뮬 로봇 3대에 붙일 수 있습니다.
- 정밀 정차(마커)는 시뮬에 없어 도크 진입 마지막 단계는 실제 로봇에서만 검증했습니다. 자세한 내용은 [`pinkytorang_gz/README.md`](./ros_ws/src/pinkytorang_gz/README.md)

---

# 9. 실행 방법

## 폴더 구조

```
ros-repo-2/
├── ros_ws/                     ROS 2 워크스페이스 (여기서 colcon build)
│   └── src/
│       ├── fleet_msgs/         서버 ↔ 로봇 메시지 · 노드 그래프 · 맵 · domain_bridge 설정
│       ├── main_service/       관제 서버 (C++17, 패키지 pinkytorang_main)
│       ├── fleet_agent/        로봇 에이전트 (Python) · 정밀 정차 · 손님 인식 · 테스트
│       └── pinkytorang_gz/     Gazebo 디지털 트윈
├── web/                        매장 관제 · 입구 키오스크 · 고객 주문 UI (서버가 제공)
└── assets/                     README 이미지 · GIF
```

## 로봇 없이 관제 서버 · UI 확인 (가상 로봇)

```bash
sudo apt install -y libasio-dev libyaml-cpp-dev libsqlite3-dev
cd ~/ros-repo-2/ros_ws
colcon build --packages-select fleet_msgs pinkytorang_main && source install/setup.bash
ros2 run pinkytorang_main main_service_sim src/main_service/config/main_service.yaml 2   # 2배속
```

## 실제 로봇

```bash
# 빌드 (서버 PC: fleet_msgs pinkytorang_main / 로봇: --packages-up-to fleet_agent)
cd ~/ros-repo-2/ros_ws && colcon build && source install/setup.bash

# 서버 PC (ROS_DOMAIN_ID=50): 브릿지 + 서버 + 시작 전 위치 맞추기
ros2 launch src/main_service/launch/system.launch.xml            # pinky3:=false · config:=main_service_test.yaml · localize:=false

# 로봇 (ROS_DOMAIN_ID=51/52/53, 도크에 올려 두고)
ros2 launch fleet_agent robot_system.launch.xml robot_id:=$(hostname) start_node:=D1 use_docking:=true use_guide:=true \
  precision_stops:=$(ros2 pkg prefix fleet_msgs)/share/fleet_msgs/docs/precision_stops.yaml
```

화면: `http://<서버IP>:8080/store` 매장 · `/kiosk` 입구 · `/c?table=T1` 고객

## 테스트 (ROS 없이)

```bash
cd ros_ws/src/fleet_agent && python3 -m pytest test/
```

---

# 10. 한계와 다음 단계

| 현재 한계 | 다음 단계 |
|---|---|
| 바구니에 음식이 실렸는지 모름 (직원 버튼 · 시간 초과에 의존) | 바구니 센서로 적재 · 수령 자동 확인 |
| 도크에서 충전된다고 가정 (배터리는 모니터링만) | 충전 도킹: 배터리가 낮으면 스스로 충전 자리로 |
| 만석이면 키오스크에 '빈자리 없음'만 표시 | 빈자리 대기열: 순서를 받고 자리가 나면 차례로 안내 |
| YOLO 학습 데이터가 한 매장 · 한 조명 | 조명 · 각도 · 거리가 다른 장면을 더 학습 |
| 교통은 노드 잠금 + 대기 · 우회 (시간 예약 없음) | 로봇 수가 늘면 Open-RMF 수준의 시간 기반 예약 검토 |
