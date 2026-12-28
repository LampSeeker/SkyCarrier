<div align="center">

# SkyCarrier

**Unreal Engine 5.8 · Seoul Air-Combat Carrier · HMARL Swarm & Formation Control**

서울 상공(Cesium 3D)에서 대형 공중 모함(아스널 버드)이 다중 드론 편대를 출격시키고, **계층형 다중 에이전트 강화학습(HMARL)**, **통신 단절·재합류**, **대형 선택·분산 측량**, **1:1 항모전**을 실험하는 시뮬레이터입니다.

| Swarm Launch (UE 5.8 · Seoul) | HMARL Tactical Policy & Intercept |
| :---: | :---: |
| ![Arsenal Bird launching 24 drones over Seoul](docs/media/takeoff.webp) | ![HMARL multi-agent interception over the Han River](docs/media/intercept.webp) |

*클릭하면 원본 크기로 확대됩니다 · 실시간 영상 & 관련 임베디드 요격 데모: [lampseeker.github.io](https://lampseeker.github.io/)*

</div>

---

## Key Features

- **HMARL 전술 정책 추론 (`F5` 디버그 토글)**: 기본 쇼케이스 HUD에서는 활성 에이전트·추론 주기(`0.6s / 1.7Hz`)와 상위 3개 활성 정책만 깔끔하게 표시하고, `F5`로 전체 내부 디버그 로그(교신·6DOF·경로 보정·예측 위험·사격 보류·이벤트 로그)를 즉시 토글합니다.
- **에이스컴뱃 드론 근접 추격 카메라 (`F6` / `F7`)**: `F6`으로 교전 중인 아군 요격 드론(`42 m` 후방·`9.5 m` 상방)을 추적하며, 격추 시 살아있는 다음 드론으로 자동 전환됩니다. `F7`로 모함 시점으로 복귀합니다.
- **통신 단절·재합류 편대 학습 (`-FormationLab -FormationOutage`)**: 동일 시드 512개 × 2조건(기본/확장)에서 통신 차단·복구 시 재합류와 장애물 여유를 비교합니다.
- **대형 선택·분산 측량 (`-FormationChoice`, `-SurveyTeam`)**: V자/일렬/횡렬 대형 전환, 카메라 고장 시 재배정, 통신 차단 유지 실험.
- **독립 빌드 & C++ 회귀 테스트 (`Tests/run.cmd`)**: `TargetInEKF` (`Source/ThirdParty/guidance/`) 및 `entt` (`Source/ThirdParty/entt/`) 내장, 외부 저장소 의존성 없음.

---

## Measured Results

### 편대 통신 단절·재합류 (시드 512개 × 2조건 = 1,024회)

| 정책 | 통과 횟수 | 평균 재합류 시간 | 최소 장애물 여유 |
| :--- | ---: | ---: | ---: |
| 기존 협동 정책 | 454 / 1,024 | 2.81초 | −49.52 m |
| 경고 기억·회피 규칙 적용 초기 정책 | 1,024 / 1,024 | 3.01초 | 20.51 m |
| 160세대 중 검증 손실 최저 (140세대) | 1,024 / 1,024 | 2.71초 | 17.62 m |

### 1:1 항모전 (`Tests/run.cmd`, 각 32게임)

- `Robust + rule pilot (cameras on)`: **승률 81%**, 패배 12%, 종료율 **100%**
- `Robust + rule pilot`: 승률 78%, 패배 15%
- `JointStack`: 승률 37%, 패배 50%

> 데이터: [holdout-episodes.csv](Tests/policies/formation/holdout-episodes.csv) · [resilient-train.csv](Tests/policies/formation/resilient-train.csv) · [정적 비교 리플레이](Tests/policies/formation/replay.html) · [대형 선택](Tests/FormationChoice.md) · [분산 측량](Tests/SurveyTeam.md)

---

## Quick Start

Windows, Unreal Engine 5.8, Visual Studio C++ 게임 개발 도구, Cesium for Unreal 플러그인이 필요합니다 (`Plugins/CesiumForUnreal/`는 `.gitignore` 대상).

```powershell
# 서울 상공 단일 모함 방어 (HMARL 쇼케이스 HUD)
.\Start-SkyCarrier-Hierarchy.cmd

# 1:1 항모전
.\Start-SkyCarrier-Hierarchy.cmd -Duel

# 기본 게임 / Fleet 모드
.\Start-SkyCarrier.cmd
.\Start-SkyCarrier-Fleet.cmd

# 편대 통신 단절 비교
.\Start-SkyCarrier.cmd -FormationLab -FormationOutage
```

### 조작 키

| 키 | 동작 |
| :--- | :--- |
| `Space` | 드론 추가 출격 (`FormationLab`: 일시정지/재개) |
| `T` | 적 웨이브 호출 |
| `H` | 모함 자동/수동 조종 전환 |
| `R` | 드론 귀환 (`FormationLab`: 즉시 재시작) |
| `F1` | 안내/도움말 토글 |
| `F5` | HMARL 전체 디버그 패널 토글 |
| `F6` / `F7` | 에이스컴뱃 드론 근접 추격 캠 / 모함 카메라 복귀 |

### 독립 C++ 테스트

```powershell
.\Tests\run.cmd
```

*(Unreal 실행 없이 `FlightModel`, `Tracker`, `Tactics`, `Commander`, `Duel`, `Formation`, `AuditMotion` 전 항목 검증)*

---

## Related Repository

- 임베디드 자율 드론 요격 코어 (`XIAO ESP32-S3` + `Grove Vision AI V2` + `OV5647 160°` + `Three.js / core.wasm`): [LampSeeker/TEST_Guidance](https://github.com/LampSeeker/TEST_Guidance)
