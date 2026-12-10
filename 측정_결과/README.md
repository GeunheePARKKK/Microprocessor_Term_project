# 측정 결과 (PuTTY 원본 로그)

파일 이름 = `번호_구조_MEASURE모드_조건_날짜.txt`. 번호 01 · 02 · 03 = 구조 ① · ② · ③.
결과 요약 · 비교표는 각 구조 폴더 md 와 `실험_보완사항.md` 에 있고, 여기는 원본만 둔다.

## 1. 측정 계획 (6회)

배선 공통 : OLED 2가닥(PTA2, PTA3) 꽂음, PTC8 의 SW1 선 빼고 PTE16 ↔ PTC8 점퍼, 키패드 없어도 됨, 초음파에 손 대지 말 것.
각 프로젝트 `src` 에는 그 구조 폴더의 `.c/.h` 전부 (RTOS 는 `FreeRTOSConfig.h` 포함). 바꾸는 것은 `main.c` 두 줄만, 나머지 스위치(`USE_OLED 1`, `FIRE_ASYNC 1`, `N_RUNS 100`)는 기본값.
PuTTY 첫 줄 `fire async, oled load 0` / `oled load 1` 로 설정 확인. 100회 자동.

| 순서 | 프로젝트 | `main.c` 줄 | `MEASURE` / `LOAD_OLED` | 저장 이름 | 상태 |
|---|---|---|---|---|---|
| 1 | 순차구조 | 36 / 63 | 1 / 0 | `01_순차구조_MEASURE1_async_12-xx.txt` | [ ] |
| 2 | 순차구조 | 36 / 63 | 1 / 1 | `01_순차구조_MEASURE1_oled_12-xx.txt` | [ ] |
| 3 | 인터럽트구조 | 21 / 47 | 1 / 0 | `02_인터럽트구조_MEASURE1_async_12-xx.txt` | [ ] |
| 4 | 인터럽트구조 | 21 / 47 | 1 / 1 | `02_인터럽트구조_MEASURE1_oled_12-xx.txt` | [ ] |
| 5 | RTOS구조 | 31 / 76 | 1 / 0 | `03_RTOS구조_MEASURE1_async_12-xx.txt` | [ ] |
| 6 | RTOS구조 | 31 / 76 | 1 / 1 | `03_RTOS구조_MEASURE1_oled_12-xx.txt` | [ ] |

1 · 3 · 5 = 비동기 버튼 기준값 (이전 로그는 버튼 위상 고정이라 대체). 2 · 4 · 6 = OLED 부하 (② 와 ③ 이 갈리는 실험).
끝나면 세 `main.c` 를 다시 0 / 0 으로.

선택 (RTOS구조만) : `DUMMY_TASKS 3`, `6` → `03_RTOS구조_MEASURE1_dummy3_12-xx.txt`, `..._dummy6_...`. `PRIO_MOTOR 1` 은 영상.

## 2. 보관 중인 로그

| 파일 | 구조 | 모드 | 측정 항목 | 조건 |
|---|---|---|---|---|
| `03_RTOS구조_MEASURE2_M1_2026-12-04.txt` | ③ FreeRTOS | `MEASURE 2` | M1 문맥 전환 (10000회 × 2) | 세마포어 give/take 포함. 위 6회에 M1 재측정은 없으므로 유지 |

이전 `MEASURE 1` 로그 3개 (11-26 ①, 12-02 ②, 12-04 ③, 모두 fire sync) 는 1절로 대체되어 삭제. git 이력 e3e27de 에 남아 있다.
