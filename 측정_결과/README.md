# 측정 결과 (PuTTY 원본 로그)

파일 이름 = `번호_구조_MEASURE모드_날짜.txt`. 번호 01 · 02 · 03 = 구조 ① · ② · ③.
결과 요약 · 비교표는 각 구조 폴더 md 와 `실험_보완사항.md` 에 있고, 여기는 원본만 둔다.

| 파일 | 구조 | 모드 | 측정 항목 | 조건 |
|---|---|---|---|---|
| `01_순차구조_MEASURE1_2026-11-26.txt` | ① 순차 루프 | `MEASURE 1`, 100회 | R1 ~ R5 | 버튼 위상 고정 (fire sync, `FIRE_ASYNC` 이전 코드). 85 ~ 87, 94 ~ 95회는 초음파에 손이 닿아 집계 제외 |
| `02_인터럽트구조_MEASURE1_2026-12-02.txt` | ② 인터럽트 | `MEASURE 1`, 100회 | R1 ~ R5 | fire sync |
| `03_RTOS구조_MEASURE1_2026-12-04.txt` | ③ FreeRTOS | `MEASURE 1`, 100회 | R1 ~ R5, M2, M3 | fire sync, `M1_CYCLES 2962` |
| `03_RTOS구조_MEASURE2_M1_2026-12-04.txt` | ③ FreeRTOS | `MEASURE 2` | M1 문맥 전환 (10000회 × 2) | 세마포어 give/take 포함 |

앞으로 추가할 로그 (실험_보완사항.md 3절) : `FIRE_ASYNC 1` 재측정 → `..._MEASURE1_async_날짜.txt`, OLED 부하 → `..._MEASURE1_oled_날짜.txt`, M4 → `03_RTOS구조_MEASURE1_dummy3_날짜.txt` 처럼 조건을 이름에 붙인다.
