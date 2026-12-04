# Microprocessor Term Project : 스마트 주차 차단기 (베어메탈 vs FreeRTOS)

경북대학교 전자공학부 마이크로프로세서 설계실험 텀프로젝트. S32K144 EVB + 입출력 실험 키트, C 베어메탈 (S32DS).

| 경로 | 내용 |
|---|---|
| `텀프로젝트_스마트주차차단기_베어메탈_vs_RTOS_계획.md` | 전체 계획 : 시스템 시나리오, 핀 배치, ① 순차 루프 / ② 인터럽트 / ③ FreeRTOS 구조, 측정 항목(M1~M4, R1~R7), 일정 |
| `주1_부품테스트/결선표_및_테스트순서.md` | 확정 결선표 (키트 헤더 ↔ EVB 핀), 테스트 순서, 통과 기준 |
| `주1_부품테스트/tp_board.h`, `tp_board.c` | 보드 공통 코드 : PORT 설정, LPIT 딜레이, DWT 사이클 카운터, FND, 키패드, UART, 스텝모터, 초음파 |
| `주1_부품테스트/main_test_all.c` | 주 1 통합 테스트 (키패드 · FND · 부저 · LED · 스위치 · 스텝모터 · 초음파) |
| `주1_부품테스트/main_test1~5_*.c` | 부품별 단독 테스트 : 1 스텝모터만, 2 초음파만(+LED0), 3 UART·DWT(배선 없음), 4 FND·키패드·SW·LED·부저, 5 OLED 만 |
| `주1_부품테스트/oled.h`, `oled.c` | 키트 OLED(SSD1306, I2C) 드라이버 (LPI2C0, PTA2 SDA / PTA3 SCL). 글자, 2 배 글자, 프레임버퍼 그림 |
| `주2·3·4/oled_ui.c`, `oled_ui.h` | OLED 화면 : 대기(남은 자리 · 거리) → 차 번호 입력 → 요금 → 차단봉 애니메이션 → 자리 변화 |
| `주2_시스템_1차완성/main.c` | ① 순차 루프 구조의 시스템 전체 (시나리오 1~7 상태기계) + `MEASURE 1` 스트레스 측정 (R1~R5 를 UART 로 출력) |
| `주2_시스템_1차완성/결선표_및_동작설명.md` | 주 2 결선(29 + 측정 점퍼 1 + OLED 2), 상태표, 측정 절차, 결과표 틀 |
| `주3_인터럽트구조/main.c`, `tp_board.c/.h` | ② 인터럽트 베어메탈 (LPIT 1 ms + PORTC 인터럽트, 비블로킹 UART) + `MEASURE 1`. tp_board 는 인터럽트용 새 버전 |
| `주2·3·4/parking.c`, `parking.h` | 세 구조 공통 : 등록 차량 4 대, 입차 / 출차 자동 구분(같은 번호 두 번째 = 출차), 주차 요금 계산 (시연용 1 초 = 10 분) |
| `주4_FreeRTOS/main.c`, `FreeRTOSConfig.h` | ③ FreeRTOS 태스크 7개 + `MEASURE 1` (R1~R5, M2, M3) / `MEASURE 2` (M1) / `DUMMY_TASKS` (M4). 커널 넣는 법은 폴더의 md |

S32DS 프로젝트에는 `tp_board.c/.h` + `clocks_and_modes.c/.h`(수업 제공) + `main_test*.c` 중 하나를 `main.c` 로 넣는다.
빌드용 코드의 주석은 ASCII 만 쓴다 (S32DS 기본 인코딩 MS949 에서 한글 주석이 깨짐).
