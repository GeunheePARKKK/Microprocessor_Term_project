// parking.h : registered cars, entry / exit decision and parking fee. same file in week2 / week3 / week4
//
//  entry / exit is decided by the number typed on the keypad :
//    not registered            -> wrong PIN
//    registered, not parked    -> ENTRY  (entry time stored when the car has passed the barrier)
//    registered, parked        -> EXIT   (fee shown, '#' = paid, barrier opens, record cleared when the car has passed)
//
//  pure logic, no hardware and no timing of its own : the caller passes "now" in ms.
//  demo time scale : 1 real second = PK_MIN_PER_SEC parking minutes, so a 10 s demo stay = 100 min.
#ifndef PARKING_H
#define PARKING_H

#include <stdint.h>

#define PK_N_CARS       4
#define PK_REG_LIST     { 1234, 5678, 1111, 2580 }

#define PK_MIN_PER_SEC  10          // demo time scale
#define PK_FREE_MIN     30          // first 30 min free
#define PK_UNIT_MIN     10          // then PK_UNIT_WON per started 10 min
#define PK_UNIT_WON     500
#define PK_MAX_WON      9900        // cap, also keeps the fee within 4 FND digits

int      pk_lookup(int pin);                            // index 0..PK_N_CARS-1, -1 = not registered
int      pk_is_parked(int idx);
void     pk_enter(int idx, uint32_t now_ms);            // car has passed in : mark parked, store entry time
uint32_t pk_minutes(int idx, uint32_t now_ms);          // parked time in (scaled) minutes
uint32_t pk_fee(uint32_t minutes);                      // won
void     pk_leave(int idx);                             // car has passed out : clear the record
int      pk_parked_count(void);

#endif
