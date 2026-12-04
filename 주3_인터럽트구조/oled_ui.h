// oled_ui.h : OLED screens of the parking barrier (128 x 64). same file in week2 / week3 / week4
//
//  the main code fills a ui_view_t from its state and calls UI_show() often (every loop pass / every 20 ms).
//  UI_show() only sends what changed, so a call with nothing new costs no I2C traffic.
//
//  screens
//    UI_IDLE    : no car       big "FREE 12", "WAITING FOR CAR", distance
//    UI_INPUT   : car detected "CAR DETECTED", big car number being typed, free slots + distance
//    UI_FEE     : exit         car number, parked minutes, big fee, "# PAY  * CANCEL"
//    UI_BARRIER : after '#'    animation : barrier arm drawn at the motor angle (OPENING / OPEN / CLOSING / STOP)
//                              arm fully open : a car on the road, driven by the real sensor (gone_ms 0 -> pass_ms)
//                                IN  : front view, waits small in the distance, then comes closer and passes the camera
//                                OUT : rear view (lamps + plate), waits close, then drives away and gets smaller
//    (result)   : chosen here  for UI_RESULT_MS after the barrier has closed : WELCOME / GOOD BYE, "FREE 12 -> 11"
#ifndef OLED_UI_H
#define OLED_UI_H

#include <stdint.h>

enum { UI_IDLE, UI_INPUT, UI_FEE, UI_BARRIER };
enum { UI_OPENING, UI_OPEN, UI_CLOSING, UI_STOP };

typedef struct {
    int      screen;          // UI_IDLE .. UI_BARRIER
    int      phase;           // UI_BARRIER only : UI_OPENING .. UI_STOP
    int      slots;           // free slots
    int      car;             // 1 = something within the detect distance
    uint32_t dist_cm;         // 0 = no echo
    int      pin_val, pin_len;// number being typed (UI_INPUT)
    int      car_no;          // car being served (UI_FEE, UI_BARRIER)
    int      exiting;         // 1 = exit
    uint32_t fee_min, fee_won;
    int      pos, pos_max;    // motor position, 0 = closed, pos_max = open (UI_BARRIER)
    uint32_t gone_ms;         // UI_BARRIER / OPEN : how long the car has been out of sensor range (0 = still there)
    uint32_t pass_ms;         // the barrier closes when gone_ms reaches this (PASS_CLEAR_MS)
} ui_view_t;

#define UI_RESULT_MS    3000  // result screen after the barrier has closed
#define UI_ANIM_STEP    6     // arm redrawn every 6 degrees (16 frames for 90 deg)
#define UI_CAR_STEP     2     // car redrawn when its width changed by 2 px

void UI_reset(void);                                  // next UI_show redraws everything
void UI_show(const ui_view_t *v, uint32_t now_ms);

#endif
