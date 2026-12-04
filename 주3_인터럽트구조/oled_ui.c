// oled_ui.c : see oled_ui.h
//  text rows are 8 px (row 0..7, 21 small chars or 10 big chars per line).
//  the barrier screen keeps row 0 as text and draws rows 1..7 (y 8..63) from the frame buffer in oled.c
#include "oled_ui.h"
#include "oled.h"

#define UI_RESULT       4                 // internal screen after the barrier has closed

// barrier drawing (pixels)
#define PX              22                // pivot
#define PY              52
#define ARM_LEN         96
#define TOP_Y           9                 // arm is cut here so it never touches the text row
#define N_ANGLES        16                // 0, 6, 12 .. 90 degrees

static const int16_t SIN6[N_ANGLES] = {      // sin(6 k deg) x 1000
    0, 105, 208, 309, 407, 500, 588, 669, 743, 809, 866, 914, 951, 978, 995, 1000
};
#define PH_PASSING      4                 // shown instead of OPEN while the car drives through
static const char *PHASE_TXT[] = { "OPENING ", "OPEN    ", "CLOSING ", "STOP!   ", "PASSING " };

// car (side view, 28 x 13, facing right, bit c = column c). wheels stand on y 62, the ground line is y 63
#define CAR_W           28
#define CAR_H           13
#define CAR_Y           50
#define CAR_NONE        (-1000)           // not on the screen
static const uint32_t CAR_BMP[CAR_H] = {
    0x003FF80, 0x0040840, 0x0080820, 0x0100810, 0x7FFFFFC, 0x7FFFFFE, 0xFFFFFFF,
    0xFFFFFFF, 0xFE3FF1F, 0xFC9FE4F, 0x01C00E0, 0x01C00E0, 0x0080040
};

static int       cur = -1;                // screen on the display, -1 = unknown
static ui_view_t sh;                      // values on the display (-1 = must redraw)
static int       arm_k = -1, arm_x1 = 0;
static int       car_x = CAR_NONE, car_dir = 1;
static uint32_t  res_t0 = 0;
static int       res_car = 0, res_exit = 0, res_before = 0;
static uint32_t  res_won = 0;

// ---------------- helpers ----------------
static void fmt_uint(char *buf, uint32_t v, int width)     // right aligned in width chars
{
    int i = width;
    buf[i] = 0;
    do { buf[--i] = (char)('0' + v % 10); v /= 10; } while (v && i > 0);
    while (i > 0) buf[--i] = ' ';
}

static void put_dist(uint8_t row, uint8_t col, uint32_t d)
{
    if (d == 0 || d > 9999) OLED_puts(row, col, " ---");
    else                    OLED_put_uint(row, col, d, 4);
}

static void invalidate(void)
{
    sh.slots = -1; sh.dist_cm = 0xFFFFFFFFu; sh.pin_val = -1; sh.pin_len = -1;
    sh.car_no = -1; sh.exiting = -1; sh.fee_min = 0xFFFFFFFFu; sh.fee_won = 0xFFFFFFFFu;
    sh.phase = -1; arm_k = -1; car_x = CAR_NONE;
}

// ---------------- barrier arm ----------------
static void arm_end(int k, int *x1, int *y1, int *len)
{
    int s = SIN6[k], c = SIN6[N_ANGLES - 1 - k];
    *len = ARM_LEN;
    if (s > 0 && PY - *len * s / 1000 < TOP_Y) *len = (PY - TOP_Y) * 1000 / s;
    *x1 = PX + *len * c / 1000;
    *y1 = PY - *len * s / 1000;
}

static void arm_draw(int k, int on)
{
    int x1, y1, len, s = SIN6[k], c = SIN6[N_ANGLES - 1 - k];

    arm_end(k, &x1, &y1, &len);
    for (int t = -1; t <= 1; t++) {                         // 3 px thick
        int ox = (k >= N_ANGLES / 2) ? t : 0;               // steep arm : shift sideways
        int oy = (k >= N_ANGLES / 2) ? 0 : t;               // flat arm  : shift up / down
        OLED_fb_line(PX + ox, PY + oy, x1 + ox, y1 + oy, on);
    }
    if (on) {                                               // stripes : hollow centre every other 8 px
        for (int d = 10; d < len; d++) {
            if ((d / 8) & 1) OLED_fb_pixel(PX + d * c / 1000, PY - d * s / 1000, 0);
        }
    }
}

static void post_draw(void)
{
    OLED_fb_rect(PX - 4, PY - 3, PX + 4, 62, 1);            // post
    OLED_fb_rect(PX - 1, PY - 1, PX + 1, PY + 1, 0);        // pivot hole
}

static void arm_update(const ui_view_t *v)
{
    int k = (v->pos_max > 0) ? v->pos * (N_ANGLES - 1) / v->pos_max : 0;
    int x1, y1, len, xmax;

    if (k < 0) k = 0;
    if (k > N_ANGLES - 1) k = N_ANGLES - 1;
    if (k == arm_k) return;

    if (arm_k >= 0) arm_draw(arm_k, 0);                     // erase the old arm
    arm_draw(k, 1);
    post_draw();
    arm_end(k, &x1, &y1, &len);
    xmax = (arm_k >= 0 && arm_x1 > x1) ? arm_x1 : x1;
    OLED_fb_flush(1, 7, PX - 6, (uint8_t)(xmax + 2));       // only the columns the arm touched
    arm_k  = k;
    arm_x1 = x1;
}

// ---------------- car passing under the open barrier ----------------
static void car_draw(int x0, int dir)                   // dir +1 = facing right, -1 = mirrored
{
    for (int r = 0; r < CAR_H; r++) {
        for (int c = 0; c < CAR_W; c++) {
            if (CAR_BMP[r] & (1u << c)) OLED_fb_pixel(x0 + ((dir > 0) ? c : CAR_W - 1 - c), CAR_Y + r, 1);
        }
    }
}

// the car is only drawn while the arm is fully up. its position comes from the real sensor :
// still detected -> waits half visible at the edge, gone for g ms -> g / pass_ms of the way across
static void car_update(const ui_view_t *v)
{
    int want = CAR_NONE, dir = v->exiting ? -1 : 1, xa, xb;

    if (v->phase == UI_OPEN && arm_k == N_ANGLES - 1 && v->pass_ms > 0) {
        int      x0 = v->exiting ? OLED_WIDTH - CAR_W / 2 : -CAR_W / 2;
        int      x1 = v->exiting ? -CAR_W : OLED_WIDTH;
        uint32_t g  = (v->gone_ms < v->pass_ms) ? v->gone_ms : v->pass_ms;
        want = x0 + (x1 - x0) * (int)g / (int)v->pass_ms;
        if (want <= -CAR_W || want >= OLED_WIDTH) want = CAR_NONE;
    }
    if (want == car_x && dir == car_dir) return;
    if (want != CAR_NONE && car_x != CAR_NONE && dir == car_dir &&
        want - car_x < UI_CAR_STEP && car_x - want < UI_CAR_STEP) return;

    if (car_x == CAR_NONE)     { xa = want;  xb = want; }       // columns of the old and the new car
    else if (want == CAR_NONE) { xa = car_x; xb = car_x; }
    else                       { xa = (want < car_x) ? want : car_x; xb = (want > car_x) ? want : car_x; }
    xb += CAR_W - 1;
    if (xa < 0) xa = 0;
    if (xb > OLED_WIDTH - 1) xb = OLED_WIDTH - 1;
    car_x = want; car_dir = dir;
    if (xa > xb) return;

    OLED_fb_rect(xa, CAR_Y - 2, xb, OLED_HEIGHT - 2, 0);         // clear the car band (keep the ground)
    if (arm_k >= 0) arm_draw(arm_k, 1);
    post_draw();
    if (want != CAR_NONE) car_draw(want, dir);                  // car in front of post and arm
    OLED_fb_flush(6, 7, (uint8_t)xa, (uint8_t)xb);
}

// ---------------- static parts (once per screen) ----------------
static void draw_static(const ui_view_t *v)
{
    char buf[8];

    switch (cur) {
    case UI_IDLE:
        OLED_puts(0, 3, "SMART  PARKING");
        OLED_puts(5, 2, "WAITING FOR CAR");
        OLED_puts(7, 0, "DIST:");
        OLED_puts(7, 11, "cm");
        break;
    case UI_INPUT:
        OLED_puts(0, 4, "CAR DETECTED");
        OLED_puts(2, 1, "ENTER CAR NUMBER");
        OLED_puts(6, 0, "FREE:");
        OLED_puts(6, 9, "DIST:");
        OLED_puts(6, 19, "cm");
        OLED_puts(7, 1, "* CLEAR      # OK");
        break;
    case UI_FEE:
        OLED_puts(0, 0, "EXIT     CAR");
        OLED_puts(2, 0, "PARKED");
        OLED_puts(2, 15, "MIN");
        OLED_puts(7, 0, " # PAY     * CANCEL");
        break;
    case UI_BARRIER:
        OLED_fb_clear();
        OLED_fb_line(0, 63, OLED_WIDTH - 1, 63, 1);         // ground
        post_draw();
        OLED_fb_flush(1, 7, 0, OLED_WIDTH - 1);
        break;
    case UI_RESULT:
        OLED_puts(0, 0, res_exit ? "OUT" : "IN");
        OLED_put_uint(0, 4, (uint32_t)res_car, 4);
        OLED_puts2x(2, 1, res_exit ? "GOOD BYE" : "WELCOME");
        OLED_puts(5, 2, "FREE");
        fmt_uint(buf, (uint32_t)res_before, 3); OLED_puts(5, 7, buf);
        OLED_puts(5, 11, "->");
        fmt_uint(buf, (uint32_t)v->slots, 3);   OLED_puts(5, 14, buf);
        if (res_exit) {
            OLED_puts(7, 2, "PAID");
            OLED_put_uint(7, 7, res_won, 5);
            OLED_puts(7, 13, "WON");
        }
        break;
    default:
        break;
    }
}

// ---------------- entry ----------------
void UI_reset(void)
{
    cur = -1;
}

void UI_show(const ui_view_t *v, uint32_t now_ms)
{
    int  want = v->screen;
    char buf[12];

    if (want == UI_BARRIER && cur != UI_BARRIER) {          // remember this pass for the result screen
        res_car = v->car_no; res_exit = v->exiting; res_before = v->slots; res_won = v->fee_won;
    }
    if (want == UI_IDLE && (cur == UI_BARRIER || cur == UI_RESULT)) {
        if (cur == UI_BARRIER) res_t0 = now_ms;
        if ((uint32_t)(now_ms - res_t0) < UI_RESULT_MS) want = UI_RESULT;
    }
    if (want != cur) {
        OLED_clear();
        invalidate();
        cur = want;
        draw_static(v);
    }

    switch (cur) {
    case UI_IDLE:
        if (v->slots != sh.slots) {
            if (v->slots > 0) {
                buf[0] = 'F'; buf[1] = 'R'; buf[2] = 'E'; buf[3] = 'E'; buf[4] = ' ';
                fmt_uint(&buf[5], (uint32_t)v->slots, 2);
            } else {
                buf[0] = ' '; buf[1] = 'F'; buf[2] = 'U'; buf[3] = 'L'; buf[4] = 'L'; buf[5] = ' '; buf[6] = ' '; buf[7] = 0;
            }
            OLED_puts2x(2, 1, buf);
            sh.slots = v->slots;
        }
        if (v->dist_cm != sh.dist_cm) { put_dist(7, 6, v->dist_cm); sh.dist_cm = v->dist_cm; }
        break;

    case UI_INPUT:
        if (v->pin_val != sh.pin_val || v->pin_len != sh.pin_len) {
            int x = v->pin_val;
            for (int i = 0; i < 4; i++) buf[i] = '_';
            buf[4] = 0;
            for (int i = v->pin_len - 1; i >= 0; i--) { buf[i] = (char)('0' + x % 10); x /= 10; }
            OLED_puts2x(3, 3, buf);
            sh.pin_val = v->pin_val; sh.pin_len = v->pin_len;
        }
        if (v->slots != sh.slots)     { OLED_put_uint(6, 5, (uint32_t)v->slots, 3); sh.slots = v->slots; }
        if (v->dist_cm != sh.dist_cm) { put_dist(6, 14, v->dist_cm); sh.dist_cm = v->dist_cm; }
        break;

    case UI_FEE:
        if (v->car_no != sh.car_no)   { OLED_put_uint(0, 13, (uint32_t)v->car_no, 4); sh.car_no = v->car_no; }
        if (v->fee_min != sh.fee_min) { OLED_put_uint(2, 8, v->fee_min, 6); sh.fee_min = v->fee_min; }
        if (v->fee_won != sh.fee_won) {
            fmt_uint(buf, v->fee_won, 5);
            buf[5] = ' '; buf[6] = 'W'; buf[7] = 0;
            OLED_puts2x(4, 1, buf);
            sh.fee_won = v->fee_won;
        }
        break;

    case UI_BARRIER:
        if (v->car_no != sh.car_no || v->exiting != sh.exiting) {
            OLED_puts(0, 0, v->exiting ? "OUT " : "IN  ");
            OLED_put_uint(0, 4, (uint32_t)v->car_no, 4);
            sh.car_no = v->car_no; sh.exiting = v->exiting;
        }
        if (v->phase >= UI_OPENING && v->phase <= UI_STOP) {
            int ph = (v->phase == UI_OPEN && v->gone_ms > 0) ? PH_PASSING : v->phase;
            if (ph != sh.phase) { OLED_puts(0, 13, PHASE_TXT[ph]); sh.phase = ph; }
        }
        arm_update(v);
        car_update(v);
        break;

    default:
        break;
    }
}
