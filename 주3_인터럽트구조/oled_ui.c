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

// car on the road (front view for IN, rear view for OUT). the camera stands at the barrier :
// the road runs from the horizon to the bottom of the screen, a car of width w stands at y = car_yb(w)
#define CAR_CX          77                // lane centre (right of the post)
#define HORIZON_Y       34
#define CAR_W_IN        30                // IN  : waiting width (far away)
#define CAR_W_IN_GONE   120               // IN  : wider than this -> passed the camera, not drawn
#define CAR_W_OUT       64                // OUT : waiting width (close)
#define CAR_W_OUT_GONE  14                // OUT : narrower than this -> gone, not drawn

static int       cur = -1;                // screen on the display, -1 = unknown
static ui_view_t sh;                      // values on the display (-1 = must redraw)
static int       arm_k = -1, arm_x1 = 0;
static int       car_w = 0, car_rear = 0;    // car on the display, 0 = none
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
    sh.phase = -1; arm_k = -1; car_w = 0;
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

static void road_draw(void)                                 // lane edges, vanishing at the horizon
{
    OLED_fb_line(CAR_CX - 5, HORIZON_Y, 30, OLED_HEIGHT - 1, 1);
    OLED_fb_line(CAR_CX + 5, HORIZON_Y, OLED_WIDTH - 4, OLED_HEIGHT - 1, 1);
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
    road_draw();
    arm_draw(k, 1);
    post_draw();
    arm_end(k, &x1, &y1, &len);
    xmax = (arm_k >= 0 && arm_x1 > x1) ? arm_x1 : x1;
    OLED_fb_flush(1, 7, PX - 6, (uint8_t)(xmax + 2));       // only the columns the arm touched
    arm_k  = k;
    arm_x1 = x1;
}

// ---------------- car passing the open barrier ----------------
static int car_yb(int w)                                    // bottom of a car of width w (bigger = closer = lower)
{
    return HORIZON_Y + w * 47 / 100;
}

static void car_draw(int w, int rear)                       // rear 0 = front view (IN), 1 = rear view (OUT)
{
    int xl = CAR_CX - w / 2, xr = xl + w - 1;
    int yb = car_yb(w), h = w * 11 / 20, yt = yb - h;
    int wh = (h / 5 > 1) ? h / 5 : 1;                       // wheels below the body
    int yc = yt + h * 2 / 5;                                // roof .. yc = cabin, yc .. ybody = body
    int ybody = yb - wh;
    int ct = w * 3 / 10, cb = w * 9 / 20;                   // half width of the roof / of the cabin bottom
    int ww = (w / 7 > 2) ? w / 7 : 2, o = w / 10;
    int lw = (w / 5 > 2) ? w / 5 : 2;                       // lamps
    int lh = ((ybody - yc) / 3 > 1) ? (ybody - yc) / 3 : 1;
    int ly = yc + 2;

    for (int y = yt; y < yc; y++) {                         // opaque : road / post behind the car are hidden
        int hw = ct + (cb - ct) * (y - yt) / (yc - yt);
        OLED_fb_rect(CAR_CX - hw, y, CAR_CX + hw, y, 0);
    }
    OLED_fb_rect(xl, yc, xr, ybody, 0);

    OLED_fb_line(CAR_CX - ct, yt, CAR_CX + ct, yt, 1);      // cabin = windshield / rear window
    OLED_fb_line(CAR_CX - ct, yt, CAR_CX - cb, yc, 1);
    OLED_fb_line(CAR_CX + ct, yt, CAR_CX + cb, yc, 1);
    OLED_fb_line(xl, yc, xr, yc, 1);                        // body
    OLED_fb_line(xl, ybody, xr, ybody, 1);
    OLED_fb_line(xl, yc, xl, ybody, 1);
    OLED_fb_line(xr, yc, xr, ybody, 1);
    OLED_fb_rect(xl + o, ybody + 1, xl + o + ww - 1, yb, 1);    // wheels
    OLED_fb_rect(xr - o - ww + 1, ybody + 1, xr - o, yb, 1);

    OLED_fb_rect(xl + 2, ly, xl + 1 + lw, ly + lh, 1);     // lamps
    OLED_fb_rect(xr - 1 - lw, ly, xr - 2, ly + lh, 1);
    if (!rear) {                                            // front : hollow headlights + grille
        if (lw >= 4 && lh >= 2) {
            OLED_fb_rect(xl + 3, ly + 1, xl + lw, ly + lh - 1, 0);
            OLED_fb_rect(xr - lw, ly + 1, xr - 3, ly + lh - 1, 0);
        }
        for (int gy = ly; gy <= ly + lh; gy += 2) OLED_fb_line(xl + lw + 4, gy, xr - lw - 4, gy, 1);
    } else {                                                // rear : solid tail lamps + number plate
        int pw = (w / 4 > 3) ? w / 4 : 3, ph = lh + 1, py = ybody - ph - 1;
        if (py > ly + lh) {
            OLED_fb_rect(CAR_CX - pw / 2, py, CAR_CX - pw / 2 + pw - 1, py + ph, 1);
            if (ph >= 2 && pw >= 4) OLED_fb_rect(CAR_CX - pw / 2 + 1, py + 1, CAR_CX - pw / 2 + pw - 2, py + ph - 1, 0);
        }
    }
}

// the car is only drawn while the arm is fully up. its distance comes from the real sensor :
// still detected -> waits, gone for g ms -> g / pass_ms of the way (width ~ 1 / distance)
static void car_update(const ui_view_t *v)
{
    int want = 0, rear = v->exiting ? 1 : 0, x0, x1, y0, y1, w;

    if (v->phase == UI_OPEN && arm_k == N_ANGLES - 1 && v->pass_ms > 0) {
        uint32_t g  = (v->gone_ms < v->pass_ms) ? v->gone_ms : v->pass_ms;
        int      pm = (int)(g * 1000u / v->pass_ms);       // 0 .. 1000
        if (rear) { want = CAR_W_OUT * 1000 / (1000 + pm * 3);          if (want < CAR_W_OUT_GONE) want = 0; }
        else      { want = CAR_W_IN * 1000 / (1000 - pm * 78 / 100);    if (want > CAR_W_IN_GONE)  want = 0; }
    }
    if (want == car_w && rear == car_rear) return;
    if (want && car_w && rear == car_rear && want - car_w < UI_CAR_STEP && car_w - want < UI_CAR_STEP) return;

    w  = (want > car_w) ? want : car_w;                     // the bigger car covers the smaller one
    if (w == 0) { car_rear = rear; return; }
    x0 = CAR_CX - w / 2;            x1 = x0 + w - 1;
    y1 = car_yb(w);                 y0 = y1 - w * 11 / 20;  // (its box contains the smaller one)
    if (x0 < 0) x0 = 0;
    if (x1 > OLED_WIDTH - 1) x1 = OLED_WIDTH - 1;
    if (y0 < 8) y0 = 8;                                     // never touch the text row
    if (y1 > OLED_HEIGHT - 1) y1 = OLED_HEIGHT - 1;
    car_w = want; car_rear = rear;

    OLED_fb_rect(x0, y0, x1, y1, 0);                        // erase the old car, redraw what is behind it
    if (y1 == OLED_HEIGHT - 1) OLED_fb_line(x0, y1, x1, y1, 1);
    road_draw();
    if (arm_k >= 0) arm_draw(arm_k, 1);
    post_draw();
    if (want) car_draw(want, rear);
    OLED_fb_flush((uint8_t)(y0 >> 3), (uint8_t)(y1 >> 3), (uint8_t)x0, (uint8_t)x1);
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
        road_draw();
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
        car_update(v);                                      // first : erases the car before the arm moves
        arm_update(v);
        break;

    default:
        break;
    }
}
