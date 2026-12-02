// main.c : week2 - smart parking barrier, structure (1) SEQUENTIAL LOOP (no interrupts, no RTOS)
//
//  wiring  : same 29 wires as week1 main_test_all (see the wiring md in this folder)
//            MEASURE = 1 needs one more jumper : PTE16 -> PTC8 (the SW1 line), so the code can "press" SW1 by itself
//            USE_OLED = 1 (default) needs oled.c / oled.h in the project and 2 more wires (J34 SCL -> PTA3, SDA -> PTA2)
//            OLED shows state, last message, distance, free slots and the PIN being typed
//
//  scenario (plan 1-1)
//    IDLE      : FND = free slots. ultrasonic every 100 ms
//    INPUT     : car within 20 cm -> LED0 on, FND "----", "CAR DETECTED". keypad digits -> FND, '*' clear, '#' confirm
//                '#' : number not registered -> LED1 + buzzer 3 short beeps, input again
//                      registered, not parked -> ENTRY : slots == 0 -> "FULL", else OPENING
//                      registered, parked     -> EXIT  : FEE
//                car gone for 2 s -> back to IDLE
//    FEE       : (exit only) FND / OLED / UART show the fee (parking.c). '#' = paid -> OPENING, '*' = back to INPUT
//    OPENING   : one step per loop when 2 ms passed (target 2 ms / step). at 90 deg -> OPEN
//    OPEN      : wait until the car is gone for 2 s -> ENTRY : slots--, entry time stored.  EXIT : slots++, record cleared. CLOSING
//    CLOSING   : like OPENING, downward. car detected again or SW1 -> EMERGENCY
//    EMERGENCY : motor released at once, buzzer + LED1, "EMERGENCY STOP". SW2 -> release, continue
//    SW1 is also honoured while OPENING. every state change goes out on UART (9600).
//
//  loop order is the one in plan 3-1 : FND -> keypad -> logic -> ultrasonic -> motor -> UART(in logic) -> SW1
//  everything blocks : Seg_out 4 ms, KeyScan 3 ms (every 3rd loop), ultrasonic up to 30 ms, UART 20 chars 21 ms.
//  that is the point of structure (1). the numbers R1..R5 show what it costs.
//
//  MEASURE = 1 : stress measurement (plan 4-1). no car / keypad needed.
//    runs N_RUNS cycles : open MEAS_STEPS -> close. during closing the code pulls PTE16 low (= SW1 pressed),
//    then immediately sends a 20 char UART log (so the "button" lands while UART is busy, as in the scenario).
//    R1 = time from PTE16 low to Stepper_release(), R3 = motor step interval, R4 = loop (FND) period,
//    R5 = ultrasonic measurements per 10 s. result table goes out on UART at the end and FND shows R1 average.
#include "tp_board.h"
#include "parking.h"

#define USE_OLED        1           // OLED checked on the board 2026-12-02 (week1 test5). 0 = build without oled.c
#define MEASURE         0

#if USE_OLED
#include "oled.h"
#endif

// ---------------- system parameters ----------------
// registered numbers, fee rule : parking.h
#define SLOTS_INIT      12
#define DETECT_CM       20
#define PASS_CLEAR_MS   2000        // car must be gone this long before the barrier closes (and before INPUT gives up)
#define STEP_US         2000        // target step interval
#define US_PERIOD_US    100000      // ultrasonic every 100 ms
#define KEY_EVERY       3           // KeyScan on every 3rd loop (about 20 ms)
#define OPEN_STEPS      STEPS_90DEG

#if MEASURE
#define N_RUNS          100
#define MEAS_STEPS      128         // shorter travel : 100 runs take about 3 min
#define FIRE_BASE_US    200000      // emergency fired this long after closing starts (+ run % 10 * 700 us so it lands on different loop phases)
#define AUTO_RELEASE_MS 50
#endif

typedef enum { ST_IDLE, ST_INPUT, ST_FEE, ST_OPENING, ST_OPEN, ST_CLOSING, ST_EMERGENCY } state_t;

static const char *STATE_NAME[] = { "IDLE", "INPUT", "FEE", "OPENING", "OPEN", "CLOSING", "EMERGENCY" };

// ---------------- system variables ----------------
static state_t  state = ST_IDLE;
static state_t  resume_state = ST_CLOSING;    // where EMERGENCY goes back to
static int      slots = SLOTS_INIT;
static int      pin_val = 0, pin_len = 0;
static int      position = 0;                 // 0 = closed, OPEN_STEPS = open
static int      target = 0;
static int      dir = 0;
static uint32_t step_t0 = 0;
static uint32_t dist_cm = 0;
static int      car = 0;                      // 1 = something within DETECT_CM
static uint32_t car_gone_t0 = 0;
static int      car_gone_timing = 0;
static uint32_t us_t0 = 0;
static int      car_idx = -1;                 // registered car being served (parking.c index)
static int      exiting = 0;                  // 1 = this pass is an EXIT
static uint32_t fee_won = 0, fee_min = 0;

// ---------------- measurement variables ----------------
#if MEASURE
static uint32_t r1_us[N_RUNS];
static int      run = 0;
static int      fired = 0;
static uint32_t t_fire = 0, close_t0 = 0, emg_t0 = 0;
static uint32_t r3_max = 0, r3_min = 0xFFFFFFFFu;        // motor step interval (us)
static uint32_t r4_max = 0, r4_min = 0xFFFFFFFFu;        // loop period (us)
static uint32_t us_count = 0;
static uint64_t meas_elapsed_us = 0;                   // summed loop periods (DWT alone wraps every 53 s)
static uint32_t loop_t0 = 0;
static uint32_t r1_avg_ms = 0;
static int      measuring = 0;
#endif

// ---------------- helpers ----------------
#define KEY_DEBUG       0           // 1 : on every key press, log the raw keypad pins (to find a stuck column line)
#if KEY_DEBUG
static void put_bits4(uint32_t v)                  // ROW4 ROW3 ROW2 ROW1 as 4 chars
{
    for (int b = 3; b >= 0; b--) uart_puts((v >> b) & 1u ? "1" : "0");
}

static void keypad_raw_log(int key)
{
    uint32_t idle_cols, r1, r2, r3;

    idle_cols = PTE->PDIR;                              // all columns are driven low now. a 1 here = line pulled high from outside
    PTE->PSOR = 1u << KEY_COL1; delay_us(1000); r1 = PTE->PDIR & 0xFu; PTE->PCOR = 1u << KEY_COL1;
    PTE->PSOR = 1u << KEY_COL2; delay_us(1000); r2 = PTE->PDIR & 0xFu; PTE->PCOR = 1u << KEY_COL2;
    PTE->PSOR = 1u << KEY_COL3; delay_us(1000); r3 = PTE->PDIR & 0xFu; PTE->PCOR = 1u << KEY_COL3;

    uart_puts("  KEYDBG key="); uart_put_int(key);
    uart_puts(" idle C1 C2 C3 = ");
    uart_puts((idle_cols >> KEY_COL1) & 1u ? "1 " : "0 ");
    uart_puts((idle_cols >> KEY_COL2) & 1u ? "1 " : "0 ");
    uart_puts((idle_cols >> KEY_COL3) & 1u ? "1" : "0");
    uart_puts(" (must be 0 0 0)  rows@C1="); put_bits4(r1);
    uart_puts(" rows@C2="); put_bits4(r2);
    uart_puts(" rows@C3="); put_bits4(r3);
    uart_puts("\r\n");
}
#endif

static void log_state(const char *msg)
{
    uart_puts("["); uart_puts(STATE_NAME[state]); uart_puts("] "); uart_puts(msg); uart_puts("\r\n");
}

static uint32_t uptime_ms(void)               // DWT wraps every 53 s : called every loop so no wrap is missed
{
    static uint32_t last = 0, ms = 0, rest = 0;
    uint32_t now = dwt_now();
    rest += now - last;
    last  = now;
    ms   += rest / (CYCLES_PER_US * 1000u);
    rest %= (CYCLES_PER_US * 1000u);
    return ms;
}

#if USE_OLED
// OLED layout (21 cols x 8 rows)
//  row 0 : state name            row 1 : last message
//  row 3 : DIST  xxx cm          row 4 : SLOT  xx
//  row 5 : FEE   xxxx W  xxx min (FEE only)
//  row 6 : PIN   12__            (INPUT only)
#define BLANK_LINE  "                     "
static int oled_ok = 0;                       // set by OLED_init() in main. no I2C traffic when the display is missing

static void oled_dist(void)
{
    if (!oled_ok) return;
    if (dist_cm == 0) OLED_puts(3, 6, "  ---");
    else              OLED_put_uint(3, 6, dist_cm, 5);
}

static void oled_status(const char *line)
{
    if (!oled_ok) return;
    OLED_puts(0, 0, BLANK_LINE);
    OLED_puts(0, 0, "STATE: ");
    OLED_puts(0, 7, STATE_NAME[state]);
    OLED_puts(1, 0, BLANK_LINE);
    OLED_puts(1, 0, line);
    OLED_puts(3, 0, "DIST:");
    oled_dist();
    OLED_puts(3, 12, "cm");
    OLED_puts(4, 0, "SLOT:");
    OLED_put_uint(4, 6, (uint32_t)slots, 5);
    OLED_puts(5, 0, BLANK_LINE);
    if (state == ST_FEE) {
        OLED_puts(5, 0, "FEE :");
        OLED_put_uint(5, 6, fee_won, 5);
        OLED_puts(5, 12, "W");
        OLED_put_uint(5, 14, fee_min, 4);
        OLED_puts(5, 18, "min");
    }
}

static void oled_pin(void)                    // redraw row 6 only when the entry changed
{
    static int shown_len = -1, shown_val = -1, shown_state = -1;
    char buf[5];

    if (!oled_ok) return;
    if (state != ST_INPUT) {
        if (shown_state == ST_INPUT) OLED_puts(6, 0, BLANK_LINE);
        shown_state = state; shown_len = -1;
        return;
    }
    if (pin_len == shown_len && pin_val == shown_val && shown_state == ST_INPUT) return;
    shown_state = ST_INPUT; shown_len = pin_len; shown_val = pin_val;

    for (int i = 0; i < 4; i++) buf[i] = '_';
    buf[4] = 0;
    {
        int v = pin_val;
        for (int i = pin_len - 1; i >= 0; i--) { buf[i] = (char)('0' + v % 10); v /= 10; }
    }
    OLED_puts(6, 0, "PIN : ");
    OLED_puts(6, 6, buf);
    OLED_puts(6, 11, "# = OK");
}
#else
#define oled_status(s)   ((void)0)
#define oled_dist()      ((void)0)
#define oled_pin()       ((void)0)
#endif

static void set_state(state_t s, const char *msg)
{
    state = s;
    log_state(msg);
    oled_status(msg);
}

static void beep(int times, uint32_t ms)      // blocking on purpose (structure 1)
{
    for (int i = 0; i < times; i++) {
        BUZZER_ON();  delay_ms(ms);
        BUZZER_OFF(); delay_ms(ms);
    }
}

static void start_move(int to, state_t s, const char *msg)
{
    target  = to;
    dir     = (to > position) ? +1 : -1;
    step_t0 = dwt_now();
    set_state(s, msg);
}

static void enter_emergency(const char *why)
{
    Stepper_release();                        // motor stops here
#if MEASURE
    if (fired) {
        TOGGLE_HIGH();                        // let go of the "button"
        if (run < N_RUNS) r1_us[run] = dwt_elapsed_us(t_fire);
        emg_t0 = dwt_now();
    }
#endif
    BUZZER_ON();
    LED1_ON();
    resume_state = state;
    set_state(ST_EMERGENCY, why);
    uart_puts("  stopped at pos "); uart_put_int(position); uart_puts(" - press SW2 to release\r\n");
}

static void leave_emergency(void)
{
    BUZZER_OFF();
    LED1_OFF();
    if (resume_state == ST_CLOSING && car) {
        set_state(ST_OPEN, "RELEASED, car still there -> wait");
        car_gone_timing = 0;
    } else if (resume_state == ST_CLOSING) {
        start_move(0, ST_CLOSING, "RELEASED, closing again");
    } else {
        start_move(target, ST_OPENING, "RELEASED, opening again");
    }
}

// ---------------- FND : what to show in each state ----------------
static void fnd_update(void)
{
#if MEASURE
    Seg_out(run);
    return;
#endif
    switch (state) {
    case ST_IDLE:      Seg_out(slots);                                 break;
    case ST_INPUT:     if (pin_len == 0) Seg_out_dash(); else Seg_out(pin_val); break;
    case ST_FEE:       Seg_out((int)fee_won);                          break;
    case ST_EMERGENCY: Seg_out_dash();                                 break;
    default:           Seg_out(position);                              break;   // moving / open : show position
    }
}

// ---------------- state machine ----------------
static void logic(int key)
{
    switch (state) {

    case ST_IDLE:
        if (car) {
            pin_val = 0; pin_len = 0;
            car_gone_timing = 0;
            set_state(ST_INPUT, "CAR DETECTED, enter PIN");
        }
        break;

    case ST_INPUT:
    case ST_FEE:
        if (!car) {
            if (!car_gone_timing) { car_gone_timing = 1; car_gone_t0 = dwt_now(); }
            else if (dwt_elapsed_us(car_gone_t0) >= PASS_CLEAR_MS * 1000u) {
                car_gone_timing = 0;
                set_state(ST_IDLE, "CAR LEFT, back to idle");
                break;
            }
        } else {
            car_gone_timing = 0;
        }
        if (state == ST_FEE) {
            if (key == 12) {                                      // '#' : paid
                uart_puts("  PAID "); uart_put_uint(fee_won); uart_puts(" won\r\n");
                start_move(OPEN_STEPS, ST_OPENING, "PAID, OPENING barrier");
            } else if (key == 11) {                               // '*' : back to the number
                pin_val = 0; pin_len = 0;
                set_state(ST_INPUT, "CANCELLED, enter PIN");
            }
            break;
        }
        if (key >= 0 && key <= 9) {
            if (pin_len < 4) { pin_val = pin_val * 10 + key; pin_len++; }
            uart_puts("  key "); uart_put_int(key); uart_puts(" -> "); uart_put_int(pin_val); uart_puts("\r\n");
        } else if (key == 11) {                                   // '*'
            pin_val = 0; pin_len = 0;
            uart_puts("  key * -> clear\r\n");
        } else if (key == 12) {                                   // '#'
            car_idx = (pin_len == 4) ? pk_lookup(pin_val) : -1;
            if (car_idx < 0) {
                LED1_ON(); log_state("WRONG PIN, try again"); beep(3, 100); LED1_OFF();
                pin_val = 0; pin_len = 0;
            } else if (pk_is_parked(car_idx)) {                   // EXIT
                exiting = 1;
                fee_min = pk_minutes(car_idx, uptime_ms());
                fee_won = pk_fee(fee_min);
                uart_puts("  EXIT "); uart_put_int(pin_val); uart_puts(" : "); uart_put_uint(fee_min);
                uart_puts(" min, "); uart_put_uint(fee_won); uart_puts(" won\r\n");
                set_state(ST_FEE, "EXIT, pay then #");
            } else if (slots <= 0) {                              // ENTRY, but full
                LED1_ON(); log_state("FULL, no free slot"); beep(1, 500); LED1_OFF();
                pin_val = 0; pin_len = 0;
            } else {                                              // ENTRY
                exiting = 0;
                log_state("ENTRY, PIN OK");
                start_move(OPEN_STEPS, ST_OPENING, "OPENING barrier");
            }
        }
        break;

    case ST_OPEN:
        if (!car) {
            if (!car_gone_timing) { car_gone_timing = 1; car_gone_t0 = dwt_now(); }
            else if (dwt_elapsed_us(car_gone_t0) >= PASS_CLEAR_MS * 1000u) {
                car_gone_timing = 0;
                if (exiting) { pk_leave(car_idx); slots++; uart_puts("  CAR OUT, slots = "); }
                else         { pk_enter(car_idx, uptime_ms()); slots--; uart_puts("  CAR IN, slots = "); }
                uart_put_int(slots); uart_puts("\r\n");
                start_move(0, ST_CLOSING, "CLOSING barrier");
            }
        } else {
            car_gone_timing = 0;
        }
        break;

    case ST_CLOSING:
#if !MEASURE
        if (car) enter_emergency("EMERGENCY STOP : car under barrier");
#endif
        break;

    case ST_EMERGENCY:
#if MEASURE
        if (dwt_elapsed_us(emg_t0) >= AUTO_RELEASE_MS * 1000u) leave_emergency();
#else
        if (SW2_PRESSED() && !SW1_PRESSED()) leave_emergency();
#endif
        break;

    default:
        break;
    }
}

// ---------------- motor : one step per loop at most ----------------
static void motor_update(void)
{
    uint32_t dt;

    if (state != ST_OPENING && state != ST_CLOSING) return;
    dt = dwt_elapsed_us(step_t0);
    if (dt < STEP_US) return;

#if MEASURE
    if (measuring && state == ST_CLOSING) {
        if (dt > r3_max) r3_max = dt;
        if (dt < r3_min) r3_min = dt;
    }
#endif
    step_t0 = dwt_now();
    Stepper_step(dir);
    position += dir;

    if (position == target) {
        Stepper_release();
        if (state == ST_OPENING) {
#if MEASURE
            start_move(0, ST_CLOSING, "CLOSING (measure)");
            close_t0 = dwt_now();
            fired = 0;
#else
            car_gone_timing = 0;
            set_state(ST_OPEN, "OPEN, waiting for the car to pass");
#endif
        } else {
#if MEASURE
            run++;
            if (run < N_RUNS) start_move(MEAS_STEPS, ST_OPENING, "OPENING (measure)");
            else              set_state(ST_IDLE, "measurement done");
#else
            set_state(ST_IDLE, "CLOSED, idle");
#endif
        }
    }
}

// ---------------- measurement report ----------------
#if MEASURE
static uint32_t isqrt32(uint64_t v)
{
    uint64_t r = 0, bit = (uint64_t)1 << 62;
    while (bit > v) bit >>= 2;
    while (bit) {
        if (v >= r + bit) { v -= r + bit; r = (r >> 1) + bit; }
        else              { r >>= 1; }
        bit >>= 2;
    }
    return (uint32_t)r;
}

static void report(void)
{
    uint64_t sum = 0, sq = 0;
    uint32_t mx = 0, mn = 0xFFFFFFFFu, avg, sd, win_s, per10;

    for (int i = 0; i < N_RUNS; i++) {
        sum += r1_us[i];
        if (r1_us[i] > mx) mx = r1_us[i];
        if (r1_us[i] < mn) mn = r1_us[i];
    }
    avg = (uint32_t)(sum / N_RUNS);
    for (int i = 0; i < N_RUNS; i++) {
        int64_t d = (int64_t)r1_us[i] - (int64_t)avg;
        sq += (uint64_t)(d * d);
    }
    sd = isqrt32(sq / N_RUNS);
    r1_avg_ms = avg / 1000u;
    win_s = (uint32_t)(meas_elapsed_us / 1000000u);
    per10 = (meas_elapsed_us > 0) ? (uint32_t)((uint64_t)us_count * 10000000u / meas_elapsed_us) : 0;

    uart_puts("\r\n=== structure (1) sequential loop : stress result, N = "); uart_put_uint(N_RUNS); uart_puts(" ===\r\n");
    uart_puts("R1 emergency stop latency : avg "); uart_put_uint(avg);
    uart_puts(" us, max "); uart_put_uint(mx); uart_puts(" us, min "); uart_put_uint(mn);
    uart_puts(" us, std "); uart_put_uint(sd); uart_puts(" us\r\n");
    uart_puts("R2 jitter (max - min)     : "); uart_put_uint(mx - mn); uart_puts(" us\r\n");
    uart_puts("R3 motor step interval    : target "); uart_put_uint(STEP_US);
    uart_puts(" us, max "); uart_put_uint(r3_max); uart_puts(" us, min "); uart_put_uint(r3_min);
    uart_puts(" us, max deviation "); uart_put_uint(r3_max - STEP_US); uart_puts(" us\r\n");
    uart_puts("R4 loop (FND) period      : Seg_out itself 4000 us, max "); uart_put_uint(r4_max);
    uart_puts(" us, min "); uart_put_uint(r4_min); uart_puts(" us (FND dark for period - 4000)\r\n");
    uart_puts("R5 ultrasonic             : "); uart_put_uint(us_count); uart_puts(" measurements in ");
    uart_put_uint(win_s); uart_puts(" s = "); uart_put_uint(per10); uart_puts(" per 10 s (target 100)\r\n");
    uart_puts("raw R1 (us) :");
    for (int i = 0; i < N_RUNS; i++) { uart_putc(' '); uart_put_uint(r1_us[i]); }
    uart_puts("\r\n=== end. FND shows R1 average in ms ===\r\n");
}
#endif

// ---------------- main ----------------
int main(void)
{
    int key = -1, prev_key = -1, key_div = 0, key_event;

    board_init();
    uart_puts("\r\n=== SMART PARKING BARRIER - structure (1) sequential loop ===\r\n");
#if USE_OLED
    if (OLED_init() < 0) uart_puts("OLED : no ACK, running without it\r\n");
    else { oled_ok = 1; OLED_puts(7, 0, "SMART PARKING  v1.0"); }
#endif
#if MEASURE
    TOGGLE_HIGH();                            // PTE16 = SW1 line : high = not pressed
    uart_puts("MEASURE mode : PTE16 -> PTC8 jumper required. ");
    uart_put_uint(N_RUNS); uart_puts(" runs\r\n");
    delay_ms(500);
    measuring = 1;
    loop_t0 = dwt_now();
    us_t0   = dwt_now();
    start_move(MEAS_STEPS, ST_OPENING, "OPENING (measure)");
#else
    set_state(ST_IDLE, "ready, cars 1234 5678 1111 2580");
    us_t0 = dwt_now();
#endif

    for (;;) {
        uptime_ms();                                       // keeps the ms clock (parking time) running
#if MEASURE
        // ---- 0. (measure) fire the emergency while closing, then keep UART busy for 20 chars ----
        if (state == ST_CLOSING && !fired && run < N_RUNS &&
            dwt_elapsed_us(close_t0) >= FIRE_BASE_US + (uint32_t)(run % 10) * 700u) {
            fired  = 1;
            t_fire = dwt_now();
            TOGGLE_LOW();                                       // "press" SW1
            uart_puts("STRESS LOG 0123456789\r\n");            // 20 chars + CRLF, about 23 ms at 9600
        }
        {   // R4 : loop period
            uint32_t lp = dwt_elapsed_us(loop_t0);
            loop_t0 = dwt_now();
            meas_elapsed_us += lp;
            if (measuring && lp < 1000000u) { if (lp > r4_max) r4_max = lp; if (lp < r4_min) r4_min = lp; }
        }
        if (state == ST_IDLE) {                                 // all runs done
            measuring = 0;
            report();
            for (;;) { Seg_out((int)r1_avg_ms); }
        }
#endif
        // ---- 1. FND (4 ms, blocking) ----
        fnd_update();

        // ---- 2. keypad every 3rd loop (3 ms, blocking) ----
        key_event = -1;
        if (++key_div >= KEY_EVERY) {
            key_div = 0;
            key = KeyScan();
            if (key >= 0 && prev_key == -1) key_event = key;
#if KEY_DEBUG
            if (key_event >= 0) keypad_raw_log(key_event);
#endif
            prev_key = key;
        }

        // ---- 3. logic ----
        logic(key_event);
        oled_pin();                                        // only writes when the PIN entry changed

        // ---- 4. ultrasonic every 100 ms (up to 30 ms, blocking) ----
        if (dwt_elapsed_us(us_t0) >= US_PERIOD_US) {
            us_t0   = dwt_now();
            dist_cm = Ultrasonic_measure_cm();
            car     = (dist_cm > 0 && dist_cm <= DETECT_CM);
            if (car) LED0_ON(); else LED0_OFF();
#if MEASURE
            us_count++;
#endif
            oled_dist();
        }

        // ---- 5. motor : one step if 2 ms passed ----
        motor_update();

        // ---- 6. emergency button, read once per loop ----
        if ((state == ST_OPENING || state == ST_CLOSING) && SW1_PRESSED()) {
            enter_emergency("EMERGENCY STOP : SW1");
        }
    }
}
