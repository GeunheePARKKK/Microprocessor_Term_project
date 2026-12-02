// main_test6_parking.c : week1 test6 - entry / exit + parking fee (parking.c), NO wiring needed
//  project : this file as main.c + tp_board.c/.h + clocks_and_modes.c/.h + parking.c/.h (from the week2 folder)
//  UART 9600 (OpenSDA USB) :
//    1. self test : fixed cases for pk_fee / pk_lookup / pk_enter / pk_leave, each line PASS or FAIL, then a total
//    2. interactive : type a 4 digit car number in PuTTY + Enter (stands in for keypad + '#')
//       not registered -> WRONG PIN.  not parked -> ENTRY.  parked -> EXIT with real time (1 s = 10 min) and fee
//       't' = run the self test again, 'l' = list parked cars
#include "tp_board.h"
#include "parking.h"

static int n_pass = 0, n_fail = 0;

static void check(const char *name, int32_t got, int32_t want)
{
    uart_puts(got == want ? "  PASS  " : "  FAIL  ");
    uart_puts(name);
    uart_puts(" : got "); uart_put_int(got);
    uart_puts(", want "); uart_put_int(want); uart_puts("\r\n");
    if (got == want) n_pass++; else n_fail++;
}

static uint32_t uptime_ms(void)               // DWT wraps every 53 s : called every loop
{
    static uint32_t last = 0, ms = 0, rest = 0;
    uint32_t now = dwt_now();
    rest += now - last;
    last  = now;
    ms   += rest / (CYCLES_PER_US * 1000u);
    rest %= (CYCLES_PER_US * 1000u);
    return ms;
}

static void self_test(void)
{
    n_pass = 0; n_fail = 0;
    uart_puts("\r\n=== self test : fee rule 30 min free, 500 won / started 10 min, max 9900 ===\r\n");

    check("fee   0 min", (int32_t)pk_fee(0),    0);
    check("fee  30 min", (int32_t)pk_fee(30),   0);
    check("fee  31 min", (int32_t)pk_fee(31),   500);
    check("fee  40 min", (int32_t)pk_fee(40),   500);
    check("fee  41 min", (int32_t)pk_fee(41),   1000);
    check("fee 100 min", (int32_t)pk_fee(100),  3500);
    check("fee 999 min", (int32_t)pk_fee(999),  9900);

    check("lookup 1234", pk_lookup(1234), 0);
    check("lookup 2580", pk_lookup(2580), 3);
    check("lookup 9999", pk_lookup(9999), -1);

    // car 5678 : in at t = 1000 ms, 7.5 s later = 70 min (whole seconds only) -> 2000 won
    {
        int i = pk_lookup(5678);
        int before = pk_parked_count();
        check("5678 parked before entry", pk_is_parked(i), 0);
        pk_enter(i, 1000);
        check("5678 parked after entry ", pk_is_parked(i), 1);
        check("parked count +1         ", pk_parked_count(), before + 1);
        check("5678 minutes at 8500 ms ", (int32_t)pk_minutes(i, 8500), 70);
        check("5678 fee     at 8500 ms ", (int32_t)pk_fee(pk_minutes(i, 8500)), 2000);
        pk_leave(i);
        check("5678 parked after exit  ", pk_is_parked(i), 0);
        check("parked count back       ", pk_parked_count(), before);
    }

    uart_puts("=== total : "); uart_put_uint((uint32_t)n_pass); uart_puts(" pass, ");
    uart_put_uint((uint32_t)n_fail); uart_puts(n_fail ? " FAIL <<<\r\n" : " fail. OK\r\n");
    uart_puts("type a car number (1234 5678 1111 2580) + Enter. t = test again, l = list\r\n> ");
}

static void list_parked(void)
{
    static const int reg[PK_N_CARS] = PK_REG_LIST;
    uint32_t now = uptime_ms();
    uart_puts("\r\nparked :");
    for (int i = 0; i < PK_N_CARS; i++) {
        if (!pk_is_parked(i)) continue;
        uart_putc(' '); uart_put_int(reg[i]); uart_puts(" ("); uart_put_uint(pk_minutes(i, now)); uart_puts(" min)");
    }
    uart_puts(pk_parked_count() ? "\r\n> " : " none\r\n> ");
}

static void car_number(int pin)
{
    int i = pk_lookup(pin);
    uint32_t now = uptime_ms(), min, won;

    uart_puts("\r\n");
    if (i < 0) {
        uart_puts("WRONG PIN "); uart_put_int(pin); uart_puts(" (not registered)\r\n> ");
        Seg_out_dash();
        return;
    }
    if (!pk_is_parked(i)) {
        pk_enter(i, now);
        uart_puts("ENTRY "); uart_put_int(pin); uart_puts(" at "); uart_put_uint(now / 1000u); uart_puts(" s\r\n> ");
        return;
    }
    min = pk_minutes(i, now);
    won = pk_fee(min);
    pk_leave(i);
    uart_puts("EXIT "); uart_put_int(pin); uart_puts(" : "); uart_put_uint(min);
    uart_puts(" min, "); uart_put_uint(won); uart_puts(" won\r\n> ");
}

int main(void)
{
    int c, val = 0, len = 0;

    board_init();
    uart_puts("\r\nTP week1 test6 : parking fee\r\n");
    self_test();

    for (;;) {
        uptime_ms();
        c = uart_getc_nonblock();
        if (c < 0) continue;
        if (c >= '0' && c <= '9') {
            uart_putc((char)c);
            if (len < 4) { val = val * 10 + (c - '0'); len++; }
        } else if (c == '\r' || c == '\n') {
            if (len == 4) car_number(val);
            else if (len > 0) uart_puts("\r\nneed 4 digits\r\n> ");
            val = 0; len = 0;
        } else if (c == 't' || c == 'T') {
            self_test();
        } else if (c == 'l' || c == 'L') {
            list_parked();
        }
    }
}
