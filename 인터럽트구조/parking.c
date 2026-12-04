// parking.c : see parking.h
#include "parking.h"

static const int reg_pin[PK_N_CARS] = PK_REG_LIST;
static int       parked[PK_N_CARS];
static uint32_t  entry_ms[PK_N_CARS];

int pk_lookup(int pin)
{
    for (int i = 0; i < PK_N_CARS; i++) if (reg_pin[i] == pin) return i;
    return -1;
}

int pk_is_parked(int idx)
{
    return (idx >= 0 && idx < PK_N_CARS) ? parked[idx] : 0;
}

void pk_enter(int idx, uint32_t now_ms)
{
    if (idx < 0 || idx >= PK_N_CARS) return;
    parked[idx]   = 1;
    entry_ms[idx] = now_ms;
}

uint32_t pk_minutes(int idx, uint32_t now_ms)
{
    if (!pk_is_parked(idx)) return 0;
    return (now_ms - entry_ms[idx]) / 1000u * PK_MIN_PER_SEC;     // unsigned : fine across one wrap (49 days)
}

uint32_t pk_fee(uint32_t minutes)
{
    uint32_t units, won;

    if (minutes <= PK_FREE_MIN) return 0;
    units = (minutes - PK_FREE_MIN + PK_UNIT_MIN - 1) / PK_UNIT_MIN;   // started units count
    won   = units * PK_UNIT_WON;
    return (won > PK_MAX_WON) ? PK_MAX_WON : won;
}

void pk_leave(int idx)
{
    if (idx < 0 || idx >= PK_N_CARS) return;
    parked[idx] = 0;
}

int pk_parked_count(void)
{
    int n = 0;
    for (int i = 0; i < PK_N_CARS; i++) n += parked[i];
    return n;
}
