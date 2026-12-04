// oled.c : SSD1306 OLED over LPI2C0 (bare metal, polling, ~100 kHz)
#include "oled.h"
#include "tp_board.h"

#define I2C_TIMEOUT_US   5000u

static uint8_t oled_addr = 0x3C;
static int     oled_err  = 0;

// 5x7 font, ASCII 0x20..0x7E, 5 bytes per char (column data, LSB = top pixel)
static const uint8_t FONT5X7[95][5] = {
    {0x00,0x00,0x00,0x00,0x00},{0x00,0x00,0x5F,0x00,0x00},{0x00,0x07,0x00,0x07,0x00},{0x14,0x7F,0x14,0x7F,0x14},
    {0x24,0x2A,0x7F,0x2A,0x12},{0x23,0x13,0x08,0x64,0x62},{0x36,0x49,0x55,0x22,0x50},{0x00,0x05,0x03,0x00,0x00},
    {0x00,0x1C,0x22,0x41,0x00},{0x00,0x41,0x22,0x1C,0x00},{0x14,0x08,0x3E,0x08,0x14},{0x08,0x08,0x3E,0x08,0x08},
    {0x00,0x50,0x30,0x00,0x00},{0x08,0x08,0x08,0x08,0x08},{0x00,0x60,0x60,0x00,0x00},{0x20,0x10,0x08,0x04,0x02},
    {0x3E,0x51,0x49,0x45,0x3E},{0x00,0x42,0x7F,0x40,0x00},{0x42,0x61,0x51,0x49,0x46},{0x21,0x41,0x45,0x4B,0x31},
    {0x18,0x14,0x12,0x7F,0x10},{0x27,0x45,0x45,0x45,0x39},{0x3C,0x4A,0x49,0x49,0x30},{0x01,0x71,0x09,0x05,0x03},
    {0x36,0x49,0x49,0x49,0x36},{0x06,0x49,0x49,0x29,0x1E},{0x00,0x36,0x36,0x00,0x00},{0x00,0x56,0x36,0x00,0x00},
    {0x08,0x14,0x22,0x41,0x00},{0x14,0x14,0x14,0x14,0x14},{0x00,0x41,0x22,0x14,0x08},{0x02,0x01,0x51,0x09,0x06},
    {0x32,0x49,0x79,0x41,0x3E},{0x7E,0x11,0x11,0x11,0x7E},{0x7F,0x49,0x49,0x49,0x36},{0x3E,0x41,0x41,0x41,0x22},
    {0x7F,0x41,0x41,0x22,0x1C},{0x7F,0x49,0x49,0x49,0x41},{0x7F,0x09,0x09,0x09,0x01},{0x3E,0x41,0x49,0x49,0x7A},
    {0x7F,0x08,0x08,0x08,0x7F},{0x00,0x41,0x7F,0x41,0x00},{0x20,0x40,0x41,0x3F,0x01},{0x7F,0x08,0x14,0x22,0x41},
    {0x7F,0x40,0x40,0x40,0x40},{0x7F,0x02,0x0C,0x02,0x7F},{0x7F,0x04,0x08,0x10,0x7F},{0x3E,0x41,0x41,0x41,0x3E},
    {0x7F,0x09,0x09,0x09,0x06},{0x3E,0x41,0x51,0x21,0x5E},{0x7F,0x09,0x19,0x29,0x46},{0x46,0x49,0x49,0x49,0x31},
    {0x01,0x01,0x7F,0x01,0x01},{0x3F,0x40,0x40,0x40,0x3F},{0x1F,0x20,0x40,0x20,0x1F},{0x3F,0x40,0x38,0x40,0x3F},
    {0x63,0x14,0x08,0x14,0x63},{0x07,0x08,0x70,0x08,0x07},{0x61,0x51,0x49,0x45,0x43},{0x00,0x7F,0x41,0x41,0x00},
    {0x02,0x04,0x08,0x10,0x20},{0x00,0x41,0x41,0x7F,0x00},{0x04,0x02,0x01,0x02,0x04},{0x40,0x40,0x40,0x40,0x40},
    {0x00,0x01,0x02,0x04,0x00},{0x20,0x54,0x54,0x54,0x78},{0x7F,0x48,0x44,0x44,0x38},{0x38,0x44,0x44,0x44,0x20},
    {0x38,0x44,0x44,0x48,0x7F},{0x38,0x54,0x54,0x54,0x18},{0x08,0x7E,0x09,0x01,0x02},{0x0C,0x52,0x52,0x52,0x3E},
    {0x7F,0x08,0x04,0x04,0x78},{0x00,0x44,0x7D,0x40,0x00},{0x20,0x40,0x44,0x3D,0x00},{0x7F,0x10,0x28,0x44,0x00},
    {0x00,0x41,0x7F,0x40,0x00},{0x7C,0x04,0x18,0x04,0x78},{0x7C,0x08,0x04,0x04,0x78},{0x38,0x44,0x44,0x44,0x38},
    {0x7C,0x14,0x14,0x14,0x08},{0x08,0x14,0x14,0x18,0x7C},{0x7C,0x08,0x04,0x04,0x08},{0x48,0x54,0x54,0x54,0x20},
    {0x04,0x3F,0x44,0x40,0x20},{0x3C,0x40,0x40,0x20,0x7C},{0x1C,0x20,0x40,0x20,0x1C},{0x3C,0x40,0x30,0x40,0x3C},
    {0x44,0x28,0x10,0x28,0x44},{0x0C,0x50,0x50,0x50,0x3C},{0x44,0x64,0x54,0x4C,0x44},{0x00,0x08,0x36,0x41,0x00},
    {0x00,0x00,0x7F,0x00,0x00},{0x00,0x41,0x36,0x08,0x00},{0x10,0x08,0x08,0x10,0x08},
};

// ---------------- LPI2C0 master ----------------
static void LPI2C0_init(void)
{
    PCC->PCCn[PCC_PORTA_INDEX] |= PCC_PCCn_CGC_MASK;
    PORTA->PCR[2] = PORT_PCR_MUX(3);                       // PTA2 = LPI2C0_SDA (ALT3)
    PORTA->PCR[3] = PORT_PCR_MUX(3);                       // PTA3 = LPI2C0_SCL (ALT3)

    PCC->PCCn[PCC_LPI2C0_INDEX] &= ~PCC_PCCn_CGC_MASK;
    PCC->PCCn[PCC_LPI2C0_INDEX] |= PCC_PCCn_PCS(2) | PCC_PCCn_CGC_MASK;   // functional clock = SIRCDIV2 8 MHz

    LPI2C0->MCR = LPI2C_MCR_RST_MASK;                      // reset master
    LPI2C0->MCR = 0;
    LPI2C0->MCFGR1 = LPI2C_MCFGR1_PRESCALE(0);             // 2-pin open drain (PINCFG = 0)
    LPI2C0->MCFGR2 = 0;
    // SCL ~ 8 MHz / (CLKLO+1 + CLKHI+1 + 2) = 8 MHz / 74 = 108 kHz
    LPI2C0->MCCR0 = LPI2C_MCCR0_CLKLO(39) | LPI2C_MCCR0_CLKHI(31) | LPI2C_MCCR0_SETHOLD(15) | LPI2C_MCCR0_DATAVD(7);
    LPI2C0->MFCR  = LPI2C_MFCR_TXWATER(0) | LPI2C_MFCR_RXWATER(0);
    LPI2C0->MCR   = LPI2C_MCR_MEN_MASK;                    // master enable
}

static int i2c_push(uint32_t word)                         // wait for TX FIFO room, then push one command/data word
{
    uint32_t t0 = dwt_now();
    while ((LPI2C0->MSR & LPI2C_MSR_TDF_MASK) == 0) {
        if (LPI2C0->MSR & LPI2C_MSR_NDF_MASK) return -1;   // slave did not ACK
        if (dwt_elapsed_us(t0) > I2C_TIMEOUT_US) return -1;
    }
    LPI2C0->MTDR = word;
    return 0;
}

static void i2c_recover(void)
{
    LPI2C0->MCR |= (1u << 8);                              // RTF : reset transmit FIFO
    LPI2C0->MSR  = LPI2C_MSR_NDF_MASK | LPI2C_MSR_ALF_MASK | LPI2C_MSR_FEF_MASK | LPI2C_MSR_PLTF_MASK
                 | LPI2C_MSR_EPF_MASK | LPI2C_MSR_SDF_MASK;
}

// one I2C write transaction : START, addr+W, control byte, n data bytes, STOP
static int oled_write(uint8_t control, const uint8_t *buf, int n)
{
    uint32_t t0;
    int i;

    LPI2C0->MSR = LPI2C_MSR_NDF_MASK | LPI2C_MSR_ALF_MASK | LPI2C_MSR_FEF_MASK | LPI2C_MSR_PLTF_MASK
                | LPI2C_MSR_EPF_MASK | LPI2C_MSR_SDF_MASK;

    if (i2c_push(LPI2C_MTDR_CMD(4) | LPI2C_MTDR_DATA((uint32_t)oled_addr << 1)) < 0) goto fail;   // START + address
    if (i2c_push(LPI2C_MTDR_CMD(0) | LPI2C_MTDR_DATA(control)) < 0) goto fail;
    for (i = 0; i < n; i++) {
        if (i2c_push(LPI2C_MTDR_CMD(0) | LPI2C_MTDR_DATA(buf[i])) < 0) goto fail;
    }
    if (i2c_push(LPI2C_MTDR_CMD(2)) < 0) goto fail;                                               // STOP

    t0 = dwt_now();
    while ((LPI2C0->MSR & LPI2C_MSR_SDF_MASK) == 0) {       // wait for STOP to go out
        if (LPI2C0->MSR & LPI2C_MSR_NDF_MASK) goto fail;
        if (dwt_elapsed_us(t0) > I2C_TIMEOUT_US) goto fail;
    }
    if (LPI2C0->MSR & LPI2C_MSR_NDF_MASK) goto fail;
    oled_err = 0;
    return 0;

fail:
    i2c_recover();
    oled_err = -1;
    return -1;
}

static int oled_cmd(uint8_t c)                 { return oled_write(0x00, &c, 1); }
static int oled_data(const uint8_t *d, int n)  { return oled_write(0x40, d, n); }

// ---------------- SSD1306 ----------------
static const uint8_t INIT_SEQ[] = {
    0xAE,              // display off
    0xD5, 0x80,        // clock divide
    0xA8, OLED_HEIGHT - 1,   // multiplex ratio
    0xD3, 0x00,        // display offset
    0x40,              // start line 0
    0x8D, 0x14,        // charge pump on
    0x20, 0x02,        // page addressing mode
    0xA1,              // segment remap (column 127 = SEG0)
    0xC8,              // COM scan direction remapped
    0xDA, (OLED_HEIGHT == 64) ? 0x12 : 0x02,   // COM pins
    0x81, 0xCF,        // contrast
    0xD9, 0xF1,        // precharge
    0xDB, 0x40,        // VCOMH
    0xA4,              // resume from RAM
    0xA6,              // normal (not inverted)
    0x2E,              // scroll off
    0xAF,              // display on
};

static int oled_set_pos(uint8_t page, uint8_t x)
{
    uint8_t c[3] = { (uint8_t)(0xB0 | (page & 0x07)), (uint8_t)(0x00 | (x & 0x0F)), (uint8_t)(0x10 | (x >> 4)) };
    return oled_write(0x00, c, 3);
}

int OLED_init(void)
{
    uint8_t probe = 0xAE;

    LPI2C0_init();
    delay_ms(100);                                         // display power-up time

    oled_addr = 0x3C;
    if (oled_write(0x00, &probe, 1) < 0) {                 // no ACK at 0x3C -> try 0x3D
        oled_addr = 0x3D;
        if (oled_write(0x00, &probe, 1) < 0) {
            return -1;
        }
    }
    if (oled_write(0x00, INIT_SEQ, (int)sizeof(INIT_SEQ)) < 0) return -1;
    OLED_clear();
    return oled_err;
}

void OLED_clear(void)
{
    static const uint8_t zeros[32] = {0};
    for (uint8_t p = 0; p < OLED_ROWS; p++) {
        oled_set_pos(p, 0);
        for (int k = 0; k < OLED_WIDTH / 32; k++) {
            oled_data(zeros, 32);
        }
    }
}

void OLED_puts(uint8_t row, uint8_t col, const char *s)
{
    uint8_t glyph[6];
    if (row >= OLED_ROWS) return;
    oled_set_pos(row, (uint8_t)(col * 6));
    while (*s && col < OLED_COLS) {
        uint8_t c = (uint8_t)*s++;
        if (c < 0x20 || c > 0x7E) c = '?';
        for (int i = 0; i < 5; i++) glyph[i] = FONT5X7[c - 0x20][i];
        glyph[5] = 0x00;                                   // 1 pixel gap
        if (oled_data(glyph, 6) < 0) return;
        col++;
    }
}

void OLED_put_uint(uint8_t row, uint8_t col, uint32_t v, uint8_t width)
{
    char buf[12];
    int  i = 11;
    buf[i] = '\0';
    do {
        buf[--i] = (char)('0' + v % 10);
        v /= 10;
    } while (v && i > 0);
    while (i > 0 && (11 - i) < width) buf[--i] = ' ';     // pad on the left
    OLED_puts(row, col, &buf[i]);
}

void OLED_put_int(uint8_t row, uint8_t col, int32_t v, uint8_t width)
{
    if (v < 0) {
        OLED_puts(row, col, "-");
        OLED_put_uint(row, (uint8_t)(col + 1), (uint32_t)(-v), (uint8_t)(width ? width - 1 : 0));
    } else {
        OLED_put_uint(row, col, (uint32_t)v, width);
    }
}

static uint8_t dbl4(uint8_t n)                              // 4 bits -> 8 bits, every bit doubled
{
    uint8_t r = 0;
    for (int i = 0; i < 4; i++) if (n & (1u << i)) r |= (uint8_t)(3u << (2 * i));
    return r;
}

void OLED_puts2x(uint8_t row, uint8_t col, const char *s)
{
    uint8_t top[12], bot[12];
    uint8_t x = (uint8_t)(col * 12);

    if (row + 1 >= OLED_ROWS) return;
    while (*s && x + 12 <= OLED_WIDTH) {
        uint8_t c = (uint8_t)*s++;
        if (c < 0x20 || c > 0x7E) c = '?';
        for (int i = 0; i < 5; i++) {
            uint8_t b = FONT5X7[c - 0x20][i];
            top[2 * i] = top[2 * i + 1] = dbl4(b & 0x0F);
            bot[2 * i] = bot[2 * i + 1] = dbl4(b >> 4);
        }
        top[10] = top[11] = bot[10] = bot[11] = 0;
        oled_set_pos(row, x);
        if (oled_data(top, 12) < 0) return;
        oled_set_pos((uint8_t)(row + 1), x);
        if (oled_data(bot, 12) < 0) return;
        x = (uint8_t)(x + 12);
    }
}

// ---------------- frame buffer ----------------
static uint8_t fb[OLED_ROWS][OLED_WIDTH];

void OLED_fb_clear(void)
{
    for (int p = 0; p < OLED_ROWS; p++)
        for (int x = 0; x < OLED_WIDTH; x++) fb[p][x] = 0;
}

void OLED_fb_pixel(int x, int y, int on)
{
    if (x < 0 || x >= OLED_WIDTH || y < 0 || y >= OLED_HEIGHT) return;
    if (on) fb[y >> 3][x] |= (uint8_t)(1u << (y & 7));
    else    fb[y >> 3][x] &= (uint8_t)~(1u << (y & 7));
}

void OLED_fb_line(int x0, int y0, int x1, int y1, int on)  // Bresenham
{
    int dx = (x1 > x0) ? x1 - x0 : x0 - x1, sx = (x0 < x1) ? 1 : -1;
    int dy = (y1 > y0) ? y0 - y1 : y1 - y0, sy = (y0 < y1) ? 1 : -1;
    int err = dx + dy, e2;
    for (;;) {
        OLED_fb_pixel(x0, y0, on);
        if (x0 == x1 && y0 == y1) break;
        e2 = 2 * err;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
}

void OLED_fb_rect(int x0, int y0, int x1, int y1, int on)
{
    for (int y = y0; y <= y1; y++)
        for (int x = x0; x <= x1; x++) OLED_fb_pixel(x, y, on);
}

void OLED_fb_flush(uint8_t page0, uint8_t page1, uint8_t x0, uint8_t x1)
{
    if (page1 >= OLED_ROWS) page1 = OLED_ROWS - 1;
    if (x1 >= OLED_WIDTH)   x1 = OLED_WIDTH - 1;
    for (uint8_t p = page0; p <= page1; p++) {
        int x = x0;
        oled_set_pos(p, x0);
        while (x <= x1) {
            int n = x1 - x + 1;
            if (n > 32) n = 32;
            if (oled_data(&fb[p][x], n) < 0) return;
            x += n;
        }
    }
}

int     OLED_last_error(void) { return oled_err; }
uint8_t OLED_address(void)    { return oled_addr; }
