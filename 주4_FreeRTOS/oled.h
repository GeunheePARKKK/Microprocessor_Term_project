// oled.h : SSD1306 OLED (I2C) on kit "OLED(I2C)" block, driven by S32K144 LPI2C0
//  wiring : J34 SCL (pin 1 or 2) -> PTA3 (LPI2C0_SCL, J1-03),  J34 SDA (pin 3 or 4) -> PTA2 (LPI2C0_SDA, J1-01)
//  text   : 8 rows (0..7) x 21 columns (0..20), 6x8 pixel font
#ifndef OLED_H
#define OLED_H

#include <stdint.h>

#define OLED_WIDTH    128
#define OLED_HEIGHT   64         // 0.96" module = 64, 0.91" module = 32
#define OLED_ROWS     (OLED_HEIGHT / 8)
#define OLED_COLS     (OLED_WIDTH / 6)

int  OLED_init(void);                                   // returns 0 on success, -1 if no ACK from the display
void OLED_clear(void);
void OLED_puts(uint8_t row, uint8_t col, const char *s);
void OLED_put_uint(uint8_t row, uint8_t col, uint32_t v, uint8_t width);   // right aligned in 'width' chars
void OLED_put_int(uint8_t row, uint8_t col, int32_t v, uint8_t width);
void OLED_puts2x(uint8_t row, uint8_t col, const char *s);   // double size : rows row and row+1, col in 12 px cells (10 per line)

// graphics : 128 x 64 frame buffer in RAM. draw with OLED_fb_*, then send a part of it with OLED_fb_flush
void OLED_fb_clear(void);
void OLED_fb_pixel(int x, int y, int on);
void OLED_fb_line(int x0, int y0, int x1, int y1, int on);
void OLED_fb_rect(int x0, int y0, int x1, int y1, int on);              // filled, corners included
void OLED_fb_flush(uint8_t page0, uint8_t page1, uint8_t x0, uint8_t x1); // pages page0..page1, columns x0..x1

int  OLED_last_error(void);                             // 0 = ok, -1 = NACK / timeout on last transfer
uint8_t OLED_address(void);                             // 0x3C or 0x3D, whichever answered

#endif
