#include "lcd_display.h"
#include "stm32f429i_discovery_lcd.h"
#include <stdio.h>
#include <string.h>

/* Use BSP-defined LCD_FRAME_BUFFER if available, else define it */
#ifndef LCD_FRAME_BUFFER
#define LCD_FRAME_BUFFER  0xD0000000U
#endif

void LCD_Display_Init(void)
{
    BSP_LCD_Init();
    BSP_LCD_LayerDefaultInit(0, LCD_FRAME_BUFFER);
    BSP_LCD_SelectLayer(0);
    BSP_LCD_DisplayOn();
    BSP_LCD_Clear(LCD_COLOR_BLACK);

    /* Static labels */
    BSP_LCD_SetFont(&Font16);
    BSP_LCD_SetBackColor(LCD_COLOR_BLACK);
    BSP_LCD_SetTextColor(LCD_COLOR_LIGHTGRAY);
    BSP_LCD_DisplayStringAt(0, 10, (uint8_t *)"DUAL MOTOR CTRL", CENTER_MODE);

    BSP_LCD_SetFont(&Font12);
    BSP_LCD_DisplayStringAt(0, 100, (uint8_t *)"State:", LEFT_MODE);
    BSP_LCD_DisplayStringAt(0, 150, (uint8_t *)"M1 CPS:", LEFT_MODE);
    BSP_LCD_DisplayStringAt(0, 180, (uint8_t *)"M2 CPS:", LEFT_MODE);
}

void LCD_Display_Update(float tilt_deg, BalanceState state, float speed0, float speed1)
{
    char buf[24];

    /* Tilt angle — large font, centered */
    BSP_LCD_SetFont(&Font24);
    BSP_LCD_SetBackColor(LCD_COLOR_BLACK);
    BSP_LCD_SetTextColor(LCD_COLOR_WHITE);

    int tilt_int = (int)tilt_deg;
    int tilt_frac = (int)(tilt_deg * 10.0f) % 10;
    if (tilt_frac < 0) tilt_frac = -tilt_frac;
    snprintf(buf, sizeof(buf), "%+4d.%d deg  ", tilt_int, tilt_frac);
    BSP_LCD_DisplayStringAt(0, 50, (uint8_t *)buf, CENTER_MODE);

    /* Balance state — color-coded */
    BSP_LCD_SetFont(&Font16);
    uint32_t color;
    const char *state_str;
    switch (state) {
        case BAL_BALANCING: color = LCD_COLOR_GREEN;  state_str = "BALANCING"; break;
        case BAL_ARMING:    color = LCD_COLOR_YELLOW; state_str = "ARMING   "; break;
        case BAL_FALLEN:    color = LCD_COLOR_RED;    state_str = "FALLEN   "; break;
        default:            color = LCD_COLOR_GRAY;   state_str = "IDLE     "; break;
    }
    BSP_LCD_SetTextColor(color);
    BSP_LCD_DisplayStringAt(80, 100, (uint8_t *)state_str, LEFT_MODE);

    /* Motor speeds */
    BSP_LCD_SetFont(&Font12);
    BSP_LCD_SetTextColor(LCD_COLOR_CYAN);

    snprintf(buf, sizeof(buf), "%+5d   ", (int)speed0);
    BSP_LCD_DisplayStringAt(80, 150, (uint8_t *)buf, LEFT_MODE);

    snprintf(buf, sizeof(buf), "%+5d   ", (int)speed1);
    BSP_LCD_DisplayStringAt(80, 180, (uint8_t *)buf, LEFT_MODE);
}
