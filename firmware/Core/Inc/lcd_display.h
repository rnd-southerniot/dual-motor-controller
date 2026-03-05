#ifndef LCD_DISPLAY_H
#define LCD_DISPLAY_H

#include <stdint.h>
#include "balance_controller.h"

void LCD_Display_Init(void);
void LCD_Display_Update(float tilt_deg, BalanceState state, float speed0, float speed1);

#endif /* LCD_DISPLAY_H */
