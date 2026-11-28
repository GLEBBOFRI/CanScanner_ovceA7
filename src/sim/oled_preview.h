#ifndef OLED_PREVIEW_H
#define OLED_PREVIEW_H

#include "display/ssd1306.h"
#include "vm/vm_types.h"

void oled_preview_init(ssd1306_t *display);
void oled_preview_render(ssd1306_t *display, const display_slots_t *slots,
                         bool blink_on);
void oled_preview_print(const ssd1306_t *display);

#endif
