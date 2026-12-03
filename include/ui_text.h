#ifndef UI_TEXT_H
#define UI_TEXT_H

#include <3ds.h>

/* Draws a line of text using main.c's per-frame text buffer. */
void ui_text(float x, float y, float scale, u32 color, u32 flags, const char *text);

#endif /* UI_TEXT_H */
