/* SPDX-License-Identifier: BSD-3-Clause */
#ifndef FOC_CONSOLE_H
#define FOC_CONSOLE_H
#include <stdbool.h>
#define CONSOLE_LINE_SIZE 192U
bool console_init_pins(void);
void console_flush(void);
bool console_ready(void);
void console_send(const char *line, unsigned len);
int console_read_char(void);
#endif
