/**
 * SPX-License-Identifier: BSD-2-Clause
 *
 * Status LED
 * The LED is driven from the main loop in main.c.
 */

#pragma once

// Turns the LED on at once and keeps it on for a moment after the last
// call. It is called from the USB write callback, because the main loop
// and with it the blink pattern do not run until the callback returns.
void status_led_write_activity(void);
