/**
 * SPX-License-Identifier: BSD-2-Clause 
 * Copyright (c) 2023 - NopJne
 */


#include <stdlib.h>
#include <stdio.h>
#include <string.h>



#include "bsp/board_api.h"
#include "tusb.h"
#include "n64cartinterface.h"
#include "status_led.h"
#include "virtualdisk.h"

//--------------------------------------------------------------------+
// MACRO CONSTANT TYPEDEF PROTYPES
//--------------------------------------------------------------------+

/* Blink pattern
 * - 250 ms  : device not mounted
 * - 1000 ms : device mounted
 * - 2500 ms : device is suspended
 * - on      : the host is writing, or FlashRAM data is not yet written
 *             back to the cart
 * - 100 ms  : a FlashRAM write-back failed, until a later write-back
 *             succeeds
 */
enum  {
  BLINK_WRITE_FAILED = 100,
  BLINK_NOT_MOUNTED = 250,
  BLINK_MOUNTED = 1000,
  BLINK_SUSPENDED = 2500,
};

static uint32_t blink_interval_ms = BLINK_NOT_MOUNTED;

void led_blinking_task(void);

/*------------- MAIN -------------*/
int main(void)
{
  board_init();
  cartio_init();
  // init device stack on configured roothub port
  tud_init(BOARD_TUD_RHPORT);

  while (1)
  {
    tud_task(); // tinyusb device task
    cartio_task();
    led_blinking_task();
  }
}

//--------------------------------------------------------------------+
// Device callbacks
//--------------------------------------------------------------------+

// Invoked when device is mounted
void tud_mount_cb(void)
{
  blink_interval_ms = BLINK_MOUNTED;
  virtualdisk_mounted();
}

// Invoked when device is unmounted
void tud_umount_cb(void)
{
  blink_interval_ms = BLINK_NOT_MOUNTED;
}

// Invoked when usb bus is suspended
// remote_wakeup_en : if host allow us  to perform remote wakeup
// Within 7ms, device must draw an average of current less than 2.5 mA from bus
void tud_suspend_cb(bool remote_wakeup_en)
{
  (void) remote_wakeup_en;
  blink_interval_ms = BLINK_SUSPENDED;
}

// Invoked when usb bus is resumed
void tud_resume_cb(void)
{
  blink_interval_ms = tud_mounted() ? BLINK_MOUNTED : BLINK_NOT_MOUNTED;
}


//--------------------------------------------------------------------+
// BLINKING TASK
//--------------------------------------------------------------------+

// The LED stays on for this long after the last write from the host.
#define WRITE_ACTIVITY_MS 250

static uint32_t write_activity_ms;
static bool write_activity;

void status_led_write_activity(void)
{
  board_led_write(true);
  write_activity = true;
  write_activity_ms = board_millis();
}

void led_blinking_task(void)
{
  static uint32_t start_ms = 0;
  static bool led_state = false;

  // Keep the LED on while the host writes and until any cached FlashRAM
  // data is written back to the cart, then resume the blink pattern. A
  // failed write-back, which can happen in cartio_task() after the host
  // has finished writing, replaces the pattern with a fast blink.
  if (write_activity && ((board_millis() - write_activity_ms) >= WRITE_ACTIVITY_MS)) {
    write_activity = false;
  }

  bool failed = FlashRamFailed();
  if (!failed && (write_activity || FlashRamPending())) {
    board_led_write(true);
    start_ms = board_millis();
    led_state = false;
    return;
  }

  uint32_t interval_ms = failed ? BLINK_WRITE_FAILED : blink_interval_ms;

  // Blink every interval ms
  if ( board_millis() - start_ms < interval_ms) return; // not enough time
  start_ms += interval_ms;

  board_led_write(led_state);
  led_state = 1 - led_state; // toggle
}
