/**
 * SPX-License-Identifier: BSD-2-Clause 
 * Copyright (c) 2023 - NopJne
 * 
 * N64CartInterface
 * Enables cartridge reading (0x1000'0000)
 * FlashRam/SRAM support     (0x0800'0000)
 * SI EEPROM support
 */

#pragma once

#include "joybus.h"

#define N64_EEPROM_DAT (24)
#define N64_EEPROM_CLK (25)
#define N64_WRITE      (18)
#define N64_READ       (19)
#define N64_CIC_DCLK   (20)
#define N64_CIC_DIO    (21)
#define N64_COLD_RESET (22)
#define N64_ALEL       (16)
#define N64_ALEH       (17)

// Connected to cart connector pin 44 (net ALEL_H_INT1) on hardware v2.1
// and unconnected on v1.1. The firmware leaves it an input.
#define N64_PIN44      (28)

#define READ_LOW_DELAY_NS (133 / 4) // 133 = 1us 1us / 5 = ~300ns

enum CIC_TYPES {
    CIC_TYPE_PAL = 0,
    CIC_TYPE_NTSC = 1,
    CIC_TYPE_INVALID = 0xFF,
};

void cartio_init(void);
void set_address(uint32_t address);
uint16_t read16();
void write32(uint32_t value);
void write16(uint16_t value);
bool FlashRamWrite512B(uint32_t address, unsigned char *buffer, bool flip);

// Returns false if repeated reads of a page do not match.
bool FlashRamRead512B(uint32_t address, uint16_t *buffer, bool flip);

// Writes any cached FlashRAM sector back to the cart. Returns false if the
// write-back fails. After a failure, the sector stays cached, reads of the
// save return the cached data, and the next call writes it back again.
bool FlashRamFlush(void);

// Returns true while the cached FlashRAM sector holds data that has not
// been written back to the cart.
bool FlashRamPending(void);

// Returns true after a FlashRAM write-back has failed. All later FlashRAM
// writes fail until a FlashRamFlush() call succeeds.
bool FlashRamFailed(void);

// Background work for the main loop: writes back a partly written FlashRAM
// sector once the host has stopped writing for a moment.
void cartio_task(void);
// Writes 512 bytes of SRAM at an offset into the save, and repeats the
// write until the data reads back. The whole SRAM is then compared with
// an image of the save. Returns false if the data never reads back or the
// comparison fails.
bool SRAMWrite512B(uint32_t address, unsigned char *buffer, bool flip);

// Reads 512 bytes of SRAM at an offset into the save until two reads in a
// row match. Returns false if they never do.
bool SRAMRead512B(uint32_t address, uint16_t *buffer, bool flip);

// Reads 512 bytes of ROM at an offset into the ROM until two reads in a
// row match, each followed by a good read of the ROM header. Returns false
// if they never do.
bool RomRead512B(uint32_t offset, uint16_t *buffer);

extern uint32_t gRomSize;
extern uint32_t gFramPresent;
extern uint32_t gSRAMPresent;

// Set if the save was not restored after the FlashRAM probe at power-up:
// the first 4 bytes did not read back, or the whole SRAM could not be read
// before the probe or did not match that read after the restore.
extern bool gSRAMRestoreFailed;

// Set if the cart returned the FlashRAM ID with a flash type outside the
// known types. The cart is then listed without a save file.
extern bool gFlashUnknown;

// Set if the first 4 bytes of SRAM read differently each time at
// power-up, read as an undriven bus while the rest of the save address
// space reads as data, or differ from the read of the whole SRAM before
// the probe. It is also set if that read fails on a cart addressed in
// bytes. The FlashRAM probe is then skipped, and the cart is listed
// without a save RAM file.
extern bool gSaveRamUnstable;

// Set if the two words read after the FlashRAM probe differ each time.
// The save type is then unknown, the cart is listed without a save RAM
// file, and gSRAMRestoreFailed is set if the original bytes did not read
// back after the restore.
extern bool gProbeUnstable;

// Set if the EEPROM answered the info command at power-up but the first
// read failed. The EEPROM files are then not listed.
extern bool gEepromReadFailed;

// The first 4 bytes of SRAM before the FlashRAM probe, valid unless
// gSaveRamUnstable is set. They are printed in the cart report after a
// failed restore, so that they can be written back by hand.
extern uint32_t gSaveHead;
extern uint8_t gFlashType;
extern uint32_t gCICType;
extern uint16_t gGameTitle[0x16];
extern uint16_t gGameCode[6];
extern uint32_t gChecksum;
extern const char* gCICName;

static inline uint16_t flip16(uint16_t value)
{
    return (uint16_t)((uint16_t)(value) << 8) | (((uint16_t)value) >> 8);
}
