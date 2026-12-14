/**
 * SPX-License-Identifier: BSD-2-Clause 
 * Copyright (c) 2023 - NopJne
 * 
 * Joybus
 * Provides SI joybus support for EEPROM interaction.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

void InitEeprom(uint dataPin);
void InitEepromClock(uint clockpin);

// Each call transfers 64 blocks (512 bytes) starting at block offset.
// Both return false if an EEPROM command times out. WriteEepromData also
// returns false if a block does not read back as written, or if a block
// outside the 64 blocks changed and could not be written back.
bool ReadEepromData(uint32_t offset, uint8_t *buffer);
bool WriteEepromData(uint32_t offset, uint8_t *buffer);

extern uint32_t gEepromSize;