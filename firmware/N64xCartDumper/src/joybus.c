
/**
 * SPX-License-Identifier: BSD-2-Clause 
 * Copyright (c) 2023 - NopJne
 * 
 * N64CartInterface
 * Enables cartridge reading (0x1000'0000)
 * FlashRam/SRAM support     (0x0800'0000)
 * SI EEPROM support
 */

//Command Description   Console Devices  Tx Bytes Rx Bytes
//0xFF    Reset & info  N64 Cartridge    1        3
//0x04    Read EEPROM   N64 Cartridge    2	      8
//0x05    Write EEPROM  N64 Cartridge    10	      1

#include <stdlib.h>
#include <string.h>
#include "pico/stdlib.h"

#include "pico/platform.h"
#include "hardware/gpio.h"
#include "hardware/pio.h"
#include "joybus.pio.h"
#include "joybus.h"

// Number of times each EEPROM command is sent before the command fails.
#define EEPROM_ATTEMPTS 11

// Number of times a block is written before the write fails, and the time
// the bus is left idle after each write while the EEPROM stores the block.
// The N64 programming manual gives about 15 ms for an EEPROM write.
#define EEPROM_WRITE_ATTEMPTS 4
#define EEPROM_WRITE_TIME_MS 15

// Number of times a block read is repeated until two reads in a row match.
#define EEPROM_READ_ATTEMPTS 4

uint32_t ReadCount = 0;
uint32_t gEepromSize = 0;

void __time_critical_func(convertToPio)(const uint8_t* command, const int len, uint32_t* result, int* resultLen) {
    if (len == 0) {
        *resultLen = 0;
        return;
    }
    *resultLen = len/2 + 1;
    int i;
    for (i = 0; i < *resultLen; i++) {
        result[i] = 0;
    }
    for (i = 0; i < len; i++) {
        for (int j = 0; j < 8; j++) {
            result[i / 2] += 1u << (2 * (8 * (i % 2) + j) + 1);
            result[i / 2] += (uint32_t)(!!(command[i] & (0x80u >> j))) << (2 * (8 * (i % 2) + j));
        }
    }
    // End bit
    result[len / 2] += 3u << (2 * (8 * (len % 2)));
}

PIO pio = pio0;
PIO pio_1 = pio1;
void __time_critical_func(InitEepromClock)(uint clockpin)
{
    gpio_init(clockpin);
    gpio_set_dir(clockpin, GPIO_OUT);

    pio_gpio_init(pio_1, clockpin);

    uint offset_1 = pio_add_program(pio_1, &joybus_program);
    pio_sm_config config1 = joybus_program_get_default_config(offset_1);
    //sm_config_set_out_pins(&config1, clockpin, 1);
    sm_config_set_set_pins(&config1, clockpin, 1);
    sm_config_set_clkdiv(&config1, 5);
    //sm_config_set_out_shift(&config1, true, false, 32);
    //sm_config_set_in_shift(&config1, false, true, 8);
    
    pio_sm_init(pio_1, 1, offset_1 + joybus_offset_clockgen, &config1);
    pio_sm_set_enabled(pio_1, 1, true);
}

// Returns the next byte received from the cart, or 0xFFFFFFFF if no byte
// arrives within 1 ms. A whole byte takes 32 us on the wire.
static uint32_t GetInputWithTimeout(void)
{
    uint32_t start = time_us_32();
    while (pio_sm_is_rx_fifo_empty(pio, 0)) {
        if ((time_us_32() - start) > 1000) {
            return 0xFFFFFFFF;
        }
    }

    return pio_sm_get(pio, 0);
}

pio_sm_config config;
uint piooffset;

// Sends a command of length bytes and reads response_length bytes into
// response. The command is sent up to attempts times in all, until the
// first response byte arrives. Returns false if the first byte never
// arrives or a later byte times out.
static bool __time_critical_func(EepromCommand)(const uint8_t *command, int length, uint8_t *response, int response_length, uint32_t attempts)
{
    uint32_t result[8];
    int resultLen;
    convertToPio(command, length, result, &resultLen);

    uint32_t firstInput = 0xFFFFFFFF;
    for (uint32_t attempt = 0; (attempt < attempts) && (firstInput == 0xFFFFFFFF); attempt += 1) {
        // pio_sm_init() also clears the FIFOs of any late response.
        pio_sm_set_enabled(pio, 0, false);
        pio_sm_init(pio, 0, piooffset + joybus_offset_outmode, &config);
        pio_sm_set_enabled(pio, 0, true);

        for (int i = 0; i < resultLen; i++) pio_sm_put_blocking(pio, 0, result[i]);

        firstInput = GetInputWithTimeout();
    }

    if (firstInput == 0xFFFFFFFF) {
        return false;
    }

    response[0] = (uint8_t)firstInput;
    for (int i = 1; i < response_length; i += 1) {
        uint32_t input = GetInputWithTimeout();
        if (input == 0xFFFFFFFF) {
            return false;
        }

        response[i] = (uint8_t)input;
    }

    return true;
}

void __time_critical_func(InitEeprom)(uint dataPin)
{
    gpio_init(dataPin);
    gpio_set_dir(dataPin, GPIO_IN);
    gpio_pull_up(dataPin);

    sleep_us(100); // Stabilize voltages

    pio_gpio_init(pio, dataPin);

    piooffset = pio_add_program(pio, &joybus_program);
    config = joybus_program_get_default_config(piooffset);
    sm_config_set_in_pins(&config, dataPin);
    sm_config_set_out_pins(&config, dataPin, 1);
    sm_config_set_set_pins(&config, dataPin, 1);
    sm_config_set_clkdiv(&config, 5);
    sm_config_set_out_shift(&config, true, false, 32);
    sm_config_set_in_shift(&config, false, true, 8);

    pio_sm_init(pio, 0, piooffset, &config);
    pio_sm_set_enabled(pio, 0, true);

    // Send the info command. The response is 0x00, then 0x80 for a 4 Kbit
    // or 0xC0 for a 16 Kbit EEPROM, then a status byte. The command is
    // retried, so a single missed response at power-up does not hide the
    // EEPROM until the next power cycle.
    //
    // The two types differ in one bit. A 4 Kbit EEPROM taken as 16 Kbit
    // repeats its 64 blocks through the 2048-byte file, and a 2048-byte
    // save written to it overwrites the first 512 bytes with the last 512,
    // so the command is repeated until two responses match. The status
    // byte is not compared.
    ReadCount = 0;
    gEepromSize = 0;
    const uint8_t infoCommand[] = {0x00};
    uint8_t info[3];
    uint8_t check[3];
    bool infoKnown = false;
    if (EepromCommand(infoCommand, sizeof(infoCommand), info, sizeof(info), EEPROM_ATTEMPTS)) {
        for (uint32_t attempt = 0; attempt < EEPROM_READ_ATTEMPTS; attempt += 1) {
            sleep_us(200);
            if (!EepromCommand(infoCommand, sizeof(infoCommand), check, sizeof(check), EEPROM_ATTEMPTS)) {
                break;
            }

            if (memcmp(check, info, 2) == 0) {
                infoKnown = true;
                break;
            }

            memcpy(info, check, sizeof(info));
        }
    }

    if (infoKnown && (info[0] == 0)) {
        if (info[1] == 0x80) {
            // 4K Eeprom.
            ReadCount = 64;
            gEepromSize = 512;
        } else if (info[1] == 0xC0) {
            // 16K Eeprom.
            ReadCount = 256;
            gEepromSize = 512 * 4;
        }
    }
}

// Reads one 8-byte block until two reads in a row match. Returns false if
// a read fails, or if the reads differ EEPROM_READ_ATTEMPTS times.
static bool __time_critical_func(ReadEepromBlock)(uint8_t block, uint8_t *data)
{
    const uint8_t readCommand[] = {0x04, block};
    uint8_t check[8];
    sleep_us(200);
    if (!EepromCommand(readCommand, sizeof(readCommand), data, 8, EEPROM_ATTEMPTS)) {
        return false;
    }

    for (uint32_t attempt = 0; attempt < EEPROM_READ_ATTEMPTS; attempt += 1) {
        sleep_us(200);
        if (!EepromCommand(readCommand, sizeof(readCommand), check, sizeof(check), EEPROM_ATTEMPTS)) {
            return false;
        }

        if (memcmp(check, data, sizeof(check)) == 0) {
            return true;
        }

        memcpy(data, check, sizeof(check));
    }

    return false;
}

bool __time_critical_func(ReadEepromData)(uint32_t offset, uint8_t *buffer)
{
    if (gEepromSize == 0) {
        return false;
    }

    for (uint32_t ReadIndex = 0; ReadIndex < 64; ReadIndex += 1) {
        if (!ReadEepromBlock((uint8_t)(ReadIndex + offset), &buffer[ReadIndex * 8])) {
            return false;
        }
    }

    return true;
}

// Sends the write command for one 8-byte block and waits for the write
// cycle. On the 16 Kbit EEPROM of a Yoshi's Story cart, a write also
// rewrites the other block of the 16-byte row, which keeps its contents
// only if it was the last block read before the write command; otherwise
// its byte 0 becomes 0xFF. The other block is therefore read just before
// the write command.
//
// The write command is sent once. If the reply is lost, the EEPROM may
// have started the write cycle, so the next command is sent only after
// EEPROM_WRITE_TIME_MS in either case. Returns false if the other block
// cannot be read or the reply is 0x80 (busy).
static bool __time_critical_func(SendEepromWrite)(uint8_t block, const uint8_t *data)
{
    const uint8_t otherCommand[] = {0x04, (uint8_t)(block ^ 1u)};
    uint8_t other[8];
    uint8_t writeCommand[10] = {0x05, block};
    memcpy(&writeCommand[2], data, 8);

    sleep_us(200);
    if (!EepromCommand(otherCommand, sizeof(otherCommand), other, sizeof(other), EEPROM_ATTEMPTS)) {
        return false;
    }

    sleep_us(200);
    uint8_t status;
    bool replied = EepromCommand(writeCommand, sizeof(writeCommand), &status, 1, 1);
    sleep_ms(EEPROM_WRITE_TIME_MS);
    return !replied || (status == 0);
}

// Writes one 8-byte block and reads it back after the write cycle. A block
// that already holds the data is not written again. The write is repeated
// until the block reads back correctly and the other block of the row
// still holds its contents from before the first write. If a write changed
// the other block, its original contents are written back before the next
// write of this block. Each of the two blocks is written at most
// EEPROM_WRITE_ATTEMPTS times, so that a failed write of this block does
// not use up the writes that restore the other block.
static bool __time_critical_func(WriteEepromBlock)(uint8_t block, const uint8_t *data)
{
    uint8_t readback[8];
    uint8_t other[8];
    uint8_t otherAfter[8];
    if (!ReadEepromBlock(block, readback)) {
        return false;
    }

    if (memcmp(readback, data, sizeof(readback)) == 0) {
        return true;
    }

    if (!ReadEepromBlock(block ^ 1u, other)) {
        return false;
    }

    bool blockCorrect = false;
    bool otherCorrect = true;
    uint32_t blockWrites = 0;
    uint32_t otherWrites = 0;
    while (true) {
        // SendEepromWrite() reads the block that is not written just before
        // the write command, so a write of one block keeps the data of the
        // other.
        bool sent;
        if (!otherCorrect) {
            if (otherWrites == EEPROM_WRITE_ATTEMPTS) {
                return false;
            }

            otherWrites += 1;
            sent = SendEepromWrite(block ^ 1u, other);
        } else {
            if (blockWrites == EEPROM_WRITE_ATTEMPTS) {
                return false;
            }

            blockWrites += 1;
            sent = SendEepromWrite(block, data);
        }

        if (!sent) {
            continue;
        }

        // A read that fails counts as a mismatch, so that a timeout does
        // not end the write before a changed other block is restored.
        otherCorrect = ReadEepromBlock(block ^ 1u, otherAfter) &&
                       (memcmp(otherAfter, other, sizeof(other)) == 0);
        blockCorrect = ReadEepromBlock(block, readback) &&
                       (memcmp(readback, data, sizeof(readback)) == 0);
        if (blockCorrect && otherCorrect) {
            return true;
        }
    }
}

bool __time_critical_func(WriteEepromData)(uint32_t offset, uint8_t *buffer)
{
    if (gEepromSize == 0) {
        return false;
    }

    for (uint32_t WriteIndex = 0; WriteIndex < 64; WriteIndex += 1) {
        if (!WriteEepromBlock((uint8_t)(WriteIndex + offset), &buffer[WriteIndex * 8])) {
            return false;
        }

        sleep_us(200);
    }

    return true;
}
