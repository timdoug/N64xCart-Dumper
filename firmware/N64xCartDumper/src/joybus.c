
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
// cannot be read, and the write command is then not sent. The reply, 0x00
// or 0x80 (busy), is not used. Whether the write took effect is taken
// from the read-back of the block.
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
    EepromCommand(writeCommand, sizeof(writeCommand), &status, 1, 1);
    sleep_ms(EEPROM_WRITE_TIME_MS);
    return true;
}

// A write command with a bad bit in the block number stores the data in
// another block and leaves its own block as it was. Each write command is
// sent only to a block that holds other data, so if the block reads back
// with the data after the command, the command went to that block. The
// other write commands since the last matching comparison are recorded
// here, with the block number and the data. gEepromSuspectCount counts
// past EEPROM_SUSPECTS, and EepromBlockExplained() then returns false for
// every block.
#define EEPROM_SUSPECTS 8u
static uint8_t gEepromSuspectBlock[EEPROM_SUSPECTS];
static uint8_t gEepromSuspectData[EEPROM_SUSPECTS][8];
static uint32_t gEepromSuspectCount = 0;

static void EepromSuspect(uint8_t block, const uint8_t *data)
{
    if (gEepromSuspectCount < EEPROM_SUSPECTS) {
        gEepromSuspectBlock[gEepromSuspectCount] = block;
        memcpy(gEepromSuspectData[gEepromSuspectCount], data, 8);
    }

    if (gEepromSuspectCount <= EEPROM_SUSPECTS) {
        gEepromSuspectCount += 1;
    }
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
        // The block of a write command is recorded by EepromSuspect()
        // unless it reads back with the data afterwards.
        bool sent;
        bool restore = !otherCorrect;
        if (restore) {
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
        if (restore && !otherCorrect) {
            EepromSuspect(block ^ 1u, other);
        } else if (!restore && !blockCorrect) {
            EepromSuspect(block, data);
        }

        if (blockCorrect && otherCorrect) {
            return true;
        }
    }
}

// Number of times the whole EEPROM is compared after a sector write.
#define EEPROM_VERIFY_PASSES 4

// Number of blocks that may differ in one comparison. A write command
// with a bad bit in the block number changes one block, and on a 16 Kbit
// EEPROM also byte 0 of the other block of its row.
#define EEPROM_REPAIR_BLOCKS 4

// Image of the whole EEPROM with the data of every sector write since the
// last write that ended with a matching comparison. Valid while
// gEepromImagePending is set. gEepromUnsettled marks the blocks of a
// failed sector write that were not read back with the new data, so that
// the cart may hold the old or the new data in them.
static uint8_t gEepromImage[2048];
static bool gEepromImagePending = false;
static bool gEepromUnsettled[256];

// Reads the whole EEPROM until two passes in a row match. Each block of a
// pass is read until two reads match, but two matching bad reads of a
// block would put wrong data in the image, and the comparison after a
// write would then write it to the cart. Returns false if a read fails or
// the passes differ EEPROM_READ_ATTEMPTS times.
static bool ReadEepromImage(uint8_t *image)
{
    // Static, to keep the stack within PICO_STACK_SIZE.
    static uint8_t check[2048];
    for (uint32_t address = 0; address < gEepromSize; address += 512) {
        if (!ReadEepromData(address / 8, &image[address])) {
            return false;
        }
    }

    for (uint32_t attempt = 0; attempt < EEPROM_READ_ATTEMPTS; attempt += 1) {
        for (uint32_t address = 0; address < gEepromSize; address += 512) {
            if (!ReadEepromData(address / 8, &check[address])) {
                return false;
            }
        }

        if (memcmp(check, image, gEepromSize) == 0) {
            return true;
        }

        memcpy(image, check, gEepromSize);
    }

    return false;
}

// Returns true if block d, read from the cart as cart, which differs from
// its image, can be the result of a recorded write command. With one bad
// bit in its block number, a write command stores its data in the block at
// that block number. On a 16 Kbit EEPROM, the write also sets byte 0 of
// the other block of that row to 0xFF, since that block was not the last
// one read. A data bit that read wrong through the image read gives other
// differences, which do not count, so the comparison fails without
// writing the bad bit to the save.
static bool EepromBlockExplained(uint32_t d, const uint8_t *cart, const uint8_t *image)
{
    if (gEepromSuspectCount > EEPROM_SUSPECTS) {
        return false;
    }

    for (uint32_t n = 0; n < gEepromSuspectCount; n += 1) {
        for (uint32_t bit = 1; bit < (gEepromSize / 8u); bit <<= 1) {
            uint32_t target = gEepromSuspectBlock[n] ^ bit;
            if ((target == d) && (memcmp(cart, gEepromSuspectData[n], 8) == 0)) {
                return true;
            }

            if (((target ^ 1u) == d) && (cart[0] == 0xFF) && (memcmp(&cart[1], &image[1], 7) == 0)) {
                return true;
            }
        }
    }

    return false;
}

// Ends a failed sector write. Without a recorded command, the blocks
// outside the sector are unchanged, and the image is dropped, so that the
// next write reads it again.
static bool EepromWriteFailed(void)
{
    if (gEepromSuspectCount == 0) {
        gEepromImagePending = false;
    }

    return false;
}

// Writes the 64 blocks from block offset. With a bad bit in the block
// number of a write command, the data is stored in another block, and only
// the missing write is seen in the read-back of WriteEepromBlock(). The
// whole EEPROM is therefore read before the first write command. A write
// command whose block reads back with the data went to that block, and
// the other blocks are then unchanged. After any other write command,
// recorded by EepromSuspect(), the whole EEPROM is compared with the image
// and the new data. A block outside the sector that differs is written
// again only if the difference counts for EepromBlockExplained() and at
// most EEPROM_REPAIR_BLOCKS blocks differ. Otherwise the image or the
// reads are wrong, and the write fails without a repair.
//
// Two matching bad reads of a block can make WriteEepromBlock() skip a
// block that differs, or keep a wrong copy of the other block of the row
// and write it back. The other block of a row is in the same sector, so
// after every write, at least the sector is compared with the data of the
// host, and a block of it that differs is written again. That data does
// not come from a read of the cart, so a bad read cannot put wrong data
// in it. The comparison is repeated until it matches, up to
// EEPROM_VERIFY_PASSES times.
//
// A sector that already holds the data is not written, and the whole
// EEPROM is then not read. That skips the comparison, so the sector must
// match in two separate reads, and two matching bad reads of a block
// cannot hide a change.
//
// After a failed write with a recorded command, other blocks of the cart
// may still be wrong, so the image is kept. The next write adds its data
// to that image and runs the comparison even if its sector already holds
// the data, until a comparison matches. The blocks of the failed write
// that were not read back with the new data are left out of the
// comparison, so that the data of a failed write is never written by a
// later one. After a failed write without a recorded command, the other
// blocks are unchanged, and the image is dropped.
bool __time_critical_func(WriteEepromData)(uint32_t offset, uint8_t *buffer)
{
    if (gEepromSize == 0) {
        return false;
    }

    if (!gEepromImagePending) {
        // The image is free until the first write command, so it holds the
        // sector for the check.
        bool unchanged = true;
        for (uint32_t read = 0; unchanged && (read < 2); read += 1) {
            if (!ReadEepromData(offset, gEepromImage)) {
                return false;
            }

            unchanged = (memcmp(gEepromImage, buffer, 512) == 0);
        }

        if (unchanged) {
            return true;
        }

        if (!ReadEepromImage(gEepromImage)) {
            return false;
        }

        gEepromSuspectCount = 0;
        memset(gEepromUnsettled, 0, sizeof(gEepromUnsettled));
    }

    memcpy(&gEepromImage[offset * 8], buffer, 512);
    gEepromImagePending = true;
    bool written = true;
    for (uint32_t WriteIndex = 0; WriteIndex < 64; WriteIndex += 1) {
        uint32_t block = WriteIndex + offset;
        gEepromUnsettled[block] = true;
    }

    for (uint32_t WriteIndex = 0; WriteIndex < 64; WriteIndex += 1) {
        uint32_t block = WriteIndex + offset;
        if (!WriteEepromBlock((uint8_t)block, &gEepromImage[block * 8])) {
            written = false;
            break;
        }

        gEepromUnsettled[block] = false;
        sleep_us(200);
    }

    if (!written && (gEepromSuspectCount == 0)) {
        return EepromWriteFailed();
    }

    for (uint32_t pass = 0; pass < EEPROM_VERIFY_PASSES; pass += 1) {
        bool whole = (gEepromSuspectCount != 0);
        uint32_t first = whole ? 0 : offset;
        uint32_t end = whole ? (gEepromSize / 8) : (offset + 64);
        uint32_t differ[EEPROM_REPAIR_BLOCKS];
        uint32_t count = 0;
        bool rewritten = false;
        for (uint32_t block = first; block < end; block += 1) {
            uint8_t data[8];
            const uint8_t *image = &gEepromImage[block * 8];
            if (!ReadEepromBlock((uint8_t)block, data)) {
                return EepromWriteFailed();
            }

            if (gEepromUnsettled[block] || (memcmp(data, image, sizeof(data)) == 0)) {
                continue;
            }

            if ((block >= offset) && (block < (offset + 64))) {
                rewritten = true;
                if (!WriteEepromBlock((uint8_t)block, image)) {
                    return EepromWriteFailed();
                }

                continue;
            }

            if ((count == EEPROM_REPAIR_BLOCKS) || !EepromBlockExplained(block, data, image)) {
                return EepromWriteFailed();
            }

            differ[count] = block;
            count += 1;
        }

        if ((count == 0) && !rewritten) {
            gEepromImagePending = false;
            gEepromSuspectCount = 0;
            return written;
        }

        for (uint32_t i = 0; i < count; i += 1) {
            if (!WriteEepromBlock((uint8_t)differ[i], &gEepromImage[differ[i] * 8])) {
                return EepromWriteFailed();
            }
        }
    }

    return EepromWriteFailed();
}
