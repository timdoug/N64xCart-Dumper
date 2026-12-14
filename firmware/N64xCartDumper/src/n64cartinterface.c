/**
 * SPX-License-Identifier: BSD-2-Clause 
 * Copyright (c) 2023 - NopJne
 * 
 * N64CartInterface
 * Enables cartridge reading (0x1000'0000)
 * FlashRam/SRAM support     (0x0800'0000)
 * SI EEPROM support
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <string.h>
#include "pico/stdlib.h"
#include "n64cartinterface.h"
#include "joybus.h"

#define LATCH_DELAY_US 1
// Time each address half is driven before the ALE edge that latches it,
// in cycles of the 125 MHz system clock (8 ns). The N64 holds ALE_H high
// for at least 112 ns and lowers ALE_L 112 ns after ALE_H. Without an
// explicit delay, the setup time depends on the code the compiler
// generates, and was as short as 80 ns.
#define ADDRESS_SETUP_CYCLES 20

// Upper bounds for FlashRAM operations. On timeout the USB command fails,
// so a removed cart or a bad contact cannot hang the firmware.
#define FLASHRAM_ERASE_TIMEOUT_US   (5u * 1000u * 1000u)
#define FLASHRAM_PROGRAM_TIMEOUT_US (1000u * 1000u)

#define CART_ADDRESS_START (0x10000000)
#define SRAM_ADDRESS_START (0x08000000)
uint32_t readarr[32768];

// CRC-32 of the IPL3 (ROM offsets 0x40-0xFFF). The CRC_NUS_* values are
// over the halfword-swapped bytes that read16() stores; the comments give
// the same CRCs over big-endian (z64) bytes. The CRC_Z64_* values are over
// big-endian bytes only, and CRC_Z64_5101 covers only ROM offsets
// 0x40-0xBFF.
#define CRC_NUS_6101 0x9AF30466 //0x6170A4A1
#define CRC_NUS_6102 0x6D089C64 //0x90BB6CB5
#define CRC_NUS_6103 0x211BA9FB //0x0B050EE0
#define CRC_NUS_6105 0x520D9ABB //0x98BC2C86
#define CRC_NUS_6106 0x266C376C //0xACC8580A
#define CRC_Z64_5101 0x587BD543
#define CRC_Z64_7102 0x009E9EA3
#define CRC_Z64_5167 0x0E018159 // 64DD conversion hacks
#define CRC_iQue_1 0xCD19FEF1
#define CRC_iQue_2 0xB98CED9A
#define CRC_iQue_3 0xE71C2766
#define CRC_NUS_7101 0x12706049

uint32_t address_pin_mask = 0;
static char gpio_is_output = 0;
uint32_t gRomSize = 64 * 1024 * 1024;
uint32_t gFramPresent = 0;
uint32_t gSRAMPresent = 1;
bool gSRAMRestoreFailed = false;
bool gFlashUnknown = false;
bool gSaveRamUnstable = false;
bool gProbeUnstable = false;
bool gEepromReadFailed = false;
uint32_t gSaveHead = 0;
uint8_t gFlashType = 0;
uint32_t gCICType = 0xFF;
uint16_t gGameTitle[0x16];
uint16_t gGameCode[6];
uint32_t gChecksum;
const char* gCICName;

void set_ad_input() {
    for(uint32_t i = 0; i < 16; i++) {
        gpio_init(i);
        gpio_set_dir(i, GPIO_IN);
    }

    gpio_is_output = 0;
}

void set_ad_output() {
    for(uint32_t i = 0; i < 16; i++) {
        gpio_init(i);
        gpio_set_dir(i, GPIO_OUT);
    }

    gpio_is_output = 1;
}

uint32_t CrcTable[256];
bool TableBuilt = false;

// Adds one byte to a CRC-32. Start with 0xFFFFFFFF and invert the result.
static uint32_t si_crc32_update(uint32_t c, uint8_t byte) {
    // No need to recompute the table on every invocation.
    if (TableBuilt == false) {
        for (unsigned n = 0; n < 256; n++) {
            uint32_t t = (uint32_t) n;
            for (unsigned k = 0; k < 8; k++) {
                if (t & 1) {
                    t = 0xEDB88320L ^ (t >> 1);
                } else {
                    t = t >> 1;
                }
            }

            CrcTable[n] = t;
        }

        TableBuilt = true;
    }

    return CrcTable[(c ^ byte) & 0xFF] ^ (c >> 8);
}

// Number of halfwords compared when checking whether ROM data repeats.
#define ROM_MIRROR_CHECK_HALFWORDS 32

static void ReadRomHalfwords(uint32_t offset, uint16_t *buffer)
{
    set_address(CART_ADDRESS_START + offset);
    for (uint32_t i = 0; i < ROM_MIRROR_CHECK_HALFWORDS; i += 1) {
        buffer[i] = read16();
    }
}

// Number of places compared in the 4 MB after offset and base, evenly
// spaced.
#define ROM_MIRROR_CHECK_SAMPLES 64u
#define ROM_MIRROR_CHECK_STRIDE  ((4u << 20) / ROM_MIRROR_CHECK_SAMPLES)

// Returns true if the 4 MB of ROM data at offset is a repeat of the data
// at base. A mirror repeats the whole 4 MB, while two equal blocks in
// different parts of a ROM are usually far shorter, so blocks spread over
// the 4 MB are compared. Padding, either one halfword throughout or a
// longer repeating pattern, gives the same data in every block, so data
// with all blocks equal does not count as a repeat. A padded ROM is then
// dumped in full.
static bool RomDataRepeats(uint32_t offset, uint32_t base)
{
    uint16_t first[ROM_MIRROR_CHECK_HALFWORDS];
    uint16_t base_data[ROM_MIRROR_CHECK_HALFWORDS];
    uint16_t data[ROM_MIRROR_CHECK_HALFWORDS];
    bool padding = true;

    for (uint32_t s = 0; s < ROM_MIRROR_CHECK_SAMPLES; s += 1) {
        ReadRomHalfwords(base + (s * ROM_MIRROR_CHECK_STRIDE), base_data);
        ReadRomHalfwords(offset + (s * ROM_MIRROR_CHECK_STRIDE), data);
        if (memcmp(base_data, data, sizeof(data)) != 0) {
            return false;
        }

        if (s == 0) {
            memcpy(first, base_data, sizeof(first));
        } else if (memcmp(first, base_data, sizeof(first)) != 0) {
            padding = false;
        }
    }

    return !padding;
}

// Returns true if the bus is not driven at offset. Reads of an undriven
// bus give the low 16 bits of the address.
static bool RomOpenBus(uint32_t offset)
{
    for (uint32_t y = 0; y < 256; y += 1) {
        set_address(CART_ADDRESS_START + offset + (y * 2));
        uint32_t OpenBusValue = (uint16_t)(offset + (y * 2));
        OpenBusValue = OpenBusValue | (OpenBusValue << 16);
        uint32_t readcheck = (((uint32_t)read16()) << 16) | (read16());
        if (readcheck != OpenBusValue) {
            return false;
        }
    }

    return true;
}

// Returns the ROM size, a multiple of 4 MB up to 64 MB.
//
// A ROM is a set of chips with power-of-two sizes, largest first, and the
// address space past the end repeats either the whole ROM or the last
// chip. The last chip of a ROM of size x starts at x with the lowest set
// bit cleared: a 40 MB ROM is a 32 MB chip and an 8 MB chip, so the data
// at 40 MB repeats the data at 32 MB, and a 12 MB ROM repeats the data at
// 8 MB from 12 MB on. For each 4 MB step x, the data at x is compared with
// the start of the ROM and with the start of the last chip of an x-byte
// ROM. An open bus at x also ends the ROM.
static uint32_t DetectRomSize(void)
{
    for (uint32_t x = 4u << 20; x < (64u << 20); x += 4u << 20) {
        if (RomDataRepeats(x, 0)) {
            return x;
        }

        uint32_t last_chip = x & (x - 1u);
        if ((last_chip != 0) && RomDataRepeats(x, last_chip)) {
            return x;
        }

        if (RomOpenBus(x)) {
            return x;
        }
    }

    return 64u << 20;
}

// Number of attempts to read the first 4 bytes of SRAM, and to write them
// back after the FlashRAM probe.
#define SRAM_RESTORE_ATTEMPTS 4u

enum save_head {
    SAVE_HEAD_DATA,      // read as data
    SAVE_HEAD_OPEN_BUS,  // read as an undriven bus
    SAVE_HEAD_UNSTABLE,  // read differently each time
};

// Reads the first 6 bytes of the save address space in a burst, then the
// halfword at offset 2 again with its own address. A read of an undriven
// bus returns the low 16 bits of the address set before the read, so an
// undriven bus gives 0x0000 for the whole burst and 0x0002 for the
// separate read. On an SRAM, the separate read returns the second
// halfword of the burst, so save data of 0x00000000 reads 0x0000 the
// second time. A FlashRAM of type 0x1E is in read array mode at power-up
// and addressed in halfwords, so the separate read returns the third
// halfword of the burst. Any other result is contradictory, for example a
// burst read while the contact was lost, and gives SAVE_HEAD_UNSTABLE.
static enum save_head ReadSaveHeadOnce(uint32_t *head)
{
    set_address(SRAM_ADDRESS_START);
    *head = (((uint32_t)read16()) << 16) | (read16());
    uint16_t third = read16();
    set_address(SRAM_ADDRESS_START + 2);
    uint16_t separate = read16();
    if ((*head == 0) && (third == 0) && (separate == 0x0002)) {
        return SAVE_HEAD_OPEN_BUS;
    }

    if (((uint16_t)*head == separate) || (third == separate)) {
        return SAVE_HEAD_DATA;
    }

    return SAVE_HEAD_UNSTABLE;
}

// Reads the first 4 bytes of SRAM until two reads in a row give the same
// data or the same undriven bus result.
static enum save_head ReadSaveHead(uint32_t *head)
{
    enum save_head state = ReadSaveHeadOnce(head);
    for (uint32_t attempt = 0; attempt < SRAM_RESTORE_ATTEMPTS; attempt += 1) {
        uint32_t check;
        enum save_head check_state = ReadSaveHeadOnce(&check);
        if ((check_state != SAVE_HEAD_UNSTABLE) && (check_state == state) && (check == *head)) {
            return state;
        }

        state = check_state;
        *head = check;
    }

    return SAVE_HEAD_UNSTABLE;
}

// Reads the two words at the start of the save address space, the
// FlashRAM ID after the status command, until two reads in a row match.
// Returns false if they differ SRAM_RESTORE_ATTEMPTS times.
static bool ReadProbeWords(uint32_t words[2])
{
    uint32_t check[2];
    for (uint32_t attempt = 0; attempt <= SRAM_RESTORE_ATTEMPTS; attempt += 1) {
        set_address(SRAM_ADDRESS_START);
        check[0] = (((uint32_t)read16()) << 16) | (read16());
        check[1] = (((uint32_t)read16()) << 16) | (read16());
        if ((attempt != 0) && (check[0] == words[0]) && (check[1] == words[1])) {
            return true;
        }

        words[0] = check[0];
        words[1] = check[1];
    }

    return false;
}

// Writes the first 4 bytes of SRAM back after the FlashRAM probe, until
// they read back. Returns false if they never do.
static bool RestoreSaveHead(uint32_t head)
{
    for (uint32_t attempt = 0; attempt < SRAM_RESTORE_ATTEMPTS; attempt += 1) {
        // Twice for the same reason as in SRAMWrite512B.
        for (uint32_t i = 0; i < 2; i += 1) {
            set_address(SRAM_ADDRESS_START);
            busy_wait_at_least_cycles(READ_LOW_DELAY_NS * 2);
            write32(head);
        }

        uint32_t check;
        if ((ReadSaveHead(&check) == SAVE_HEAD_DATA) && (check == head)) {
            return true;
        }
    }

    return false;
}

void cartio_init()
{
    // Setup the LED pin
    gpio_init(PICO_DEFAULT_LED_PIN);
    gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);
    gpio_put(PICO_DEFAULT_LED_PIN, true);

    // Roms do not read until COLD_RESET is pulled hi, atleast on the NUS3 carts with battery backed SRAM.
    gpio_init(N64_COLD_RESET);
    gpio_set_dir(N64_COLD_RESET, true);
    gpio_put(N64_COLD_RESET, false); 

    // Indicate the initialization process through the onboard led.
    volatile int t = 0;
    while(t < 5) {
        gpio_put(PICO_DEFAULT_LED_PIN, true);
        sleep_ms(100);
        gpio_put(PICO_DEFAULT_LED_PIN, false);
        sleep_ms(100);
        t++;
    }

    gpio_put(PICO_DEFAULT_LED_PIN, true);
    sleep_ms(50);

    // Setup data/address lines.
    for (uint32_t i = 0; i < 16; i++) {
        gpio_init(i);
        gpio_set_dir(i, GPIO_OUT);
        gpio_set_pulls(i, false, false);
        gpio_set_function(i, GPIO_FUNC_SIO);
    }

    gpio_init(N64_PIN44);
    gpio_set_dir(N64_PIN44, GPIO_IN);
    gpio_set_pulls(N64_PIN44, false, false);

    gpio_init(N64_ALEH);
    gpio_set_dir(N64_ALEH, true);
    gpio_put(N64_ALEH, true);
    gpio_set_pulls(N64_ALEH, true, false);

    gpio_init(N64_ALEL);
    gpio_set_dir(N64_ALEL, true);
    gpio_put(N64_ALEL, false);
    gpio_set_pulls(N64_ALEL, true, false);

    gpio_init(N64_READ);
    gpio_set_dir(N64_READ, true);
    gpio_put(N64_READ, true);
    gpio_set_pulls(N64_READ, true, false);

    gpio_init(N64_WRITE);
    gpio_set_dir(N64_WRITE, true);
    gpio_put(N64_WRITE, true);
    gpio_set_pulls(N64_WRITE, true, false);

    // Create the AD gpio mask
    address_pin_mask = 0xFFFF;
    set_ad_output();

    // Eeprom init.
    InitEepromClock(N64_EEPROM_CLK);

    sleep_ms(300);
    gpio_put(N64_COLD_RESET, true);
    sleep_ms(100);

    gpio_init(N64_CIC_DCLK);
    gpio_set_dir(N64_CIC_DCLK, true);
    gpio_put(N64_CIC_DCLK, true);
    gpio_set_pulls(N64_CIC_DCLK, true, false);

    gpio_init(N64_CIC_DIO);
    gpio_set_dir(N64_CIC_DIO, false);
    gpio_set_pulls(N64_CIC_DIO, true, false);

    // Read start address, assert that the retured value is something valid.
    // The 300 ms delay keeps the timing of the earlier two-attempt probe,
    // where the read with the correct ALE pins came after this delay.
    sleep_ms(300);
    // Without a valid header, blink the LED quickly and read the header
    // again after each blink, so that the device still starts after a
    // single bad read. USB is not started until the header reads
    // correctly, so the device does not enumerate before that.
    while (true) {
        set_address(CART_ADDRESS_START);
        uint32_t read = (((uint32_t)read16()) << 16) | (read16());
        if (read == 0x80371240) {
            break;
        }

        gpio_put(PICO_DEFAULT_LED_PIN, true);
        sleep_ms(100);
        gpio_put(PICO_DEFAULT_LED_PIN, false);
        sleep_ms(100);
    }

    gRomSize = DetectRomSize();

    // Check for FRAM presence by writing the FlashRAM status command to
    // 0x0801'0000. That address is past the 32K of a standard SRAM, but an
    // SRAM cart that decodes only the low address bits maps it onto the
    // first 4 bytes of the save. Those bytes are saved here and written
    // back below unless the probe found a FlashRAM.
    //
    // Without a stable read of those bytes, a changed save could not be
    // restored, so the probe is skipped. The save type is then unknown,
    // and the cart is listed without a save RAM file.
    //
    // The probe is also skipped if the bytes read as an undriven bus. A
    // FlashRAM is in read array mode after power-up and drives the bus
    // with its data, and the original bytes of an SRAM that did not
    // answer would be unknown. The open bus check below tells a cart
    // without save RAM from one that answers later.
    uint32_t SaveHead;
    enum save_head SaveHeadState = ReadSaveHead(&SaveHead);
    gSaveHead = SaveHead;
    if (SaveHeadState == SAVE_HEAD_UNSTABLE) {
        gSaveRamUnstable = true;
        gSRAMPresent = false;
    } else if (SaveHeadState == SAVE_HEAD_DATA) {
        set_address(SRAM_ADDRESS_START + 0x10000);
        write32(0xE1000000);

        // A single bad bit in these words could hide a FlashRAM or skip the
        // restore on an SRAM cart, so they are read until two reads match.
        bool ProbeKnown = ReadProbeWords(readarr);
        gFlashType = (readarr[1] & 0xFF);
        if (!ProbeKnown) {
            // The save type is unknown, and the cart is listed without a
            // save RAM file. The probe may have landed in SRAM, so the
            // original bytes are written back. A FlashRAM stores data only
            // after the write mode command, so the write leaves it as is,
            // and the restore cannot be verified on it.
            gProbeUnstable = true;
            gSRAMPresent = false;
            gSRAMRestoreFailed = !RestoreSaveHead(SaveHead);
        } else if ((readarr[0] == 0x11118001) &&
            (    (gFlashType == 0x1E)
              || (gFlashType == 0x1D)
              || (gFlashType == 0xF1)
              || (gFlashType == 0x8E)
              || (gFlashType == 0x84)
            )
            ) {

            set_address(SRAM_ADDRESS_START + 0x10000);
            write32(0xF0000000);
            gFramPresent = true;
        } else if (readarr[0] == 0x11118001) {
            // A FlashRAM of a type without known commands. The status words
            // would otherwise be listed as an SRAM save.
            gFlashUnknown = true;
            gSRAMPresent = false;
        } else {
            // All or part of the probe write may have landed in SRAM, so the
            // original bytes are written back. A read of offset 0 after the
            // probe does not show whether it did: if the contact drops
            // after the probe write, the read returns the undriven bus
            // value 0x00000000, the same as save data of 0x00000000. The
            // save is read-only if the original bytes do not read back.
            gSRAMRestoreFailed = !RestoreSaveHead(SaveHead);
        }
    }


    // Check for an open bus. This means no hw is responding to the set address.
    // A FlashRAM also drives the bus here, so the check is skipped for
    // FlashRAM carts, which have no SRAM.
    bool IsOpenBus = true;
    for (uint32_t i = 0; (i < 256) && (gFramPresent == false); i += 1) {
        set_address(SRAM_ADDRESS_START + (i * 2));
        uint32_t OpenBusValue = (uint16_t)(SRAM_ADDRESS_START + (i * 2));
        OpenBusValue = OpenBusValue | (OpenBusValue << 16);
        uint32_t readcheck = (((uint32_t)read16()) << 16) | (read16());
        if (readcheck != OpenBusValue) {
            IsOpenBus = false;
            break;
        }
    }

    if (IsOpenBus != false) {
        gSRAMPresent = false;
    } else if (SaveHeadState == SAVE_HEAD_OPEN_BUS) {
        // The first 4 bytes read as an undriven bus, but the save address
        // space now reads as data, so the probe was skipped on a cart with
        // a save. The save type is then unknown, and the cart is listed
        // without a save RAM file.
        gSaveRamUnstable = true;
        gSRAMPresent = false;
    }

    // EEPROM init.
    InitEeprom(N64_EEPROM_DAT);
    // Hide the EEPROM files if the info command succeeds but a read
    // fails. The failed read is reported in CartTest.txt.
    static uint8_t Buffer[512];
    if (!ReadEepromData(0, Buffer)) {
        gEepromReadFailed = (gEepromSize != 0);
        gEepromSize = 0;
    }

    // Do cart test and get cart data. Start with the CIC hello protocol.
    uint8_t CICHello = 0;
    for (uint32_t x = 0; x < 4; x += 1) {
        gpio_put(N64_CIC_DCLK, false);
        sleep_us(10);
        CICHello |= (uint8_t)(((gpio_get(N64_CIC_DIO) == false) ? 0 : 1) << (3 - x));
        sleep_us(16);
        gpio_put(N64_CIC_DCLK, true);
        sleep_us(20);
    }

    if (CICHello == 0x5) {
        gCICType = CIC_TYPE_PAL;
    } else if (CICHello == 0x1) {
        gCICType = CIC_TYPE_NTSC;
    } else {
        gCICType = CIC_TYPE_INVALID;
    }

    // Read the 0x1000 bytes to determine Rom name, Cart Id, Region and CIC hash.
    set_address(CART_ADDRESS_START + 0x20);
    for (uint i = 0; i < (sizeof(gGameTitle) / 2); i += 1) {
        gGameTitle[i] = flip16(read16());
    }

    set_address(CART_ADDRESS_START + 0x3A);
    for (uint i = 0; i < (sizeof(gGameCode) / 2); i += 1) {
        gGameCode[i] = read16();
    }

    // CRCs of the IPL3 over the halfword-swapped bytes that read16()
    // returns (low byte first) and over big-endian bytes. Both are computed
    // while reading, so the IPL3 is not stored on the stack.
    uint32_t crc = 0xFFFFFFFF;
    uint32_t crc_z64 = 0xFFFFFFFF;
    uint32_t crc_5101 = 0;
    for (uint i = 0; i < (0xFC0 / 2); i += 1) {
        set_address(CART_ADDRESS_START + 0x40 + (i * 2));
        uint16_t halfword = read16();
        crc = si_crc32_update(crc, (uint8_t)(halfword & 0xFF));
        crc = si_crc32_update(crc, (uint8_t)(halfword >> 8));
        crc_z64 = si_crc32_update(crc_z64, (uint8_t)(halfword >> 8));
        crc_z64 = si_crc32_update(crc_z64, (uint8_t)(halfword & 0xFF));
        if (i == ((0xBC0 / 2) - 1)) {
            crc_5101 = crc_z64 ^ 0xFFFFFFFF;
        }
    }

    crc ^= 0xFFFFFFFF;
    crc_z64 ^= 0xFFFFFFFF;
    switch (crc) {
    case CRC_NUS_6101:
        gCICName = "6101";
    break;
    case CRC_iQue_1:
        gCICName = "iQue 1";
    break;
    case CRC_iQue_2:
        gCICName = "iQue 2";
    break;
    case CRC_iQue_3:
        gCICName = "iQue 3";
    break;

    case CRC_NUS_6102:
        gCICName = "6102";
    break;

    case CRC_NUS_6103:
        gCICName = "6103";
    break;

    case CRC_NUS_6105:
        gCICName = "6105";
    break;

    case CRC_NUS_6106:
        gCICName = "6106";
    break;

    // A 7101 cart carries the IPL3 of the 6102 and gives the 6102 CRC, so
    // the source of CRC_NUS_7101 is unknown. If it is the CRC of the 7102
    // IPL3 over swapped bytes, a 7102 cart matches it, so the CRC over
    // big-endian bytes is checked here as well.
    case CRC_NUS_7101:
        gCICName = (crc_z64 == CRC_Z64_7102) ? "7102" : "7101";
    break;

    default:
        gCICName = "Unknown";
    }

    if ((strcmp(gCICName, "Unknown") == 0) && (crc_5101 == CRC_Z64_5101)) {
        gCICName = "5101";
    } else if (strcmp(gCICName, "Unknown") == 0) {
        switch (crc_z64) {
        case CRC_Z64_7102:
            gCICName = "7102";
        break;

        case CRC_Z64_5167:
            gCICName = "5167";
        break;

        default:
        break;
        }
    }

}

void set_address(uint32_t address) {
    if (gpio_is_output == 0) {
        set_ad_output();
    }

    gpio_put(N64_READ, true);
    gpio_put(N64_ALEH, true);

    // translate upper 16 bits to gpio 
    uint16_t high16 = (uint16_t)(address >> 16);
    gpio_put_masked(address_pin_mask, high16);

    gpio_put(N64_ALEL, true);
    // Leave the high 16 bits on the line for at least this long
    busy_wait_at_least_cycles(ADDRESS_SETUP_CYCLES);
    
    // Set aleH low to send the lower 16 bits
    gpio_put(N64_ALEH, false);
    
    // now the lower 16 bits 
    uint16_t low16 = (uint16_t)(address & 0xFFFF);
    gpio_put_masked(address_pin_mask, low16);

    // Leave the low 16 bits on the line for at least this long
    busy_wait_at_least_cycles(ADDRESS_SETUP_CYCLES);

    // set aleL low to tell the cart we are done sending the address
    gpio_put(N64_ALEL, false);
}

uint16_t read16() {
    if (gpio_is_output != 0) {
        set_ad_input();
    }

    gpio_put(N64_READ, false);
    busy_wait_at_least_cycles(READ_LOW_DELAY_NS);

    // Read the AD bus.
    gpio_put(N64_READ, true);
    uint16_t high16 = (uint16_t)gpio_get_all();
    return high16;
}

void write32(uint32_t value)
{
    write16((uint16_t)(value >> 16));
    busy_wait_at_least_cycles(READ_LOW_DELAY_NS);
    write16((uint16_t)(value & 0xFFFF));
    busy_wait_at_least_cycles(READ_LOW_DELAY_NS);
}

void write16(uint16_t value)
{
    // After a set address the gpio mode is assumed to be output and in case of a write, it should not need to be set again.
    assert(gpio_is_output == 1);

    gpio_put_masked(address_pin_mask, value);
    gpio_put(N64_WRITE, false);
    busy_wait_at_least_cycles(READ_LOW_DELAY_NS);
    gpio_put(N64_WRITE, true);
}

// Polls the FlashRAM status until the ID word reads back, which happens
// once an erase or program has finished. Returns false on timeout.
static bool FlashRamWaitReady(uint32_t timeout_us)
{
    uint32_t start = time_us_32();
    do {
        busy_wait_at_least_cycles(READ_LOW_DELAY_NS);
        set_address(SRAM_ADDRESS_START + 0x10000);
        write32(0xE1000000);

        set_address(SRAM_ADDRESS_START);
        readarr[0] = (((uint32_t)read16()) << 16) | (read16());
        readarr[1] = (((uint32_t)read16()) << 16) | (read16());
        if (readarr[0] == 0x11118001) {
            return true;
        }
    } while ((time_us_32() - start) < timeout_us);

    return false;
}

// FlashRAM is erased and programmed in 128-byte pages. The erase command
// carries a page number, but on real FlashRAM chips the erase may clear the
// whole 16 KB sector (128 pages) that holds the page. Host writes are
// therefore merged into a RAM copy of one sector, and FlashRamFlush()
// writes that sector back. The write-back is correct for either erase size.
#define FLASHRAM_PAGE_SIZE        128u
#define FLASHRAM_PAGE_HALFWORDS   (FLASHRAM_PAGE_SIZE / 2u)
#define FLASHRAM_SECTOR_SIZE      (16u * 1024u)
#define FLASHRAM_PAGES_PER_SECTOR (FLASHRAM_SECTOR_SIZE / FLASHRAM_PAGE_SIZE)
#define FLASHRAM_SECTOR_COUNT     8u
#define FLASHRAM_NO_SECTOR        0xFFFFFFFFu

// Time after the last host write before a partly written sector is
// written back by cartio_task().
#define FLASHRAM_IDLE_FLUSH_US    (1000u * 1000u)

// Number of times a page read is repeated until two reads in a row match.
#define FLASHRAM_READ_ATTEMPTS    4u

// Cached sector, in the order the halfwords appear on the cart bus.
static uint16_t gFlashSector[FLASHRAM_SECTOR_SIZE / 2u];
static uint32_t gFlashSectorNumber = FLASHRAM_NO_SECTOR;
static bool gFlashSectorDirty = false;
static uint32_t gFlashLastWriteUs = 0;

// Set for each page of the cached sector written by the host. The other
// pages hold the data read from the cart.
static bool gFlashPageWritten[FLASHRAM_PAGES_PER_SECTOR];

// Set when a write-back fails. Every later FlashRAM write then fails, so
// that the host reports an error instead of a lost save, until a flush
// from an eject or a SYNCHRONIZE CACHE writes the sector back.
// cartio_task() does not retry the write-back.
static bool gFlashFailed = false;

static void FlashRamCommand(uint32_t command)
{
    set_address(SRAM_ADDRESS_START + 0x10000);
    write32(command);
}

static void FlashRamReadPage(uint32_t offset, uint16_t *dst)
{
    FlashRamCommand(0xF0000000);

    // Flash type 0x1E halves the read address.
    if (gFlashType == 0x1E) {
        set_address(SRAM_ADDRESS_START + (offset >> 1));
    } else {
        set_address(SRAM_ADDRESS_START + offset);
    }

    for (uint32_t i = 0; i < FLASHRAM_PAGE_HALFWORDS; i += 1) {
        dst[i] = read16();
    }
}

// Reads a page until two reads in a row match. Returns false if they
// differ FLASHRAM_READ_ATTEMPTS times.
static bool FlashRamReadPageChecked(uint32_t offset, uint16_t *dst)
{
    uint16_t check[FLASHRAM_PAGE_HALFWORDS];

    FlashRamReadPage(offset, dst);
    for (uint32_t attempt = 0; attempt < FLASHRAM_READ_ATTEMPTS; attempt += 1) {
        FlashRamReadPage(offset, check);
        if (memcmp(check, dst, FLASHRAM_PAGE_SIZE) == 0) {
            return true;
        }

        memcpy(dst, check, FLASHRAM_PAGE_SIZE);
    }

    return false;
}

static bool FlashRamErasePage(uint32_t page)
{
    FlashRamCommand(0x4B000000 | page); // Set erase address.
    FlashRamCommand(0x78000000);        // Erase mode.
    FlashRamCommand(0xD2000000);        // Execute.
    return FlashRamWaitReady(FLASHRAM_ERASE_TIMEOUT_US);
}

static bool FlashRamProgramPage(uint32_t page, const uint16_t *src)
{
    FlashRamCommand(0xB4000000); // Write mode.

    // Fill the page buffer.
    set_address(SRAM_ADDRESS_START);
    for (uint32_t i = 0; i < FLASHRAM_PAGE_HALFWORDS; i += 1) {
        write16(src[i]);
        busy_wait_at_least_cycles(READ_LOW_DELAY_NS);
    }

    FlashRamCommand(0xA5000000 | page); // Set write address.
    FlashRamCommand(0xD2000000);        // Execute.
    return FlashRamWaitReady(FLASHRAM_PROGRAM_TIMEOUT_US);
}

// Time the status is polled again after an erase or program times out.
#define FLASHRAM_RECHECK_US (1000u * 1000u)

// Polls the status once more after a timeout, at most once per
// write-back. Returns true if the cart is ready.
static bool FlashRamRecheck(bool *rechecked)
{
    if (*rechecked) {
        return false;
    }

    *rechecked = true;
    return FlashRamWaitReady(FLASHRAM_RECHECK_US);
}

// Writes the cached sector back.
//
// A sector-sized erase blanks the pages the host did not write, and the
// program pass writes them back from the cache. A wrong read while the
// sector was loaded would then be programmed into the cart. Before
// anything is erased, every page the host did not write is therefore read
// again and compared with the cache. The cached copy and the new read come
// from separate reads, each repeated until two reads matched, so on a
// mismatch the page is read a third time. If that read matches the cached
// copy, the new read is taken as wrong, and the page counts as unchanged.
// Otherwise the write-back fails without changing the cart. If the third
// read matches the new read, that data replaces the cached copy, so that
// reads of the save return the data on the cart. The next write-back
// compares the pages again.
//
// A page written by the host is erased first when the cached copy of the
// page sets a bit that is 0 in the flash. The program pass compares each
// page written by the host again, or every page after an erase, and each
// programmed page is read back to verify it.
//
// After the first erase, a failed read or a failed check no longer ends
// the write-back: an erase may have blanked the whole sector, and the
// cache holds the only copy of the other pages. Every page is therefore
// still programmed, and the failure is returned at the end. A page that
// cannot be read is programmed without the comparison. Programming only
// clears bits, and the read-back checks the result. Without an erase, the
// pages the host did not write still match the cart and are skipped, and
// a failed read ends the write-back. *erased is set if an erase command
// was sent.
//
// An erase or program that times out may still have finished, with only
// the status read lost, and ending the write-back after an erase loses
// the rest of the sector. After the first timeout, the status is
// therefore polled once more for FLASHRAM_RECHECK_US, and the write-back
// goes on if the cart responds. A second timeout, or no response to the
// recheck, ends the write-back. A cart that stops responding then costs
// at most one timeout and the recheck, instead of a timeout for every
// page.
static bool FlashRamWriteBackSector(bool *erased_out)
{
    uint16_t page[FLASHRAM_PAGE_HALFWORDS];
    uint32_t first_page = gFlashSectorNumber * FLASHRAM_PAGES_PER_SECTOR;
    bool erased = false;
    bool rechecked = false;
    bool ok = true;
    *erased_out = false;

    bool unchanged = true;
    for (uint32_t p = 0; p < FLASHRAM_PAGES_PER_SECTOR; p += 1) {
        uint16_t *cached = &gFlashSector[p * FLASHRAM_PAGE_HALFWORDS];
        if (gFlashPageWritten[p]) {
            continue;
        }

        if (!FlashRamReadPageChecked((first_page + p) * FLASHRAM_PAGE_SIZE, page)) {
            return false;
        }

        if (memcmp(page, cached, FLASHRAM_PAGE_SIZE) == 0) {
            continue;
        }

        uint16_t again[FLASHRAM_PAGE_HALFWORDS];
        if (!FlashRamReadPageChecked((first_page + p) * FLASHRAM_PAGE_SIZE, again)) {
            return false;
        }

        if (memcmp(again, cached, FLASHRAM_PAGE_SIZE) == 0) {
            continue;
        }

        if (memcmp(again, page, FLASHRAM_PAGE_SIZE) == 0) {
            memcpy(cached, page, FLASHRAM_PAGE_SIZE);
        }

        unchanged = false;
    }

    if (!unchanged) {
        return false;
    }

    for (uint32_t p = 0; p < FLASHRAM_PAGES_PER_SECTOR; p += 1) {
        const uint16_t *cached = &gFlashSector[p * FLASHRAM_PAGE_HALFWORDS];
        if (!gFlashPageWritten[p]) {
            continue;
        }

        // After an erase, a page that cannot be read is erased too. The
        // cache holds every page of the sector, so the erase is safe.
        bool erase;
        if (FlashRamReadPageChecked((first_page + p) * FLASHRAM_PAGE_SIZE, page)) {
            erase = false;
            for (uint32_t i = 0; (i < FLASHRAM_PAGE_HALFWORDS) && !erase; i += 1) {
                erase = (cached[i] & page[i]) != cached[i];
            }
        } else if (erased) {
            erase = true;
        } else {
            return false;
        }

        if (erase) {
            // A timed-out erase may have erased the sector too.
            erased = true;
            *erased_out = true;
            if (!FlashRamErasePage(first_page + p) && !FlashRamRecheck(&rechecked)) {
                return false;
            }
        }
    }

    for (uint32_t p = 0; p < FLASHRAM_PAGES_PER_SECTOR; p += 1) {
        const uint16_t *cached = &gFlashSector[p * FLASHRAM_PAGE_HALFWORDS];
        uint32_t offset = (first_page + p) * FLASHRAM_PAGE_SIZE;
        if (!erased && !gFlashPageWritten[p]) {
            continue;
        }

        bool readable = FlashRamReadPageChecked(offset, page);
        if (readable && (memcmp(page, cached, FLASHRAM_PAGE_SIZE) == 0)) {
            continue;
        }

        if (!readable && !erased) {
            return false;
        }

        if (!FlashRamProgramPage(first_page + p, cached) && !FlashRamRecheck(&rechecked)) {
            return false;
        }

        if (!FlashRamReadPageChecked(offset, page) ||
            (memcmp(page, cached, FLASHRAM_PAGE_SIZE) != 0)) {
            ok = false;
        }
    }

    return ok;
}

// After a failure, the sector stays cached and dirty, so that reads of the
// save file return the data the host wrote, and a later flush from an
// eject or a SYNCHRONIZE CACHE writes it back again. If an erase was sent,
// the cart may hold any mix of old, blank and new pages, and every page of
// the cache is then marked as written by the host, so that the next
// write-back rewrites the whole sector from the cache.
bool FlashRamFlush(void)
{
    if (!gFlashSectorDirty) {
        return true;
    }

    bool erased;
    if (!FlashRamWriteBackSector(&erased)) {
        gFlashFailed = true;
        if (erased) {
            for (uint32_t p = 0; p < FLASHRAM_PAGES_PER_SECTOR; p += 1) {
                gFlashPageWritten[p] = true;
            }
        }

        return false;
    }

    // The whole cached sector now matches the cart, so the next write-back
    // checks every page again except the ones written after this point.
    gFlashFailed = false;
    gFlashSectorDirty = false;
    for (uint32_t p = 0; p < FLASHRAM_PAGES_PER_SECTOR; p += 1) {
        gFlashPageWritten[p] = false;
    }

    return true;
}

static bool FlashRamSelectSector(uint32_t sector)
{
    if (sector == gFlashSectorNumber) {
        return true;
    }

    if (!FlashRamFlush()) {
        return false;
    }

    gFlashSectorNumber = FLASHRAM_NO_SECTOR;
    for (uint32_t p = 0; p < FLASHRAM_PAGES_PER_SECTOR; p += 1) {
        if (!FlashRamReadPageChecked((sector * FLASHRAM_SECTOR_SIZE) + (p * FLASHRAM_PAGE_SIZE),
                                     &gFlashSector[p * FLASHRAM_PAGE_HALFWORDS])) {
            return false;
        }

        gFlashPageWritten[p] = false;
    }

    gFlashSectorNumber = sector;
    return true;
}

bool FlashRamWrite512B(uint32_t address, unsigned char *buffer, bool flip)
{
    if (gFlashFailed) {
        return false;
    }

    uint32_t sector = address / FLASHRAM_SECTOR_SIZE;
    if ((sector >= FLASHRAM_SECTOR_COUNT) || !FlashRamSelectSector(sector)) {
        return false;
    }

    uint32_t sector_offset = address % FLASHRAM_SECTOR_SIZE;
    uint16_t *dst = &gFlashSector[sector_offset / 2u];
    for (uint32_t i = 0; i < 256; i += 1) {
        uint16_t value = (uint16_t)(buffer[i * 2] | (buffer[i * 2 + 1] << 8));
        dst[i] = (flip != false) ? flip16(value) : value;
    }

    for (uint32_t p = 0; p < (512u / FLASHRAM_PAGE_SIZE); p += 1) {
        gFlashPageWritten[(sector_offset / FLASHRAM_PAGE_SIZE) + p] = true;
    }

    gFlashSectorDirty = true;
    gFlashLastWriteUs = time_us_32();

    // A write that fills the end of a sector usually ends a sequential write
    // of that sector, so write the sector back now.
    if (((address + 512u) % FLASHRAM_SECTOR_SIZE) == 0) {
        return FlashRamFlush();
    }

    return true;
}

bool FlashRamPending(void)
{
    return gFlashSectorDirty;
}

bool FlashRamFailed(void)
{
    return gFlashFailed;
}

void cartio_task(void)
{
    if (gFlashSectorDirty && !gFlashFailed && ((time_us_32() - gFlashLastWriteUs) > FLASHRAM_IDLE_FLUSH_US)) {
        (void)FlashRamFlush();
    }
}

void SRAMWrite512B(uint32_t address, unsigned char *buffer, bool flip)
{
    set_address(address);
    busy_wait_at_least_cycles(READ_LOW_DELAY_NS * 2);
    for (uint32_t i = 0; i < 256; i += 1) {
        uint32_t temp[3];
        temp[0] = buffer[i * 2];
        temp[1] = buffer[i * 2 + 1];
        temp[2] = temp[0] | temp[1] << 8;
        if (flip != false) {
            temp[2] = flip16((uint16_t)temp[2]);
        }

        write16((uint16_t)temp[2]);
        busy_wait_at_least_cycles(READ_LOW_DELAY_NS);
    }

    // No idea why this is needed but without this the first 16b does not get the correct value.
    set_address(address);
    busy_wait_at_least_cycles(READ_LOW_DELAY_NS * 2);
    for (uint32_t i = 0; i < 2; i += 1) {
        uint32_t temp[3];
        temp[0] = buffer[i * 2];
        temp[1] = buffer[i * 2 + 1];
        temp[2] = temp[0] | temp[1] << 8;
        if (flip != false) {
            temp[2] = flip16((uint16_t)temp[2]);
        }

        write16((uint16_t)temp[2]);
        busy_wait_at_least_cycles(READ_LOW_DELAY_NS);
    }
}

bool FlashRamRead512B(uint32_t address, uint16_t *buffer, bool flip)
{
    uint32_t sector = address / FLASHRAM_SECTOR_SIZE;
    for (uint32_t x = 0; x < 4; x += 1) {
        uint32_t offset = address + (x * FLASHRAM_PAGE_SIZE);
        uint16_t *dst = &buffer[x * FLASHRAM_PAGE_HALFWORDS];

        // Pages of the cached sector come from the cache, which holds
        // writes not yet written back.
        if (sector == gFlashSectorNumber) {
            memcpy(dst, &gFlashSector[(offset % FLASHRAM_SECTOR_SIZE) / 2u], FLASHRAM_PAGE_SIZE);
        } else if (!FlashRamReadPageChecked(offset, dst)) {
            return false;
        }

        if (flip != false) {
            for (uint32_t i = 0; i < FLASHRAM_PAGE_HALFWORDS; i += 1) {
                dst[i] = flip16(dst[i]);
            }
        }
    }

    return true;
}

void SRAMRead512B(uint32_t address, uint16_t *buffer, bool flip)
{
    address += 0x08000000;
    set_address(address);
    for (uint32_t i = 0; i < 256; i += 1) {
        if (flip != false) {
            buffer[i] = flip16(read16());
        } else {
            buffer[i] = read16();
        }
    }
}