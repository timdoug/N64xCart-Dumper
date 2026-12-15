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

// The two words read after the FlashRAM status command.
static uint32_t readarr[2];

// CRC-32 of the IPL3 (ROM offsets 0x40-0xFFF). The CRC_NUS_* values are
// over the halfword-swapped bytes that read16() stores; the comments give
// the same CRCs over big-endian (z64) bytes. The CRC_Z64_* and CRC_iQue_*
// values are over big-endian bytes only, and CRC_Z64_5101 covers only ROM
// offsets 0x40-0xBFF.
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

// Number of reads of a ROM sector after the first, until two reads in a
// row match.
#define ROM_READ_ATTEMPTS 4u

// Reads 512 bytes of ROM at offset, then the first halfword of the ROM
// header. Returns true if the header reads as 0x8037.
static bool ReadRomSector(uint32_t offset, uint16_t *buffer)
{
    set_address(CART_ADDRESS_START + offset);
    for (uint32_t i = 0; i < 256; i += 1) {
        buffer[i] = read16();
    }

    set_address(CART_ADDRESS_START);
    return read16() == 0x8037;
}

// A cart that has lost contact reads as an undriven bus. From the start
// of a burst, every halfword reads as the low 16 bits of the address set
// before it, and after the cart has driven a halfword, the bus keeps that
// value. The header read sets its own address, so the first halfword of
// the ROM header then reads as 0x0000 instead of 0x8037. A loss that
// starts within a sector and ends before the header read gives a good
// header, so each sector is read until two reads in a row match, each
// followed by a header of 0x8037.
bool RomRead512B(uint32_t offset, uint16_t *buffer)
{
    // Static, to keep the USB callback within PICO_STACK_SIZE.
    static uint16_t check[256];
    bool valid = ReadRomSector(offset, buffer);
    for (uint32_t attempt = 0; attempt < ROM_READ_ATTEMPTS; attempt += 1) {
        bool header = ReadRomSector(offset, check);
        if (valid && header && (memcmp(check, buffer, sizeof(check)) == 0)) {
            return true;
        }

        memcpy(buffer, check, sizeof(check));
        valid = header;
    }

    return false;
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

// Number of times a pair of compared blocks is read until two reads match.
#define ROM_SAMPLE_ATTEMPTS 4u

// Reads the blocks at base and offset, then the first halfword of the ROM
// header, until two reads in a row give the same blocks with a header of
// 0x8037. An undriven bus reads the header as 0x0000, so a read of the
// blocks while the contact is lost does not count. Returns false if the
// reads never match.
static bool ReadRomSamplePair(uint32_t base, uint32_t offset, uint16_t *base_data, uint16_t *data)
{
    uint16_t check_base[ROM_MIRROR_CHECK_HALFWORDS];
    uint16_t check[ROM_MIRROR_CHECK_HALFWORDS];
    bool valid = false;

    for (uint32_t attempt = 0; attempt < ROM_SAMPLE_ATTEMPTS; attempt += 1) {
        ReadRomHalfwords(base, check_base);
        ReadRomHalfwords(offset, check);
        set_address(CART_ADDRESS_START);
        bool header = (read16() == 0x8037);
        if (valid && header &&
            (memcmp(check_base, base_data, sizeof(check_base)) == 0) &&
            (memcmp(check, data, sizeof(check)) == 0)) {
            return true;
        }

        memcpy(base_data, check_base, sizeof(check_base));
        memcpy(data, check, sizeof(check));
        valid = header;
    }

    return false;
}

// Result of a check at one 4 MB step of the ROM size detection.
enum rom_check {
    ROM_CHECK_NO,
    ROM_CHECK_YES,
    ROM_CHECK_UNREADABLE, // the header did not read correctly
};

// Returns ROM_CHECK_YES if the 4 MB of ROM data at offset is a repeat of
// the data at base. A mirror repeats the whole 4 MB, while two equal blocks in
// different parts of a ROM are usually far shorter, so blocks spread over
// the 4 MB are compared. Padding, either one halfword throughout or a
// longer repeating pattern, gives the same data in every block, so data
// with all blocks equal does not count as a repeat. A padded ROM is then
// dumped in full. Blocks that never read the same twice with a good
// header give ROM_CHECK_UNREADABLE.
static enum rom_check RomDataRepeats(uint32_t offset, uint32_t base)
{
    uint16_t first[ROM_MIRROR_CHECK_HALFWORDS];
    uint16_t base_data[ROM_MIRROR_CHECK_HALFWORDS];
    uint16_t data[ROM_MIRROR_CHECK_HALFWORDS];
    bool padding = true;

    for (uint32_t s = 0; s < ROM_MIRROR_CHECK_SAMPLES; s += 1) {
        if (!ReadRomSamplePair(base + (s * ROM_MIRROR_CHECK_STRIDE), offset + (s * ROM_MIRROR_CHECK_STRIDE),
                               base_data, data)) {
            return ROM_CHECK_UNREADABLE;
        }

        if (memcmp(base_data, data, sizeof(data)) != 0) {
            return ROM_CHECK_NO;
        }

        if (s == 0) {
            memcpy(first, base_data, sizeof(first));
        } else if (memcmp(first, base_data, sizeof(first)) != 0) {
            padding = false;
        }
    }

    return padding ? ROM_CHECK_NO : ROM_CHECK_YES;
}

// Returns ROM_CHECK_YES if the bus is not driven at offset. Reads of an
// undriven bus give the low 16 bits of the address. A cart that loses
// contact gives the same reads, so after each read at offset, the first
// halfword of the ROM header is read too, and the result is
// ROM_CHECK_UNREADABLE unless it reads 0x8037, which an undriven bus at
// the start of the ROM reads as 0x0000.
static enum rom_check RomOpenBus(uint32_t offset)
{
    for (uint32_t y = 0; y < 256; y += 1) {
        set_address(CART_ADDRESS_START + offset + (y * 2));
        uint32_t OpenBusValue = (uint16_t)(offset + (y * 2));
        OpenBusValue = OpenBusValue | (OpenBusValue << 16);
        uint32_t readcheck = (((uint32_t)read16()) << 16) | (read16());
        if (readcheck != OpenBusValue) {
            return ROM_CHECK_NO;
        }

        set_address(CART_ADDRESS_START);
        if (read16() != 0x8037) {
            return ROM_CHECK_UNREADABLE;
        }
    }

    return ROM_CHECK_YES;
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
// ROM. An open bus at x also ends the ROM. Returns 0 if a check gives
// ROM_CHECK_UNREADABLE: after a loss of contact, every check would
// otherwise give ROM_CHECK_NO, and the result would be 64 MB.
static uint32_t DetectRomSize(void)
{
    for (uint32_t x = 4u << 20; x < (64u << 20); x += 4u << 20) {
        uint32_t last_chip = x & (x - 1u);
        enum rom_check check = RomDataRepeats(x, 0);
        if ((check == ROM_CHECK_NO) && (last_chip != 0)) {
            check = RomDataRepeats(x, last_chip);
        }

        if (check == ROM_CHECK_NO) {
            check = RomOpenBus(x);
        }

        if (check == ROM_CHECK_UNREADABLE) {
            return 0;
        }

        if (check == ROM_CHECK_YES) {
            return x;
        }
    }

    return 64u << 20;
}

// Number of times the ROM size is detected until two results in a row
// match.
#define ROM_SIZE_ATTEMPTS 4u

// Each pair of compared blocks is read until two reads match, each with a
// good read of the ROM header, and RomOpenBus() reads the header between
// its reads, so a single bad read or a short loss of contact does not
// change the result of a detection. A wrong result needs the same fault
// twice. The size is therefore detected until two results in a row match,
// and that result is used. If they never match, the largest result is
// used: a dump that is too large holds mirrored data after the end of the
// ROM, while a dump that is too small loses data. A detection that read
// the header wrong gives 0, which never counts as a match. Returns 0 if
// every detection gave 0.
static uint32_t DetectRomSizeChecked(void)
{
    uint32_t size = DetectRomSize();
    uint32_t largest = size;
    for (uint32_t attempt = 1; attempt < ROM_SIZE_ATTEMPTS; attempt += 1) {
        uint32_t check = DetectRomSize();
        if ((check != 0) && (check == size)) {
            return size;
        }

        if (check > largest) {
            largest = check;
        }

        size = check;
    }

    return largest;
}

// Number of attempts to read the first 4 bytes of SRAM, and to write them
// back after the FlashRAM probe.
#define SRAM_RESTORE_ATTEMPTS 4u

// Number of times the FlashRAM status command is sent at power-up until
// the FlashRAM ID reads back.
#define FLASHRAM_PROBE_ATTEMPTS 3u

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
// *bytes is set if the separate read matched only the second halfword.
// The save is then addressed in bytes.
static enum save_head ReadSaveHeadOnce(uint32_t *head, bool *bytes)
{
    set_address(SRAM_ADDRESS_START);
    *head = (((uint32_t)read16()) << 16) | (read16());
    uint16_t third = read16();
    set_address(SRAM_ADDRESS_START + 2);
    uint16_t separate = read16();
    *bytes = ((uint16_t)*head == separate) && (third != separate);
    if ((*head == 0) && (third == 0) && (separate == 0x0002)) {
        return SAVE_HEAD_OPEN_BUS;
    }

    if (((uint16_t)*head == separate) || (third == separate)) {
        return SAVE_HEAD_DATA;
    }

    return SAVE_HEAD_UNSTABLE;
}

// Reads the first 4 bytes of SRAM until two reads in a row give the same
// data or the same undriven bus result. *bytes is set as in
// ReadSaveHeadOnce() for the last read.
static enum save_head ReadSaveHead(uint32_t *head, bool *bytes)
{
    enum save_head state = ReadSaveHeadOnce(head, bytes);
    for (uint32_t attempt = 0; attempt < SRAM_RESTORE_ATTEMPTS; attempt += 1) {
        uint32_t check;
        enum save_head check_state = ReadSaveHeadOnce(&check, bytes);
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
        // Twice for the same reason as in SRAMWriteHalfwords().
        for (uint32_t i = 0; i < 2; i += 1) {
            set_address(SRAM_ADDRESS_START);
            busy_wait_at_least_cycles(READ_LOW_DELAY_NS * 2);
            write32(head);
        }

        uint32_t check;
        bool bytes;
        if ((ReadSaveHead(&check, &bytes) == SAVE_HEAD_DATA) && (check == head)) {
            return true;
        }
    }

    return false;
}

static bool SRAMReadImage(void);
static bool SRAMImageHolds(uint32_t head);
static bool SRAMCheckProbe(uint32_t head);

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

    // The bus control lines reset to inputs with pull-downs, and the board
    // doesn't have any pull-ups on them, so /RD and /WR are low at the cart
    // until they are driven. They are driven to their idle levels here,
    // before the delay below and before AD0-15 are driven. Each level is
    // set before the pin becomes an output, and the pulls are changed only
    // after that, so that each pin goes straight from the reset pull-down
    // to its idle level.
    gpio_init(N64_ALEH);
    gpio_put(N64_ALEH, true);
    gpio_set_dir(N64_ALEH, true);
    gpio_set_pulls(N64_ALEH, true, false);

    gpio_init(N64_ALEL);
    gpio_put(N64_ALEL, false);
    gpio_set_dir(N64_ALEL, true);
    gpio_set_pulls(N64_ALEL, true, false);

    gpio_init(N64_READ);
    gpio_put(N64_READ, true);
    gpio_set_dir(N64_READ, true);
    gpio_set_pulls(N64_READ, true, false);

    gpio_init(N64_WRITE);
    gpio_put(N64_WRITE, true);
    gpio_set_dir(N64_WRITE, true);
    gpio_set_pulls(N64_WRITE, true, false);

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
    // correctly, so the device does not enumerate before that. The ROM
    // size detection reads the header throughout. If it read wrong in
    // every detection, the LED blinks, and the header is read and the
    // size detected again. The largest result is used if no two
    // detections in a row match, which can follow a loss of contact after
    // the first detection, so the header must also read correctly after
    // the detection.
    while (true) {
        set_address(CART_ADDRESS_START);
        uint32_t read = (((uint32_t)read16()) << 16) | (read16());
        if (read == 0x80371240) {
            gRomSize = DetectRomSizeChecked();
            set_address(CART_ADDRESS_START);
            read = (((uint32_t)read16()) << 16) | (read16());
            if ((gRomSize != 0) && (read == 0x80371240)) {
                break;
            }
        }

        gpio_put(PICO_DEFAULT_LED_PIN, true);
        sleep_ms(100);
        gpio_put(PICO_DEFAULT_LED_PIN, false);
        sleep_ms(100);
    }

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
    bool SaveBytes;
    enum save_head SaveHeadState = ReadSaveHead(&SaveHead, &SaveBytes);
    gSaveHead = SaveHead;

    // With a bad bit in the address of the probe, the probe lands in
    // another part of an SRAM, so the whole save is read before the probe
    // and compared after the restore by SRAMCheckProbe(). The image must
    // hold the first 4 bytes read above. If it does not, one of the reads
    // is wrong, the restore could write wrong bytes, and the probe is
    // skipped. A FlashRAM of type 0x1E is addressed in halfwords, so the
    // separate read of each block of the image read gives other data, and
    // the image read fails. The probe then still runs, and the save is
    // read-only if the cart reads as an SRAM after it. If the separate
    // read of the head matched only the second halfword, the save is
    // addressed in bytes, the cart is not of type 0x1E, and a failed image
    // read also skips the probe.
    bool SaveImage = false;
    if (SaveHeadState == SAVE_HEAD_DATA) {
        bool ImageRead = SRAMReadImage();
        SaveImage = ImageRead && SRAMImageHolds(SaveHead);
        if ((ImageRead && !SaveImage) || (!ImageRead && SaveBytes)) {
            SaveHeadState = SAVE_HEAD_UNSTABLE;
        }
    }

    if (SaveHeadState == SAVE_HEAD_UNSTABLE) {
        gSaveRamUnstable = true;
        gSRAMPresent = false;
    } else if (SaveHeadState == SAVE_HEAD_DATA) {
        // A single bad bit in these words could hide a FlashRAM or skip the
        // restore on an SRAM cart, so they are read until two reads match.
        // After a lost status command, a FlashRAM stays in read array mode
        // and reads as save data, the same as an SRAM, so the command is
        // sent again until the FlashRAM ID reads back, up to
        // FLASHRAM_PROBE_ATTEMPTS times. On an SRAM cart, each command
        // writes the same 4 bytes, and they are written back below.
        bool ProbeKnown = false;
        for (uint32_t probe = 0; probe < FLASHRAM_PROBE_ATTEMPTS; probe += 1) {
            set_address(SRAM_ADDRESS_START + 0x10000);
            write32(0xE1000000);
            ProbeKnown = ReadProbeWords(readarr);
            if (ProbeKnown && (readarr[0] == 0x11118001)) {
                break;
            }
        }

        gFlashType = (readarr[1] & 0xFF);
        if (!ProbeKnown) {
            // The save type is unknown, and the cart is listed without a
            // save RAM file. The probe may have landed in SRAM, so the
            // original bytes are written back. A FlashRAM stores data only
            // after the write mode command, so the write leaves it as is,
            // and the restore cannot be verified on it.
            gProbeUnstable = true;
            gSRAMPresent = false;
            gSRAMRestoreFailed = !RestoreSaveHead(SaveHead) || !SaveImage || !SRAMCheckProbe(SaveHead);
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
            // whole SRAM is then compared with the image read before the
            // probe. The save is read-only if the original bytes do not
            // read back or the comparison fails.
            gSRAMRestoreFailed = !RestoreSaveHead(SaveHead) || !SaveImage || !SRAMCheckProbe(SaveHead);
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
        case CRC_iQue_1:
            gCICName = "iQue 1";
        break;

        case CRC_iQue_2:
            gCICName = "iQue 2";
        break;

        case CRC_iQue_3:
            gCICName = "iQue 3";
        break;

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
// pages hold the data read from the cart, and are copied from the image of
// the whole FlashRAM before each write-back.
static bool gFlashPageWritten[FLASHRAM_PAGES_PER_SECTOR];

// Set when a write-back fails. Every later FlashRAM write then fails, so
// that the host reports an error instead of a lost save, until a flush
// from an eject or a SYNCHRONIZE CACHE writes the sector back.
// cartio_task() does not retry the write-back.
static bool gFlashFailed = false;

// Number of times the whole FlashRAM is compared after a write-back.
#define FLASHRAM_VERIFY_PASSES    4u

// Largest number of pages of the cached sector, and of sectors of the
// whole FlashRAM, written again from the image after one comparison. An
// erase or program command with a bad page number changes one page or one
// sector. A data bit that read wrong through the whole image read makes
// many pages differ, and writing them from the image would spread the bad
// bit over the save, so the comparison then fails without a command. See
// also FlashRamPageExplained().
#define FLASHRAM_REPAIR_PAGES     2u
#define FLASHRAM_REPAIR_SECTORS   2u

// Image of the whole FlashRAM, in the order the halfwords appear on the
// cart bus. It is read before the first erase or program command and
// holds the data of every write-back since then. With a bad bit in the
// page number of an erase or program command, another page or a whole
// other sector is changed, so after each write-back the whole FlashRAM is
// compared with this image, and a sector that differs is written again
// from it. gFlashCheckPending is set from the first command of a
// write-back until a comparison matches, so that a flush with nothing
// cached still runs the comparison after a failure. Without a command
// since the last matching comparison, the cart still matches the image,
// and the comparison is skipped.
static uint16_t gFlashImage[(FLASHRAM_SECTOR_COUNT * FLASHRAM_SECTOR_SIZE) / 2u];
static bool gFlashImageValid = false;
static bool gFlashCheckPending = false;

// A command with a bad bit in the page number leaves its own page as it
// was. A command that changed its own page therefore went to the right
// page: an erase of a page with a 0 bit that reads as blank afterwards,
// or a program of a page with other data that reads back. The other
// commands since the last matching comparison are recorded here, with
// the page number and the programmed data. gFlashSuspectCount counts
// past FLASHRAM_SUSPECTS, and FlashRamPageExplained() then returns false
// for every page.
#define FLASHRAM_SUSPECTS         8u
static uint16_t gFlashSuspectPage[FLASHRAM_SUSPECTS];
static bool gFlashSuspectErase[FLASHRAM_SUSPECTS];
static uint16_t gFlashSuspectData[FLASHRAM_SUSPECTS][FLASHRAM_PAGE_HALFWORDS];
static uint32_t gFlashSuspectCount = 0;

// Records an erase, for data NULL, or a program of data, that did not take
// effect at page.
static void FlashRamSuspect(uint32_t page, const uint16_t *data)
{
    if (gFlashSuspectCount < FLASHRAM_SUSPECTS) {
        gFlashSuspectPage[gFlashSuspectCount] = (uint16_t)page;
        gFlashSuspectErase[gFlashSuspectCount] = (data == NULL);
        if (data != NULL) {
            memcpy(gFlashSuspectData[gFlashSuspectCount], data, FLASHRAM_PAGE_SIZE);
        }
    }

    if (gFlashSuspectCount <= FLASHRAM_SUSPECTS) {
        gFlashSuspectCount += 1;
    }
}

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

// Returns true if the FlashRAM ID reads back after the status command.
// Reads of an undriven bus give the low 16 bits of the address, the same
// value for every halfword of a page, so two reads of a page match after
// the contact is lost. The ID check after each page read shows that the
// cart drove the bus.
static bool FlashRamResponding(void)
{
    FlashRamCommand(0xE1000000);
    set_address(SRAM_ADDRESS_START);
    uint32_t id = (((uint32_t)read16()) << 16) | (read16());
    return id == 0x11118001;
}

// Reads a page until two reads in a row match, each followed by a
// matching ID. Returns false if they differ FLASHRAM_READ_ATTEMPTS times.
static bool FlashRamReadPageChecked(uint32_t offset, uint16_t *dst)
{
    uint16_t check[FLASHRAM_PAGE_HALFWORDS];

    FlashRamReadPage(offset, dst);
    bool driven = FlashRamResponding();
    for (uint32_t attempt = 0; attempt < FLASHRAM_READ_ATTEMPTS; attempt += 1) {
        FlashRamReadPage(offset, check);
        bool check_driven = FlashRamResponding();
        if (driven && check_driven && (memcmp(check, dst, FLASHRAM_PAGE_SIZE) == 0)) {
            return true;
        }

        memcpy(dst, check, FLASHRAM_PAGE_SIZE);
        driven = check_driven;
    }

    return false;
}

static bool FlashRamErasePage(uint32_t page)
{
    gFlashCheckPending = true;
    FlashRamCommand(0x4B000000 | page); // Set erase address.
    FlashRamCommand(0x78000000);        // Erase mode.
    FlashRamCommand(0xD2000000);        // Execute.
    return FlashRamWaitReady(FLASHRAM_ERASE_TIMEOUT_US);
}

static bool FlashRamProgramPage(uint32_t page, const uint16_t *src)
{
    gFlashCheckPending = true;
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

// Returns true if pages a and b differ in one bit of the page number.
static bool FlashRamOneBitAway(uint32_t a, uint32_t b)
{
    uint32_t x = a ^ b;
    return (x != 0) && ((x & (x - 1u)) == 0) && (x < (FLASHRAM_SECTOR_COUNT * FLASHRAM_PAGES_PER_SECTOR));
}

// Returns true if page q, read from the cart as cart, which differs from
// its image, can be the result of a recorded command that did not take
// effect at its own page. An erase with a bad page number blanks the page
// or the whole sector at the page number with one bit flipped, so a page
// of all 0xFFFF counts if it is in such a sector. A program with a bad
// page number clears bits of the page at the page number with one bit
// flipped, so that page counts if it reads as its image ANDed with the
// programmed data, or as that data after such an erase. A data bit that
// read wrong through the image read gives other differences, which do not
// count, so the comparison fails without writing the bad bit to the save.
static bool FlashRamPageExplained(uint32_t q, const uint16_t *cart, const uint16_t *image)
{
    if (gFlashSuspectCount > FLASHRAM_SUSPECTS) {
        return false;
    }

    bool erased = false;
    for (uint32_t n = 0; n < gFlashSuspectCount; n += 1) {
        if (!gFlashSuspectErase[n]) {
            continue;
        }

        for (uint32_t bit = 0; (1u << bit) < (FLASHRAM_SECTOR_COUNT * FLASHRAM_PAGES_PER_SECTOR); bit += 1) {
            uint32_t target = gFlashSuspectPage[n] ^ (1u << bit);
            if ((target / FLASHRAM_PAGES_PER_SECTOR) == (q / FLASHRAM_PAGES_PER_SECTOR)) {
                erased = true;
            }
        }
    }

    bool blank = true;
    for (uint32_t i = 0; (i < FLASHRAM_PAGE_HALFWORDS) && blank; i += 1) {
        blank = (cart[i] == 0xFFFF);
    }

    if (erased && blank) {
        return true;
    }

    for (uint32_t n = 0; n < gFlashSuspectCount; n += 1) {
        if (gFlashSuspectErase[n] || !FlashRamOneBitAway(gFlashSuspectPage[n], q)) {
            continue;
        }

        const uint16_t *data = gFlashSuspectData[n];
        bool anded = true;
        bool replaced = erased;
        for (uint32_t i = 0; (i < FLASHRAM_PAGE_HALFWORDS) && (anded || replaced); i += 1) {
            anded = anded && (cart[i] == (image[i] & data[i]));
            replaced = replaced && (cart[i] == data[i]);
        }

        if (anded || replaced) {
            return true;
        }
    }

    return false;
}

// Returns true if the page at offset reads as blank.
static bool FlashRamPageBlank(uint32_t offset)
{
    uint16_t page[FLASHRAM_PAGE_HALFWORDS];
    if (!FlashRamReadPageChecked(offset, page)) {
        return false;
    }

    for (uint32_t i = 0; i < FLASHRAM_PAGE_HALFWORDS; i += 1) {
        if (page[i] != 0xFFFF) {
            return false;
        }
    }

    return true;
}

// Writes the cached sector back.
//
// A sector-sized erase blanks the pages the host did not write, and the
// program pass writes them back from the cache. Before anything is
// erased, every page the host did not write is read again and compared
// with the image of the whole FlashRAM. A page that differs is read a
// second time, each read repeated until two reads match. If the second
// read matches the image, the first is taken as wrong, and the page counts
// as unchanged. If it matches the first, the cart differs from the image,
// for example after a program command with a bad bit in the page number,
// and the page is marked as written by the host, so that it is written
// again from the image. Otherwise, if the difference does not count for
// FlashRamPageExplained(), or if more than FLASHRAM_REPAIR_PAGES pages
// differ, the write-back fails without changing the cart or the cache.
// After the check, the pages the host did not write are copied from the
// image into the cache, so that the image and not a later read of the
// cart is the reference for them.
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

    const uint16_t *image = &gFlashImage[gFlashSectorNumber * (FLASHRAM_SECTOR_SIZE / 2u)];
    uint32_t differ[FLASHRAM_REPAIR_PAGES];
    uint32_t count = 0;
    for (uint32_t p = 0; p < FLASHRAM_PAGES_PER_SECTOR; p += 1) {
        const uint16_t *reference = &image[p * FLASHRAM_PAGE_HALFWORDS];
        if (gFlashPageWritten[p]) {
            continue;
        }

        if (!FlashRamReadPageChecked((first_page + p) * FLASHRAM_PAGE_SIZE, page)) {
            return false;
        }

        if (memcmp(page, reference, FLASHRAM_PAGE_SIZE) == 0) {
            continue;
        }

        uint16_t again[FLASHRAM_PAGE_HALFWORDS];
        if (!FlashRamReadPageChecked((first_page + p) * FLASHRAM_PAGE_SIZE, again)) {
            return false;
        }

        if (memcmp(again, reference, FLASHRAM_PAGE_SIZE) == 0) {
            continue;
        }

        if ((memcmp(again, page, FLASHRAM_PAGE_SIZE) != 0) || (count == FLASHRAM_REPAIR_PAGES) ||
            !FlashRamPageExplained(first_page + p, page, reference)) {
            return false;
        }

        differ[count] = p;
        count += 1;
    }

    for (uint32_t p = 0; p < FLASHRAM_PAGES_PER_SECTOR; p += 1) {
        if (!gFlashPageWritten[p]) {
            memcpy(&gFlashSector[p * FLASHRAM_PAGE_HALFWORDS], &image[p * FLASHRAM_PAGE_HALFWORDS], FLASHRAM_PAGE_SIZE);
        }
    }

    for (uint32_t i = 0; i < count; i += 1) {
        gFlashPageWritten[differ[i]] = true;
    }

    for (uint32_t p = 0; p < FLASHRAM_PAGES_PER_SECTOR; p += 1) {
        const uint16_t *cached = &gFlashSector[p * FLASHRAM_PAGE_HALFWORDS];
        if (!gFlashPageWritten[p]) {
            continue;
        }

        // After an erase, a page that cannot be read is erased too. The
        // cache holds every page of the sector, so the erase is safe.
        // If the page was read before the erase, it has a 0 bit, and a
        // blank page after the erase means that the erase went to this
        // page. Any other erase is recorded by FlashRamSuspect().
        bool erase;
        bool known = FlashRamReadPageChecked((first_page + p) * FLASHRAM_PAGE_SIZE, page);
        if (known) {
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
            bool done = FlashRamErasePage(first_page + p) || FlashRamRecheck(&rechecked);
            if (!done || !known || !FlashRamPageBlank((first_page + p) * FLASHRAM_PAGE_SIZE)) {
                FlashRamSuspect(first_page + p, NULL);
            }

            if (!done) {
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

        // If the page read differently before the program and as the
        // cached data after it, the program went to this page. Any other
        // program is recorded by FlashRamSuspect().
        if (!FlashRamProgramPage(first_page + p, cached) && !FlashRamRecheck(&rechecked)) {
            FlashRamSuspect(first_page + p, cached);
            return false;
        }

        bool verified = FlashRamReadPageChecked(offset, page) &&
            (memcmp(page, cached, FLASHRAM_PAGE_SIZE) == 0);
        if (!verified || !readable) {
            FlashRamSuspect(first_page + p, cached);
        }

        if (!verified) {
            ok = false;
        }
    }

    return ok;
}

// Reads the whole FlashRAM into gFlashImage until two passes in a row
// match. Each page of a pass is read until two reads match, but two
// matching bad reads of a page would put wrong data in the image, and the
// comparison after a write-back would then write it to the cart.
static bool FlashRamReadImage(void)
{
    uint16_t page[FLASHRAM_PAGE_HALFWORDS];
    const uint32_t pages = FLASHRAM_SECTOR_COUNT * FLASHRAM_PAGES_PER_SECTOR;
    for (uint32_t p = 0; p < pages; p += 1) {
        if (!FlashRamReadPageChecked(p * FLASHRAM_PAGE_SIZE, &gFlashImage[p * FLASHRAM_PAGE_HALFWORDS])) {
            return false;
        }
    }

    for (uint32_t attempt = 0; attempt < FLASHRAM_READ_ATTEMPTS; attempt += 1) {
        bool matches = true;
        for (uint32_t p = 0; p < pages; p += 1) {
            uint16_t *image = &gFlashImage[p * FLASHRAM_PAGE_HALFWORDS];
            if (!FlashRamReadPageChecked(p * FLASHRAM_PAGE_SIZE, page)) {
                return false;
            }

            if (memcmp(page, image, FLASHRAM_PAGE_SIZE) != 0) {
                memcpy(image, page, FLASHRAM_PAGE_SIZE);
                matches = false;
            }
        }

        if (matches) {
            return true;
        }
    }

    return false;
}

// Writes the cached sector back, and on success copies it into the image
// and marks it clean.
static bool FlashRamWriteBackCached(void)
{
    bool erased;
    if (!FlashRamWriteBackSector(&erased)) {
        // If an erase was sent, the cart may hold any mix of old, blank
        // and new pages, and every page of the cache is then marked as
        // written by the host, so that the next write-back rewrites the
        // whole sector from the cache.
        if (erased) {
            for (uint32_t p = 0; p < FLASHRAM_PAGES_PER_SECTOR; p += 1) {
                gFlashPageWritten[p] = true;
            }
        }

        return false;
    }

    // The whole cached sector now matches the cart, so the next write-back
    // checks every page again except the ones written after this point.
    memcpy(&gFlashImage[gFlashSectorNumber * (FLASHRAM_SECTOR_SIZE / 2u)], gFlashSector, FLASHRAM_SECTOR_SIZE);
    gFlashSectorDirty = false;
    for (uint32_t p = 0; p < FLASHRAM_PAGES_PER_SECTOR; p += 1) {
        gFlashPageWritten[p] = false;
    }

    return true;
}

// Compares the whole FlashRAM with the image. A sector that differs is
// loaded into the cache from the image with every page marked as written,
// and written back. The comparison is repeated up to
// FLASHRAM_VERIFY_PASSES times. A page that cannot be read fails the
// comparison without changing the cart, so that a bad contact does not
// cause an erase. If more than FLASHRAM_REPAIR_SECTORS sectors differ, or
// a page differs in a way that does not count for
// FlashRamPageExplained(), the comparison fails without a command. A
// failed write-back leaves that sector cached, so that the next flush
// writes it back again.
static bool FlashRamCheckImage(void)
{
    uint16_t page[FLASHRAM_PAGE_HALFWORDS];
    for (uint32_t pass = 0; pass < FLASHRAM_VERIFY_PASSES; pass += 1) {
        uint32_t differ[FLASHRAM_REPAIR_SECTORS];
        uint32_t count = 0;
        for (uint32_t sector = 0; sector < FLASHRAM_SECTOR_COUNT; sector += 1) {
            const uint16_t *image = &gFlashImage[sector * (FLASHRAM_SECTOR_SIZE / 2u)];
            bool sector_matches = true;
            for (uint32_t p = 0; p < FLASHRAM_PAGES_PER_SECTOR; p += 1) {
                const uint16_t *reference = &image[p * FLASHRAM_PAGE_HALFWORDS];
                uint32_t offset = (sector * FLASHRAM_SECTOR_SIZE) + (p * FLASHRAM_PAGE_SIZE);
                if (!FlashRamReadPageChecked(offset, page)) {
                    return false;
                }

                if (memcmp(page, reference, FLASHRAM_PAGE_SIZE) != 0) {
                    if (!FlashRamPageExplained((sector * FLASHRAM_PAGES_PER_SECTOR) + p, page, reference)) {
                        return false;
                    }

                    sector_matches = false;
                }
            }

            if (sector_matches) {
                continue;
            }

            if (count == FLASHRAM_REPAIR_SECTORS) {
                return false;
            }

            differ[count] = sector;
            count += 1;
        }

        if (count == 0) {
            return true;
        }

        for (uint32_t i = 0; i < count; i += 1) {
            // The cache holds a sector that matches the cart, so it can be
            // replaced.
            memcpy(gFlashSector, &gFlashImage[differ[i] * (FLASHRAM_SECTOR_SIZE / 2u)], FLASHRAM_SECTOR_SIZE);
            gFlashSectorNumber = differ[i];
            gFlashSectorDirty = true;
            for (uint32_t p = 0; p < FLASHRAM_PAGES_PER_SECTOR; p += 1) {
                gFlashPageWritten[p] = true;
            }

            if (!FlashRamWriteBackCached()) {
                return false;
            }
        }
    }

    return false;
}

// After a failure, the sector stays cached and dirty, so that reads of the
// save file return the data the host wrote, and a later flush from an
// eject or a SYNCHRONIZE CACHE writes it back again, and compares the
// whole FlashRAM again.
bool FlashRamFlush(void)
{
    if (gFlashSectorDirty) {
        if (!gFlashImageValid) {
            if (!FlashRamReadImage()) {
                gFlashFailed = true;
                return false;
            }

            gFlashImageValid = true;
        }

        if (!FlashRamWriteBackCached()) {
            gFlashFailed = true;
            return false;
        }
    }

    // Without a command since the last matching comparison, the cart
    // still matches the image.
    if (gFlashCheckPending && !FlashRamCheckImage()) {
        gFlashFailed = true;
        return false;
    }

    gFlashCheckPending = false;
    gFlashSuspectCount = 0;
    gFlashFailed = false;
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

// Number of times a 512-byte SRAM read or write is repeated: a read until
// two reads in a row match, and a write until it reads back.
#define SRAM_ATTEMPTS 4u

// Reads 256 halfwords from the cart bus at address, then the second
// halfword again with its own address. Reads of an undriven bus give the
// low 16 bits of the address set before the read, the same value for the
// whole burst, so the second read differs from the burst. Returns false
// if it does, for example after the contact is lost.
static bool SRAMReadHalfwords(uint32_t address, uint16_t *dst)
{
    set_address(address);
    for (uint32_t i = 0; i < 256; i += 1) {
        dst[i] = read16();
    }

    set_address(address + 2);
    return read16() == dst[1];
}

// Reads 256 halfwords until two reads in a row match. Returns false if
// they differ SRAM_ATTEMPTS times.
static bool SRAMReadHalfwordsChecked(uint32_t address, uint16_t *dst)
{
    // Static, to keep the stack within PICO_STACK_SIZE.
    static uint16_t check[256];

    bool driven = SRAMReadHalfwords(address, dst);
    for (uint32_t attempt = 0; attempt < SRAM_ATTEMPTS; attempt += 1) {
        bool check_driven = SRAMReadHalfwords(address, check);
        if (driven && check_driven && (memcmp(check, dst, sizeof(check)) == 0)) {
            return true;
        }

        memcpy(dst, check, sizeof(check));
        driven = check_driven;
    }

    return false;
}

static void SRAMWriteHalfwords(uint32_t address, const uint16_t *src)
{
    set_address(address);
    busy_wait_at_least_cycles(READ_LOW_DELAY_NS * 2);
    for (uint32_t i = 0; i < 256; i += 1) {
        write16(src[i]);
        busy_wait_at_least_cycles(READ_LOW_DELAY_NS);
    }

    // No idea why this is needed but without this the first 16b does not get the correct value.
    set_address(address);
    busy_wait_at_least_cycles(READ_LOW_DELAY_NS * 2);
    for (uint32_t i = 0; i < 2; i += 1) {
        write16(src[i]);
        busy_wait_at_least_cycles(READ_LOW_DELAY_NS);
    }
}

// Size of the SRAM save, and number of times the whole SRAM is compared
// after a write.
#define SRAM_SIZE            (32u * 1024u)
#define SRAM_VERIFY_PASSES   4u

// Largest number of 512-byte blocks written again after one comparison.
// A write burst with a bad address bit spans at most 2 blocks.
#define SRAM_REPAIR_BLOCKS   2u

// Largest number of halfwords written again after the FlashRAM probe at
// power-up: each probe and the restore of the first 4 bytes write 2.
#define SRAM_PROBE_HALFWORDS (2u * (FLASHRAM_PROBE_ATTEMPTS + 1u))

// Image of the whole SRAM. It is read before the first write and holds
// the data of every write since then. gSramWrittenBlocks has a bit set for
// each 512-byte block written since the last matching comparison.
// gSramUnsettled has a bit set for each block whose last write never read
// back, so that the cart may hold the old or the new data in it.
static uint16_t gSramImage[SRAM_SIZE / 2u];
static bool gSramImageValid = false;
static uint64_t gSramWrittenBlocks = 0;
static uint64_t gSramUnsettled = 0;

static bool SRAMImageHolds(uint32_t head)
{
    return (gSramImage[0] == (uint16_t)(head >> 16)) && (gSramImage[1] == (uint16_t)head);
}

// Returns true if x is 0 or has a single bit set.
static bool SRAMAtMostOneBit(uint32_t x)
{
    return (x & (x - 1u)) == 0;
}

// Returns true if value at halfword index h can come from a write burst of
// a block written since the last matching comparison, with one bad bit in
// the address. The SRAM decodes the low 15 address bits, so the burst then
// starts at the block offset with one of bits 1 to 14 flipped, and wraps
// at the end of the save.
static bool SRAMHalfwordExplained(uint32_t h, uint16_t value)
{
    for (uint32_t b = 0; b < (SRAM_SIZE / 512u); b += 1) {
        if ((gSramWrittenBlocks & (1ull << b)) == 0) {
            continue;
        }

        for (uint32_t bit = 1; bit < 15; bit += 1) {
            uint32_t start = ((b * 512u) ^ (1u << bit)) & (SRAM_SIZE - 1u);
            uint32_t i = (((h * 2u) - start) & (SRAM_SIZE - 1u)) / 2u;
            if ((i < 256u) && (value == gSramImage[(b * 256u) + i])) {
                return true;
            }
        }
    }

    return false;
}

// Reads the whole SRAM into gSramImage until two passes in a row match.
// Each block of a pass is read until two reads match, but two matching
// bad reads of a block would put wrong data in the image, and the
// comparison after a write would then write it to the cart.
static bool SRAMReadImage(void)
{
    gSramUnsettled = 0;
    static uint16_t block[256];
    for (uint32_t offset = 0; offset < SRAM_SIZE; offset += 512u) {
        if (!SRAMReadHalfwordsChecked(SRAM_ADDRESS_START + offset, &gSramImage[offset / 2u])) {
            return false;
        }
    }

    for (uint32_t attempt = 0; attempt < SRAM_ATTEMPTS; attempt += 1) {
        bool matches = true;
        for (uint32_t offset = 0; offset < SRAM_SIZE; offset += 512u) {
            uint16_t *image = &gSramImage[offset / 2u];
            if (!SRAMReadHalfwordsChecked(SRAM_ADDRESS_START + offset, block)) {
                return false;
            }

            if (memcmp(block, image, sizeof(block)) != 0) {
                memcpy(image, block, sizeof(block));
                matches = false;
            }
        }

        if (matches) {
            return true;
        }
    }

    return false;
}

// Writes 512 bytes of the image at offset into the save, and repeats the
// write until the data reads back.
static bool SRAMWriteBlock(uint32_t offset)
{
    static uint16_t readback[256];
    const uint16_t *data = &gSramImage[offset / 2u];
    gSramWrittenBlocks |= 1ull << (offset / 512u);
    for (uint32_t attempt = 0; attempt < SRAM_ATTEMPTS; attempt += 1) {
        SRAMWriteHalfwords(SRAM_ADDRESS_START + offset, data);
        if (SRAMReadHalfwordsChecked(SRAM_ADDRESS_START + offset, readback) &&
            (memcmp(readback, data, sizeof(readback)) == 0)) {
            return true;
        }
    }

    return false;
}

// Compares the whole SRAM with gSramImage. A block that differs is
// written again from the image, and the comparison is repeated, up to
// SRAM_VERIFY_PASSES times. Marks the image valid if the SRAM matches.
//
// A data bit that read wrong through the whole image read, for example
// after a bad contact that has since recovered, makes the blocks with
// that bit set in the save differ, and writing them from the image would
// spread the bad bit over the save. A misdirected write changes at most
// SRAM_REPAIR_BLOCKS blocks, and each changed halfword holds the data of
// a written block at the place SRAMHalfwordExplained() gives. If more
// blocks differ, or a halfword differs in another way, the comparison
// fails without a write.
static bool SRAMCheckImage(void)
{
    static uint16_t block[256];
    for (uint32_t pass = 0; pass < SRAM_VERIFY_PASSES; pass += 1) {
        uint32_t differ[SRAM_REPAIR_BLOCKS];
        uint32_t count = 0;
        for (uint32_t offset = 0; offset < SRAM_SIZE; offset += 512u) {
            if ((gSramUnsettled & (1ull << (offset / 512u))) != 0) {
                continue;
            }

            if (!SRAMReadHalfwordsChecked(SRAM_ADDRESS_START + offset, block)) {
                return false;
            }

            if (memcmp(block, &gSramImage[offset / 2u], sizeof(block)) != 0) {
                if (count == SRAM_REPAIR_BLOCKS) {
                    return false;
                }

                for (uint32_t i = 0; i < 256; i += 1) {
                    uint32_t h = (offset / 2u) + i;
                    if ((block[i] != gSramImage[h]) && !SRAMHalfwordExplained(h, block[i])) {
                        return false;
                    }
                }

                differ[count] = offset;
                count += 1;
            }
        }

        if (count == 0) {
            gSramImageValid = true;
            gSramWrittenBlocks = 0;
            return true;
        }

        for (uint32_t i = 0; i < count; i += 1) {
            if (!SRAMWriteBlock(differ[i])) {
                return false;
            }
        }
    }

    return false;
}

// Compares the whole SRAM with gSramImage after the FlashRAM probe and the
// restore of the first 4 bytes. Only those writes can have changed the
// save. Each writes 2 halfwords at offset 0, or with one bad address bit
// at an offset with one of bits 1 to 14 set. A difference is written
// again from the image only if the cart reads as the first halfword of
// the probe, 0xE100, or of the restored head at such an offset, or as the
// second, 0x0000 or the low half of the head, 2 bytes after one, and only
// up to SRAM_PROBE_HALFWORDS halfwords. Any other difference means that
// the image or the reads are wrong, and the comparison fails without a
// write. Marks the image valid if the SRAM matches.
static bool SRAMCheckProbe(uint32_t head)
{
    static uint16_t block[256];
    for (uint32_t pass = 0; pass < SRAM_VERIFY_PASSES; pass += 1) {
        uint32_t differ[SRAM_PROBE_HALFWORDS];
        uint32_t count = 0;
        for (uint32_t offset = 0; offset < SRAM_SIZE; offset += 512u) {
            if (!SRAMReadHalfwordsChecked(SRAM_ADDRESS_START + offset, block)) {
                return false;
            }

            for (uint32_t i = 0; i < 256; i += 1) {
                if (block[i] == gSramImage[(offset / 2u) + i]) {
                    continue;
                }

                uint32_t h = (offset / 2u) + i;
                bool first = SRAMAtMostOneBit(h * 2u) &&
                             ((block[i] == 0xE100) || (block[i] == (uint16_t)(head >> 16)));
                bool second = (h > 0) && SRAMAtMostOneBit((h - 1u) * 2u) &&
                              ((block[i] == 0x0000) || (block[i] == (uint16_t)head));
                bool written = first || second;
                if (!written || (count == SRAM_PROBE_HALFWORDS)) {
                    return false;
                }

                differ[count] = offset;
                count += 1;
            }
        }

        if (count == 0) {
            gSramImageValid = true;
            gSramWrittenBlocks = 0;
            return true;
        }

        for (uint32_t i = 0; i < count; i += 1) {
            if (((i == 0) || (differ[i] != differ[i - 1])) && !SRAMWriteBlock(differ[i])) {
                return false;
            }
        }
    }

    return false;
}

// With a bad bit in the address of a write, the data is stored in another
// part of the save, and only the missing write is seen in the read-back.
// The whole SRAM is therefore read into an image before the first write,
// and compared with it after each write. After a failed write, the image
// keeps the data of the host, and the next write repeats the comparison.
// A block whose write never read back is left out of the comparison until
// a later write of it reads back, so that its data is never written by a
// write of another block, and a write of another block does not fail on
// it.
bool SRAMWrite512B(uint32_t address, unsigned char *buffer, bool flip)
{
    if (address >= SRAM_SIZE) {
        return false;
    }

    if (!gSramImageValid) {
        if (!SRAMReadImage()) {
            return false;
        }

        gSramImageValid = true;
    }

    uint16_t *data = &gSramImage[address / 2u];
    for (uint32_t i = 0; i < 256; i += 1) {
        uint16_t value = (uint16_t)(buffer[i * 2] | (buffer[i * 2 + 1] << 8));
        data[i] = (flip != false) ? flip16(value) : value;
    }

    uint64_t bit = 1ull << (address / 512u);
    if (!SRAMWriteBlock(address)) {
        gSramUnsettled |= bit;
        return false;
    }

    gSramUnsettled &= ~bit;
    return SRAMCheckImage();
}

bool FlashRamRead512B(uint32_t address, uint16_t *buffer, bool flip)
{
    uint32_t sector = address / FLASHRAM_SECTOR_SIZE;
    for (uint32_t x = 0; x < 4; x += 1) {
        uint32_t offset = address + (x * FLASHRAM_PAGE_SIZE);
        uint16_t *dst = &buffer[x * FLASHRAM_PAGE_HALFWORDS];

        // Pages of the cached sector come from the cache, which holds
        // writes not yet written back. After a command that did not take
        // effect at its own page, the other sectors of the cart may differ
        // from the image, which holds the data of every write-back, so
        // the other pages come from the image. Commands that took effect
        // changed only their own pages, and the other pages then come from
        // the cart.
        if (sector == gFlashSectorNumber) {
            memcpy(dst, &gFlashSector[(offset % FLASHRAM_SECTOR_SIZE) / 2u], FLASHRAM_PAGE_SIZE);
        } else if (gFlashSuspectCount > 0) {
            memcpy(dst, &gFlashImage[offset / 2u], FLASHRAM_PAGE_SIZE);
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

bool SRAMRead512B(uint32_t address, uint16_t *buffer, bool flip)
{
    if (!SRAMReadHalfwordsChecked(SRAM_ADDRESS_START + address, buffer)) {
        return false;
    }

    if (flip != false) {
        for (uint32_t i = 0; i < 256; i += 1) {
            buffer[i] = flip16(buffer[i]);
        }
    }

    return true;
}
