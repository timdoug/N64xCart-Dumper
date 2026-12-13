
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
#include "pico/stdlib.h"

#include "pico/platform.h"
#include "hardware/gpio.h"
#include "hardware/pio.h"
#include "joybus.pio.h"
#include "joybus.h"

// Number of times each EEPROM command is sent before giving up.
#define EEPROM_ATTEMPTS 11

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
            result[i / 2] += (uint32_t)(1 << (2 * (8 * (i % 2) + j) + 1));
            result[i / 2] += (uint32_t)((!!(command[i] & (0x80u >> j))) << (2 * (8 * (i % 2) + j)));
        }
    }
    // End bit
    result[len / 2] += 3 << (2 * (8 * (len % 2)));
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
// response. The command is sent up to EEPROM_ATTEMPTS times in all, until
// the first response byte arrives. Returns false if the first byte never
// arrives or a later byte times out.
static bool __time_critical_func(EepromCommand)(const uint8_t *command, int length, uint8_t *response, int response_length)
{
    uint32_t result[8];
    int resultLen;
    convertToPio(command, length, result, &resultLen);

    uint32_t firstInput = 0xFFFFFFFF;
    for (uint32_t attempt = 0; (attempt < EEPROM_ATTEMPTS) && (firstInput == 0xFFFFFFFF); attempt += 1) {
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
    ReadCount = 0;
    gEepromSize = 0;
    const uint8_t infoCommand[] = {0x00};
    uint8_t info[3];
    if (EepromCommand(infoCommand, sizeof(infoCommand), info, sizeof(info)) && (info[0] == 0)) {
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

bool __time_critical_func(ReadEepromData)(uint32_t offset, uint8_t *buffer)
{
    if (gEepromSize == 0) {
        return false;
    }

    // Read the eeprom.
    for (uint32_t ReadIndex = 0; ReadIndex < 64; ReadIndex += 1) {
        const uint8_t readCommand[] = {0x04, (uint8_t)(ReadIndex + offset)};
        if (!EepromCommand(readCommand, sizeof(readCommand), &buffer[ReadIndex * 8], 8)) {
            return false;
        }

        sleep_us(200);
    }

    return true;
}

bool __time_critical_func(WriteEepromData)(uint32_t offset, uint8_t *buffer)
{
    if (gEepromSize == 0) {
        return false;
    }

    // Write the eeprom.
    for (uint32_t WriteIndex = 0; WriteIndex < 64; WriteIndex += 1) {
        uint8_t writeCommand[10] = {0x05, (uint8_t)(WriteIndex + offset)};
        for (uint i = 0; i < 8; i += 1) {
            writeCommand[i + 2] = buffer[i + (WriteIndex * 8)];
        }

        uint8_t status;
        if (!EepromCommand(writeCommand, sizeof(writeCommand), &status, 1)) {
            return false;
        }

        if (status != 0) {
            sleep_ms(10);
        }

        sleep_us(200);
    }

    return true;
}
