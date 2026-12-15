# N64xCart Dumper

N64xCart Dumper is a source-available hardware / firmware project for dumping Nintendo 64 cartridges as a USB mass storage device. It is based on the excellent DreamDumper64 project and the `DrmDmp64_mass` firmware, with changes for the N64xCart Dumper hardware.

<p align="center">
  <img src="extras/N64xCart-Dumper.png" alt="N64xCart-Dumper assembled board" width="720">
</p>

## About This Fork

This is a fork of [Auroxin/N64xCart-Dumper](https://github.com/Auroxin/N64xCart-Dumper). The hardware is the same. The firmware has fixes from testing on a v2.1 board and verified save writes.

Main differences from the original firmware:

- ROM reads use the ALE pins of the N64xCart Dumper boards, so ROM dumps on v2.1 are correct.
- EEPROM, FlashRAM and SRAM writes are read back from the cartridge and checked. Failed reads and writes return an error to the host.
- The SRAM bytes overwritten by the FlashRAM probe at power-up are written back.
- Builds with Pico SDK 2.x.

See [Firmware](#firmware) for the full list. The rest of this README is from the original project, with updates for the new firmware.

## Project Status

This repository contains:

- `firmware/N64xCartDumper/` - RP2040 firmware adapted for the N64xCart Dumper board.
- `hardware-v2.1/` - current and recommended KiCad and production files.
- `hardware-v1.1/` - legacy hardware files, retained for reference only.
- `extras/` - extra project files, if any.

The device appears to the computer as a USB mass storage device. The virtual FAT16 disk exposes N64 cartridge data and save data files such as ROM, EEPROM, SRAM and FlashRAM where supported by the firmware. See [Using the Device](#using-the-device) before writing save data back to a cartridge.

## Origin and Credits

This project exists because of prior open source work. Please visit and support the original authors:

- DreamDumper64 hardware project by khill25: https://github.com/khill25/Dreamdumper
- `DrmDmp64_mass` firmware by nopjne: https://github.com/nopjne/drmdmp64_mass
- Special thanks to [selunders](https://github.com/selunders/N64xCart-Dumper/tree/read_eeprom) for identifying the hardware v1.1 issues affecting CIC information and EEPROM reading, and for providing a detailed repair proposal that helped guide the updated hardware design.
- TinyUSB USB stack: https://github.com/hathach/tinyusb
- Raspberry Pi Pico / RP2040 SDK ecosystem: https://github.com/raspberrypi/pico-sdk

My changes are focused on adapting the firmware and hardware layout for the N64xCart Dumper board, including the PCB layout, production files, and acrylic enclosure design.


## Hardware

The hardware in this repository was redrawn and laid out for the N64xCart Dumper form factor while following the DreamDumper64 hardware principles.

> [!IMPORTANT]
> **Use hardware v2.1 for all new DIY builds. Do not build hardware v1.1.** Version 1.1 does not support reading CIC chip information from N64 cartridges or reading EEPROM save data. Hardware v2.1 resolves these limitations and is expected to be the final hardware revision. The v1.1 files remain in this repository for historical reference only.

<p align="center">
  <img src="extras/N64xCart-Dumper-v2.1.jpg" alt="N64xCart Dumper v2.1 hardware rear view" width="620">
  <br>
  <sub><strong>N64xCart Dumper v2.1 — Rear view</strong></sub>
</p>

Current, recommended hardware files:

- KiCad project: `hardware-v2.1/PCB/N64xCartDumper-v2.1.kicad_pro`
- Schematic: `hardware-v2.1/PCB/N64xCartDumper-v2.1.kicad_sch`
- PCB layout: `hardware-v2.1/PCB/N64xCartDumper-v2.1.kicad_pcb`
- Production archive: `hardware-v2.1/production/N64xCart-Dumper-v2.1-20260813.zip`

Legacy v1.1 files are under `hardware-v1.1/` and are not recommended for manufacturing.

## Firmware

The firmware is based on `DrmDmp64_mass`, a mass storage device firmware for DreamDumper64. It has been modified for the N64xCart Dumper hardware.

Important local changes include:

- USB product strings changed to `N64xCart Dumper`.
- Hardware pin and LED configuration adapted for this board.
- Virtual disk label/product information updated for N64xCart Dumper.
- Project files arranged under `firmware/N64xCartDumper/`.

Changes in this fork:

- ALE_L and ALE_H on GPIO16 and GPIO17, the pins of both N64xCart Dumper boards, with an address setup time of about 180 ns. GPIO28 is an input.
- Status LED on GPIO29 for hardware v2.1. Use `-DN64XCART_LED_PIN=26` for v1.1.
- Detection of ROM sizes that are not a power of two, such as the 40 MB Paper Mario and Ogre Battle 64 carts. The size is detected until two results match. The first halfword of the ROM header is read throughout, and a detection in which it reads wrong does not count. The size is used only if the header also reads correctly after the detection. Each 512-byte ROM read is repeated until two reads match, each followed by a good read of that halfword, so that a cartridge that has lost contact does not read as data.
- Detection of the 5101 and 7102 CICs, and of the 5167 CIC of 64DD conversion hacks.
- The first 4 bytes of SRAM are read before the FlashRAM probe at power-up and written back after it, unless the probe finds a FlashRAM. If they do not read back, `CartTest.txt` shows an error with the original 4 bytes, and the SRAM save is read-only. If they read differently each time, if the second halfword of a burst read differs from a separate read of it, or if they read as an undriven bus while the rest of the save area reads as data, the probe is skipped. If the result of the probe reads differently each time, the save type is unknown. In both cases, the cart is listed without an SRAM or FlashRAM save, and `CartTest.txt` shows an error. After a lost status command, a FlashRAM reads as an SRAM, so the command is sent up to 3 times until the FlashRAM ID reads back.
- SRAM saves are 32 KB files. SRAM is reported as absent on FlashRAM carts. A FlashRAM of an unknown type is listed without a save file.
- SRAM reads are repeated until two reads match. Each read of 512 bytes is followed by a separate read of its second halfword, which differs from the burst on an undriven bus, so that a cartridge that has lost contact does not read as data. Each 512-byte SRAM write is read back and repeated up to 4 times on a mismatch. At power-up, before the FlashRAM probe, the whole SRAM is read into a 32 KB RAM image until two passes match. If the image differs from the first 4 bytes read before the probe, or if the read of the image fails on a cart addressed in bytes, the probe is skipped, and the cart is listed without an SRAM or FlashRAM save. A FlashRAM of type 0x1E is addressed in halfwords, and the read of the image fails on it. After the probe and the restore of the first 4 bytes, the whole SRAM is compared with that image, and up to 8 halfwords that read as the data of up to 3 probes or of the restore, at an offset that a bad address bit can give, are written again, so that a probe with a bad address bit is repaired too. Any other difference means that the image or the reads are wrong. If the read fails and the probe still runs, or if the comparison or the repair fails on an SRAM cart, `CartTest.txt` shows an error, and the SRAM save is read-only. After each write, the whole SRAM is compared with the image, and a 512-byte block that differs is written again, up to 4 passes. A block whose write fails is left out of the comparison until a later write of it reads back, so that a write of another block does not fail on it. A write with a bad address bit puts the written data at an offset that differs in one bit, and changes at most 2 blocks. If more blocks differ, or a halfword differs in another way, the write fails without a repair.
- Each EEPROM block is read until two reads match. A written block is read back 15 ms after the write and rewritten up to 4 times on a mismatch. If the write changed the other block of the 16-byte row, the original contents of that block are written back. After each write, the 512-byte sector is compared with the data from the host until it matches, and a block that differs is written again, so that two matching bad reads cannot make a block read as already written or give a wrong copy of the other block of the row. Before a 512-byte sector is written, the whole EEPROM is read until two passes match. A write command with a bad bit in the block number stores its data in another block and leaves its own block as it was. After a write command whose block does not read back with the data, the whole EEPROM is compared with its contents from before the write, and a block outside the sector that changed is written back if it reads as the data of such a command, at a block number one bit away. If more than 4 blocks differ, or a block differs in another way, the write fails without a repair. A sector is taken as already holding the data only if it matches in two separate reads. After a failed write with such a command, the next write compares the whole EEPROM even if its sector already holds the data. The blocks of the failed write that did not read back with the new data are left out of the comparison. EEPROM access is limited to the size of the EEPROM, so the extra bytes of a 2048-byte save written to a 4 Kbit cart are dropped.
- FlashRAM writes are collected in a RAM copy of one 16 KB sector and written back a whole sector at a time. Each page is read until two reads match, and each read is followed by a read of the FlashRAM ID, so that a cartridge that has lost contact does not read as data. Before the first erase or program command, the whole FlashRAM is read into a 128 KB RAM image until two passes match. The pages the host did not write are compared with that image again before anything is erased, and copied from it into the RAM copy after the check. A page that differs is read a third time. If that read matches the image, the page counts as unchanged. If it matches the second read, the page is written again from the image. Otherwise the write-back fails without changing the cartridge. Without an erase, only the pages the host wrote and the pages that differ from the image are programmed. After an erase, every page of the sector that differs from the RAM copy is programmed, and a failed page or a page that cannot be read does not stop the write-back. A second timeout, or a cart that stops responding after a timeout, stops it. After a failed write-back, the sector stays in RAM, and reading the save returns the RAM copy for that sector. An erase went to its own page if the page had a 0 bit before it and reads as blank after it, and a program went to its own page if the page read differently before it and reads back after it. After any other erase or program command, the other sectors are read from the RAM image. Otherwise they are read from the cartridge. An eject or a SYNCHRONIZE CACHE from the host writes it back again. After each write-back that sent an erase or program command, the whole FlashRAM is compared with the image, and a sector that differs is written again. A command with a bad bit in the page number changes the page or the sector at that page number and leaves its own page as it was. A difference counts only if a command did not go to its own page: a blank page in a sector one bit away from the page of such an erase, or a page one bit away from the page of such a program that reads as its image ANDed with the programmed data. If more than 2 sectors differ, if more than 2 pages the host did not write differ in the check before an erase, or if a page differs in another way, the image or the reads are wrong, and the write-back fails without a command.
- EEPROM and FlashRAM transfers time out, and failed reads and writes fail the SCSI command. The sense data gives a medium error for a failed cart read or write, and write protected for a write outside a writable save file. Only an ejected drive reports the medium as not present.
- Every cluster outside the files is marked bad in the FAT, so the drive doesn't have any free space and writes outside the save files fail. Writes to a save file fail after the host deletes it, while the directory or FAT written by the host places another file on the clusters of the save, and while the root directory holds a folder. Writes that end before the end of a sector fail. The volume passes fsck_msdos.
- Status LED stays on during writes and until cached FlashRAM data is written back, and blinks fast after a failed FlashRAM write-back until a later write-back succeeds.
- Firmware version in `CartTest.txt`.
- USB VID and PID set at configure time. The USB serial number is the unique ID of the board. The CDC serial port from the TinyUSB example is removed.
- Standard Pico SDK 2.x project, built with the TinyUSB bundled with the SDK.

## Building Firmware

The firmware is a standard Pico SDK project in `firmware/N64xCartDumper/`. Requirements:

- [Pico SDK](https://github.com/raspberrypi/pico-sdk) 2.0.0 or later (tested with 2.3.1), with the `lib/tinyusb` submodule checked out. TinyUSB comes from the SDK.
- CMake 3.13 or later (tested with 4.5.1).
- Arm GNU Toolchain (`arm-none-eabi-gcc`, tested with 15.2).

Build:

```sh
git clone -b 2.3.1 https://github.com/raspberrypi/pico-sdk.git ~/pico-sdk
git -C ~/pico-sdk submodule update --init lib/tinyusb
export PICO_SDK_PATH=~/pico-sdk

cd firmware/N64xCartDumper
cmake -B build
cmake --build build
```

To flash, hold BOOTSEL while connecting the board, then copy `build/N64xCartDumper.uf2` to the `RPI-RP2` drive.

Build options, passed to the first `cmake` command:

- `-DN64XCART_LED_PIN=26` builds for the legacy v1.1 board, which has the status LED on GPIO26. The default, 29, is for hardware v2.1.
- `-DN64XCART_USB_VID=0x....` and `-DN64XCART_USB_PID=0x....` set the USB IDs. The default is the TinyUSB test VID 0xCafe.
- The build type defaults to Debug, because the cartridge bus timing has only been tested with it.
- `-DN64XCART_VERSION=...` sets the firmware version shown in `CartTest.txt`. The default is the output of `git describe --tags --always --dirty` when `cmake` runs, so rerun `cmake` after a commit to update it.

## Using the Device

Insert the cartridge before connecting USB. The firmware reads the cartridge header, ROM size and save type once at power-up. Always unplug USB before removing or swapping a cartridge: hot-swapping is unsupported, and a swapped cartridge would be accessed with the ROM size and save type of the previous one.

Status LED:

- Fast blink (100 ms) before the drive appears: the cartridge header could not be read, or it read wrong during or after the ROM size detection. USB is not started. The header is read and the size detected again after each blink, and the drive appears once both succeed. If the blinking goes on, unplug, reseat or clean the cartridge, and try again.
- 250 ms blink: not mounted by the host.
- 1 s blink: mounted.
- 2.5 s blink: USB suspended.
- Steady on while mounted: the host is writing, or cached FlashRAM data has not yet been written back to the cartridge. The write-back starts 1 s after the last write and can take a few seconds. Do not unplug until the blinking resumes.
- Fast blink (100 ms) while mounted: a FlashRAM write-back failed, and every later FlashRAM write fails. The save on the cartridge may be incomplete. The failed sector is kept in RAM until USB is unplugged. Eject the drive to write it back again. If the eject fails, copy the save file off the drive. The failed sector comes from RAM. The rest of the save comes from the RAM image after an erase or program command that did not go to its own page, and otherwise from the cartridge, in which case the rest of the copy is correct only if the cartridge reads correctly. Then unplug, reseat the cartridge and write the save again. macOS may unmount the volume before it sends the eject command, so after a failed eject the volume may have to be mounted again first, for example with `diskutil mount`.

Files on the drive:

| File | Contents |
| --- | --- |
| `ROM.v64` | ROM in v64 (halfword-swapped) byte order |
| `ROMF.z64` | ROM in z64 (big-endian) byte order |
| `ROM.eep`, `ROMF.eeprom` | EEPROM save, if present |
| `ROM.fla` | SRAM (32 KB) or FlashRAM (128 KB) save, if present, halfword-swapped |
| `ROMF.ram` / `ROMF.flash` | SRAM (32 KB) / FlashRAM (128 KB) save, if present, big-endian |
| `CartTest.txt` | Cartridge test report |

### Writing saves

Save files can be written back to the cartridge. Only the existing save files are writable, so the drive doesn't have any free space and copying any new file to it fails with a full-disk error.

- Overwrite the existing save file in place with a file of the same size, for example `dd if=game.sra of=/Volumes/<drive>/ROMF.ram conv=notrunc`. `cp` onto the existing file also works; on macOS use `cp -X`, so that extended attributes are not written to a `._` file, for which the drive doesn't have any free space. File managers that copy to a temporary file first and then rename it fail with a full-disk error.
- Do not delete or rename a save file. Writes to it fail until a file with the original name exists again.
- A 2048-byte EEPROM save from an emulator can be written to a 4 Kbit EEPROM cart. Only the first 512 bytes are stored.
- Dezaemon 3D has 96 KB of banked SRAM. Only the first 32 KB is listed.
- Eject the drive before unplugging it. The FlashRAM write-back starts 1 s after the last write, or immediately on eject, and the eject completes after it. After a failed FlashRAM write-back, the eject fails as well.
- The host caches file contents. To check a written save, eject and reconnect the device, then read the file again.

## Buying a Finished Unit

I also sell assembled N64xCart Dumper units on AliExpress. Units sold through the product link below use the latest v2.1 hardware. Buying one helps support the time spent on PCB layout, testing, assembly, enclosure design, and continued project maintenance.

- Support Us: [Product Link](https://www.aliexpress.com/item/1005012654363194.html)

Thank you for supporting this project. If you build your own non-commercial unit, improve the design, or find a bug, contributions and feedback are welcome.

## License Notes

The original N64xCart Dumper hardware designs, documentation, and project-specific modifications are licensed for **personal and other non-commercial use only** under the terms in [`LICENSE`](LICENSE). Commercial use—including manufacturing or selling boards, assembled units, kits, or derivative products—is prohibited without prior written permission from the applicable copyright holder.

This non-commercial restriction means the project is source-available, but it is not Open Source Hardware or open-source software under the commonly accepted OSI/OSHWA definitions.

This repository also contains code and design work derived from third-party projects. The project-level license does not replace or restrict third-party rights. Check the original projects, file headers, and bundled license files for the terms that apply to those materials:

- `DrmDmp64_mass`: https://github.com/nopjne/drmdmp64_mass
- DreamDumper64: https://github.com/khill25/Dreamdumper
- TinyUSB (MIT license), built from the copy bundled with the Pico SDK: https://github.com/hathach/tinyusb. `src/usb_descriptors.c` and `src/tusb_config.h` are derived from TinyUSB examples and keep the TinyUSB license header.

Source files inherited from `DrmDmp64_mass` include their original copyright notices and headers. Third-party components remain the property of their respective copyright holders and are governed by their respective terms.

## Disclaimer

This is an independent hobbyist/source-available hardware project. It is not affiliated with or endorsed by Nintendo. Use it only with cartridges and data you legally own and are allowed to back up under your local laws.
