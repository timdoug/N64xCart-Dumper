/**
 * SPX-License-Identifier: BSD-2-Clause
 *
 * Virtual FAT16 volume of the cart, served over USB mass storage.
 */

#pragma once

// Called when the host configures the device: after it is connected, or
// after a bus reset. An earlier eject is cleared. A resume from suspend
// doesn't configure the device again, so an eject stays in effect across a
// suspend. The save checks start again from the generated directory and
// FAT only if the drive was ejected, because the volume can stay mounted on
// the host across a bus reset, with the directory and FAT cached.
void virtualdisk_mounted(void);
