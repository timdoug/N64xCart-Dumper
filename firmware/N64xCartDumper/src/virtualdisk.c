/**
 * SPX-License-Identifier: BSD-2-Clause 
 * Copyright (c) 2023 - NopJne
 * 
 * Virtual FAT16 disk construction.
 * Exposes the EEPROM, FlashRam, SRAM and catridge ROM as a file on a mass storage device.
 * Z64 are the byteflipped equivalents of the same data as the V64.
 * Filenames are separate to allow direct interaction with emulators and the savegames based on byteflipping modes.
 * ROM.V64 holds the halfwords read from the bus unchanged, which is the v64 byte order.
 * ROMF.z64 (RomF stands for Rom Flipped) is in z64 byte order. ROM.fla holds the SRAM or
 * FlashRAM save in the byte order of ROM.V64, and ROMF.ram or ROMF.flash in the byte order
 * of ROMF.z64. The EEPROM save is not flipped: ROM.eep and ROMF.eeprom hold the same bytes.
 */

#include "bsp/board_api.h"
#include "tusb.h"
#include "n64cartinterface.h"
#include "status_led.h"
#include "virtualdisk.h"
#include <ctype.h>

#if CFG_TUD_MSC

// whether host does safe-eject
static bool ejected = false;

static void save_tracking_reset(void);

// TinyUSB sets the sense to medium not present after every READ10 or
// WRITE10 callback that returns -1, so the callbacks record the actual
// cause here, and tud_msc_request_sense_cb() returns it to the host. The
// record is cleared at the start of each command, so that a REQUEST SENSE
// returns it only for the command that failed.
static struct {
  bool valid;
  uint8_t key;
  uint8_t asc;
} rw_sense;

// Records the sense for a failed read or write and returns -1.
static int32_t rw_fail(uint8_t key, uint8_t asc)
{
  rw_sense.valid = true;
  rw_sense.key = key;
  rw_sense.asc = asc;
  return -1;
}

// Additional sense codes.
#define ASC_WRITE_ERROR       0x0C
#define ASC_READ_ERROR        0x11
#define ASC_LBA_OUT_OF_RANGE  0x21
#define ASC_INVALID_FIELD     0x24
#define ASC_WRITE_PROTECTED   0x27
#define ASC_MEDIUM_NOT_PRESENT 0x3A

// Failed reads and writes of the cart, writes to the ROM files, the
// report and the clusters outside the files, and writes to a save file
// that fails the checks of save_writable().
#define READ_ERROR()      rw_fail(SCSI_SENSE_MEDIUM_ERROR, ASC_READ_ERROR)
#define WRITE_ERROR()     rw_fail(SCSI_SENSE_MEDIUM_ERROR, ASC_WRITE_ERROR)
#define WRITE_PROTECTED() rw_fail(SCSI_SENSE_DATA_PROTECT, ASC_WRITE_PROTECTED)

#define CLUSTER_UP_SHIFT 0u
#define CLUSTER_UP_MUL (1u << CLUSTER_UP_SHIFT)
#define VOLUME_SIZE (CLUSTER_UP_MUL * 256u * 1024u * 1024u)
#define SECTOR_SIZE 512u
#define SECTOR_COUNT (VOLUME_SIZE / SECTOR_SIZE)

uint8_t CartTestText[2 * 1024] = 
"\nCart tester report:\n\n"
"    EEPROM    - Not present\n"
"    SRAM      - Not present\n"
"    FlashRam  - Not present\n"
"    CIC       - PAL 6102\n"
"    Romsize   - 16MB\n"
"    RomName   - Placeholder\n"
"    RomID     - 00000000\n"
"    RomRegion - Europe\n";

#define vd_sector_count() SECTOR_COUNT
enum
{
  DISK_BLOCK_NUM  = SECTOR_COUNT, // 8KB is the smallest size that windows allow to mount
  DISK_BLOCK_SIZE = 512
};

// Fri, 05 Sep 2008 16:20:51
#define RASPBERRY_PI_TIME_FRAC 100
#define RASPBERRY_PI_TIME ((16u << 11u) | (20u << 5u) | (51u >> 1u))
#define RASPBERRY_PI_DATE ((28u << 9u) | (9u << 5u) | (5u))
//#define NO_PARTITION_TABLE

#define CLUSTER_SIZE (32768u * CLUSTER_UP_MUL)
#define CLUSTER_SHIFT (6u + CLUSTER_UP_SHIFT)

static_assert(CLUSTER_SIZE == SECTOR_SIZE << CLUSTER_SHIFT, "");

#define CLUSTER_COUNT (VOLUME_SIZE / CLUSTER_SIZE)

static_assert(CLUSTER_COUNT <= 65526, "FAT16 limit");

#ifdef NO_PARTITION_TABLE
#define VOLUME_SECTOR_COUNT SECTOR_COUNT
#else
#define VOLUME_SECTOR_COUNT (SECTOR_COUNT-1)
#endif

#define FAT_COUNT 2u
#define MAX_ROOT_DIRECTORY_ENTRIES 512
#define ROOT_DIRECTORY_SECTORS (MAX_ROOT_DIRECTORY_ENTRIES * 32u / SECTOR_SIZE)

#define lsb_hword(x) (((uint)(x)) & 0xffu), ((((uint)(x))>>8u)&0xffu)
#define lsb_word(x) (((uint)(x)) & 0xffu), ((((uint)(x))>>8u)&0xffu),  ((((uint)(x))>>16u)&0xffu),  ((((uint)(x))>>24u)&0xffu)

#define SECTORS_PER_FAT (2 * (CLUSTER_COUNT + SECTOR_SIZE - 1) / SECTOR_SIZE)
static_assert(SECTORS_PER_FAT < 65536, "");

static_assert(VOLUME_SIZE >= 16 * 1024 * 1024, "volume too small for fat16");

// we are a hard drive - SCSI inquiry defines removability
#define IS_REMOVABLE_MEDIA false
#define MEDIA_TYPE (IS_REMOVABLE_MEDIA ? 0xf0u : 0xf8u)

enum partition_type {
    PT_FAT12 = 1,
    PT_FAT16 = 4,
    PT_FAT16_LBA = 0xe,
};

static const uint8_t boot_sector[] = {
        // 00 here should mean not bootable (according to spec) -- still windows unhappy without it
        0xeb, 0x3c, 0x90,
        // 03 id
        'M', 'S', 'W', 'I', 'N', '4', '.', '1',
//        'U', 'F', '2', ' ', 'U', 'F', '2', ' ',
        // 0b bytes per sector
        lsb_hword(512),
        // 0d sectors per cluster
        (CLUSTER_SIZE / SECTOR_SIZE),
        // 0e reserved sectors
        lsb_hword(1),
        // 10 fat count
        FAT_COUNT,
        // 11 max number root entries
        lsb_hword(MAX_ROOT_DIRECTORY_ENTRIES),
        // 13 number of sectors, if < 32768
#if VOLUME_SECTOR_COUNT < 65536
        lsb_hword(VOLUME_SECTOR_COUNT),
#else
        lsb_hword(0),
#endif
        // 15 media descriptor
        MEDIA_TYPE,
        // 16 sectors per FAT
        lsb_hword(SECTORS_PER_FAT),
        // 18 sectors per track (non LBA)
        lsb_hword(1),
        // 1a heads (non LBA)
        lsb_hword(1),
        // 1c hidden sectors 1 for MBR
        lsb_word(SECTOR_COUNT - VOLUME_SECTOR_COUNT),
// 20 sectors if >32K
#if VOLUME_SECTOR_COUNT >= 65536
        lsb_word(VOLUME_SECTOR_COUNT),
#else
        lsb_word(0),
#endif
        // 24 drive number
        0,
        // 25 reserved (seems to be chkdsk flag for clean unmount - linux writes 1)
        0,
        // 26 extended boot sig
        0x29,
        // 27 serial number
        0, 0, 0, 0,
        // 2b label
        'N', '6', '4', 'x', 'C', 'a', 'r', 't', 'D', 'M', 'P',
        'F', 'A', 'T', '1', '6', ' ', ' ', ' ',
        0xeb, 0xfe // while(1);
};
static_assert(sizeof(boot_sector) == 0x40, "");

#define BOOT_OFFSET_SERIAL_NUMBER 0x27
#define BOOT_OFFSET_LABEL 0x2b

#define ATTR_READONLY       0x01u
#define ATTR_HIDDEN         0x02u
#define ATTR_SYSTEM         0x04u
#define ATTR_VOLUME_LABEL   0x08u
#define ATTR_DIR            0x10u
#define ATTR_ARCHIVE        0x20u

#define EEPROM_SIZE (32 * 1024)
#define EEPROM_CLUSTER_START 0
#define FLASHRAM_SIZE (128 * 1024)
#define SRAM_SIZE (32 * 1024)
#define FLASHRAM_CLUSTER_START (EEPROM_CLUSTER_START + (EEPROM_SIZE / CLUSTER_SIZE))
#define N64ROM_SIZE (64 * 1024 * 1024)
#define N64ROM_CLUSTER_START (FLASHRAM_CLUSTER_START + (FLASHRAM_SIZE / CLUSTER_SIZE))
#define Z64ROM_CLUSTER_START (N64ROM_CLUSTER_START + (N64ROM_SIZE / CLUSTER_SIZE))
#define FLASHRAMFLIP_CLUSTER_START (Z64ROM_CLUSTER_START + (N64ROM_SIZE / CLUSTER_SIZE))
#define EEPROMFLIP_CLUSTER_START (FLASHRAMFLIP_CLUSTER_START + (FLASHRAM_SIZE / CLUSTER_SIZE))
#define CARTTEST_CLUSTER_START (EEPROMFLIP_CLUSTER_START + (EEPROM_SIZE / CLUSTER_SIZE))

#define MBR_OFFSET_SERIAL_NUMBER 0x1b8

#ifndef N64XCART_VERSION
#define N64XCART_VERSION "unknown"
#endif

struct dir_entry {
    uint8_t name[11];
    uint8_t attr;
    uint8_t reserved;
    uint8_t creation_time_frac;
    uint16_t creation_time;
    uint16_t creation_date;
    uint16_t last_access_date;
    uint16_t cluster_hi;
    uint16_t last_modified_time;
    uint16_t last_modified_date;
    uint16_t cluster_lo;
    uint32_t size;
};

typedef struct _LongFileName
{
   uint8_t sequenceNo;            // Sequence number, 0xe5 for
                                  // deleted entry
   uint8_t fileName_Part1[10];    // file name part
   uint8_t fileattribute;         // File attibute
   uint8_t reserved_1;
   uint8_t checksum;              // Checksum
   uint8_t fileName_Part2[12];    // WORD reserved_2;
   uint8_t reserved_2[2];
   uint8_t fileName_Part3[4];
} LFN;

static_assert(sizeof(struct dir_entry) == 32, "");

// Invoked when received SCSI_CMD_INQUIRY
// Application fill vendor id, product id and revision with string up to 8, 16, 4 characters respectively
void tud_msc_inquiry_cb(uint8_t lun, uint8_t vendor_id[8], uint8_t product_id[16], uint8_t product_rev[4])
{
  (void) lun;

  const char vid[] = "N64xCart";
  const char pid[] = "N64xCart Dumper";
  const char rev[] = "1.1";

  memcpy(vendor_id  , vid, strlen(vid));
  memcpy(product_id , pid, strlen(pid));
  memcpy(product_rev, rev, strlen(rev));
}

// Invoked for REQUEST SENSE, with the sense set by TinyUSB in buffer.
// After a failed READ10 or WRITE10, the sense from rw_fail() replaces the
// medium not present that TinyUSB sets.
int32_t tud_msc_request_sense_cb(uint8_t lun, void* buffer, uint16_t bufsize)
{
  (void) lun;
  scsi_sense_fixed_resp_t *sense = (scsi_sense_fixed_resp_t *) buffer;
  if (rw_sense.valid && (bufsize >= sizeof(*sense))) {
    sense->sense_key = rw_sense.key;
    sense->add_sense_code = rw_sense.asc;
    sense->add_sense_qualifier = 0;
  }

  rw_sense.valid = false;
  return (int32_t) sizeof(*sense);
}

// Invoked when received Test Unit Ready command.
// return true allowing host to read/write this LUN e.g SD card inserted
bool tud_msc_test_unit_ready_cb(uint8_t lun)
{
  (void) lun;
  rw_sense.valid = false;

  // RAM disk is ready until ejected
  if (ejected) {
    // Additional Sense 3A-00 is NOT_FOUND
    tud_msc_set_sense(lun, SCSI_SENSE_NOT_READY, 0x3a, 0x00);
    return false;
  }

  return true;
}

// Invoked when received SCSI_CMD_READ_CAPACITY_10 and SCSI_CMD_READ_FORMAT_CAPACITY to determine the disk size
// Application update block count and block size
void tud_msc_capacity_cb(uint8_t lun, uint32_t* block_count, uint16_t* block_size)
{
  (void) lun;
  rw_sense.valid = false;

  // After an eject, a size of 0 makes TinyUSB fail the command with medium
  // not present, the same as TEST UNIT READY.
  if (ejected) {
    *block_count = 0;
    *block_size  = 0;
    return;
  }

  *block_count = DISK_BLOCK_NUM;
  *block_size  = DISK_BLOCK_SIZE;
}

void virtualdisk_mounted(void)
{
  // The volume can stay mounted on the host across a bus reset, with the
  // directory and FAT cached, so the tracking of earlier writes is reset
  // only after an eject.
  if (ejected) {
    save_tracking_reset();
  }

  ejected = false;
}

// Invoked when received Start Stop Unit command
// - Start = 0 : stopped power mode, if load_eject = 1 : unload disk storage
// - Start = 1 : active mode, if load_eject = 1 : load disk storage
bool tud_msc_start_stop_cb(uint8_t lun, uint8_t power_condition, bool start, bool load_eject)
{
  (void) lun;
  (void) power_condition;
  rw_sense.valid = false;

  if ( load_eject )
  {
    if (start)
    {
      // load disk storage. After an eject, the host reads the generated
      // directory and FAT again, so the tracking of earlier writes is
      // reset. A failed FlashRAM write-back and a failed SRAM restore are
      // kept. A load without an eject before it keeps the tracking.
      if (ejected) {
        save_tracking_reset();
      }

      ejected = false;
    }else
    {
      // unload disk storage, once any cached FlashRAM data is on the
      // cart. After a failed write-back the eject fails, the medium
      // stays present, and the next eject or SYNCHRONIZE CACHE writes the
      // cached sector back again. The host may already have unmounted
      // the volume before the eject command.
      if (!FlashRamFlush()) {
        tud_msc_set_sense(lun, SCSI_SENSE_MEDIUM_ERROR, 0x0C, 0x00);
        return false;
      }

      ejected = true;
    }
  } else if (!start) {
    // A stop without an eject, such as before the host powers the drive
    // down, also completes only once any cached FlashRAM data is on the
    // cart.
    if (!FlashRamFlush()) {
      tud_msc_set_sense(lun, SCSI_SENSE_MEDIUM_ERROR, 0x0C, 0x00);
      return false;
    }
  }

  return true;
}

unsigned char ChkSum (const unsigned char *pFcbName)
{
  short FcbNameLen;
  unsigned char Sum;

  Sum = 0;//*pFcbName;
  for (FcbNameLen = 11; FcbNameLen != 0; FcbNameLen--)
    {   
      // NOTE: The operation is an unsigned char rotate right
      unsigned char sign = (unsigned char)((Sum & 0x01) ? 0x80 : 0x00);
      unsigned char value = *pFcbName;
      Sum = (sign) | (Sum >> 0x01);
      Sum += value;
      pFcbName += 1;
    }   
  return (Sum);
}

// Fills a long file name entry for the ASCII name longname (at most 13
// characters) followed by the short entry for the 8.3 name fn. Per the FAT
// specification, the long name ends with a 0x0000 character, and the
// unused characters after it are 0xFFFF.
void init_dir_entry(struct dir_entry *entry, const char *fn, const char *longname, uint32_t cluster, uint len, uint8_t attribute) {
    size_t longname_len = strlen(longname);
    assert(longname_len <= 13);

    uint8_t chars[26];
    for (size_t i = 0; i < 13; i += 1) {
        uint16_t c = 0xFFFF;
        if (i < longname_len) {
            c = (uint8_t)longname[i];
        } else if (i == longname_len) {
            c = 0x0000;
        }

        chars[i * 2] = (uint8_t)(c & 0xFF);
        chars[i * 2 + 1] = (uint8_t)(c >> 8);
    }

    LFN *lfnentry = (LFN*)entry;
    memset(lfnentry, 0, sizeof(LFN));
    lfnentry->sequenceNo = 0x41;
    lfnentry->fileattribute = 0x0f;
    lfnentry->checksum = ChkSum((const unsigned char*)fn);
    memcpy(lfnentry->fileName_Part1, chars, sizeof(lfnentry->fileName_Part1));
    memcpy(lfnentry->fileName_Part2, chars + sizeof(lfnentry->fileName_Part1), sizeof(lfnentry->fileName_Part2));
    memcpy(lfnentry->fileName_Part3, chars + sizeof(lfnentry->fileName_Part1) + sizeof(lfnentry->fileName_Part2), sizeof(lfnentry->fileName_Part3));
    entry++;
    entry->creation_time_frac = RASPBERRY_PI_TIME_FRAC;
    entry->creation_time = RASPBERRY_PI_TIME;
    entry->creation_date = RASPBERRY_PI_DATE;
    entry->last_modified_time = RASPBERRY_PI_TIME;
    entry->last_modified_date = RASPBERRY_PI_DATE;
    memcpy(entry->name, fn, 11);
    entry->attr = attribute;
    entry->cluster_hi = (uint16_t)(cluster >> 16);
    entry->cluster_lo = (uint16_t)(cluster & 0xFFFF);
    entry->size = len;
}

static struct {
    uint32_t serial_number32;
    bool serial_number_valid;
} boot_device_state;

uint32_t msc_get_serial_number32() {
    if (!boot_device_state.serial_number_valid) {
        boot_device_state.serial_number32 = time_us_32();
        boot_device_state.serial_number_valid = true;
    }
    return boot_device_state.serial_number32;
}

// The EEPROM files occupy a whole 32 KB cluster, but the EEPROM holds only
// gEepromSize bytes (512 or 2048, a whole number of sectors). Each sector
// past that size reads as zeros, and writes to it are dropped, so that
// the 8-bit EEPROM block number never wraps onto real save data. This also
// allows a 2048-byte emulator save to be copied onto a 4 Kbit cart.
// Both return false if an EEPROM command times out.
static bool eeprom_read_sector(uint32_t cluster_offset, uint8_t *buf)
{
    uint32_t address = cluster_offset * SECTOR_SIZE;
    if (address >= gEepromSize) {
        memset(buf, 0, SECTOR_SIZE);
        return true;
    }

    return ReadEepromData(address / 8, buf);
}

static bool eeprom_write_sector(uint32_t cluster_offset, uint8_t *buf)
{
    uint32_t address = cluster_offset * SECTOR_SIZE;
    if (address >= gEepromSize) {
        return true;
    }

    return WriteEepromData(address / 8, buf);
}

// Size of the SRAM or FlashRAM save files. The save RAM regions of the
// volume are FLASHRAM_SIZE bytes long, and an SRAM save uses only the first
// 32 KB. Dezaemon 3D has 96 KB of banked SRAM, of which only the first
// 32 KB is listed.
static uint32_t save_ram_size(void)
{
    if (gFramPresent != false) {
        return FLASHRAM_SIZE;
    }

    if (gSRAMPresent != false) {
        return SRAM_SIZE;
    }

    return 0;
}

// Number of data clusters in the volume. FAT entries 2 to
// DATA_CLUSTER_COUNT + 1 describe them.
#define DATA_CLUSTER_COUNT ((VOLUME_SECTOR_COUNT - 1u - (SECTORS_PER_FAT * FAT_COUNT) - ROOT_DIRECTORY_SECTORS) >> CLUSTER_SHIFT)

#define FAT_BAD_CLUSTER 0xFFF7u
#define FAT_END_OF_CHAIN 0xFFFFu

// Returns FAT entry n. Each file is one chain of consecutive clusters at
// the start of a fixed region, as long as the file. Every other cluster,
// including the rest of each ROM region and the regions of save files that
// are not listed for this cart, is marked bad, so the volume has no free
// space.
// Writes that would go to free space, such as a new file or a temporary
// copy, then fail with a full disk on the host instead of being dropped.
static uint16_t fat_entry(uint32_t n)
{
    if (n == 0) {
        return 0xff00u | MEDIA_TYPE;
    }

    if (n == 1) {
        return FAT_END_OF_CHAIN;
    }

    if (n >= DATA_CLUSTER_COUNT + 2u) {
        return 0;
    }

    uint32_t eeprom_clusters = (gEepromSize != 0) ? 1u : 0u;
    uint32_t save_ram_clusters = save_ram_size() / CLUSTER_SIZE;
    uint32_t rom_clusters = gRomSize / CLUSTER_SIZE;
    const struct {
        uint32_t start;
        uint32_t region;
        uint32_t count;
    } files[] = {
        { EEPROM_CLUSTER_START,       EEPROM_SIZE / CLUSTER_SIZE,   eeprom_clusters },
        { FLASHRAM_CLUSTER_START,     FLASHRAM_SIZE / CLUSTER_SIZE, save_ram_clusters },
        { N64ROM_CLUSTER_START,       N64ROM_SIZE / CLUSTER_SIZE,   rom_clusters },
        { Z64ROM_CLUSTER_START,       N64ROM_SIZE / CLUSTER_SIZE,   rom_clusters },
        { FLASHRAMFLIP_CLUSTER_START, FLASHRAM_SIZE / CLUSTER_SIZE, save_ram_clusters },
        { EEPROMFLIP_CLUSTER_START,   EEPROM_SIZE / CLUSTER_SIZE,   eeprom_clusters },
        { CARTTEST_CLUSTER_START,     1,                            1 },
    };

    uint32_t cluster = n - 2u;
    for (uint32_t i = 0; i < (sizeof(files) / sizeof(files[0])); i += 1) {
        if ((cluster >= files[i].start) && (cluster < files[i].start + files[i].region)) {
            if (cluster >= files[i].start + files[i].count) {
                return FAT_BAD_CLUSTER;
            }

            if (cluster == files[i].start + files[i].count - 1u) {
                return FAT_END_OF_CHAIN;
            }

            return (uint16_t)(n + 1u);
        }
    }

    return FAT_BAD_CLUSTER;
}

// Save files, the only writable data on the volume.
enum save_file {
    SAVE_EEP,
    SAVE_FLA,
    SAVE_FLA_FLIP,
    SAVE_EEP_FLIP,
    SAVE_COUNT,
};

// 8.3 names of each save file, for a FlashRAM (index 0) or any other cart
// (index 1). The flipped save RAM file has a different extension for
// FlashRAM and SRAM.
static const char save_names[SAVE_COUNT][2][12] = {
    [SAVE_EEP]      = { "ROM     EEP", "ROM     EEP" },
    [SAVE_FLA]      = { "ROM     FLA", "ROM     FLA" },
    [SAVE_FLA_FLIP] = { "ROMF    FLA", "ROMF    RAM" },
    [SAVE_EEP_FLIP] = { "ROMF    EEP", "ROMF    EEP" },
};

// Long names of each save file, indexed as save_names.
static const char *const save_long_names[SAVE_COUNT][2] = {
    [SAVE_EEP]      = { "ROM.eep", "ROM.eep" },
    [SAVE_FLA]      = { "ROM.fla", "ROM.fla" },
    [SAVE_FLA_FLIP] = { "ROMF.flash", "ROMF.ram" },
    [SAVE_EEP_FLIP] = { "ROMF.eeprom", "ROMF.eeprom" },
};

// Index into save_names and save_long_names for this cart.
static uint32_t save_name_index(void)
{
    return (gFramPresent != 0) ? 0 : 1;
}

// Attributes of the directory entry of save file f. The SRAM save is
// read-only if the FlashRAM probe changed its first bytes and the restore
// failed.
static uint8_t save_attr(enum save_file f)
{
    if (gSRAMRestoreFailed && ((f == SAVE_FLA) || (f == SAVE_FLA_FLIP))) {
        return ATTR_READONLY;
    }

    return 0;
}

// Offsets of the 13 characters in a long name entry.
static const uint8_t lfn_char_offsets[13] = { 1, 3, 5, 7, 9, 14, 16, 18, 20, 22, 24, 28, 30 };

// First and last entry of each root directory sector, as last written by
// the host. The long name of an entry at the start of a sector begins at
// the end of the previous sector. Entries 0 and 15 of the generated sector
// 0 are the volume label and a free entry, so the zero initial values
// match the generated directory.
static uint8_t root_first_entry[ROOT_DIRECTORY_SECTORS][sizeof(struct dir_entry)];
static uint8_t root_last_entry[ROOT_DIRECTORY_SECTORS][sizeof(struct dir_entry)];

enum long_name {
    LONG_NAME_NONE,
    LONG_NAME_MATCH,
    LONG_NAME_OTHER,
};

// Compares the long name of short entry e of data with name, apart from
// case. The long name entries come just before the short entry, last part
// first, each with the checksum of the short name. For entry 0, prev is
// the last entry of the previous sector, or NULL in the first sector, and
// only a long name of one entry, in prev, is checked; a longer one counts
// as another name.
static enum long_name dir_long_name(const uint8_t *data, uint32_t e, const uint8_t *prev, const char *name)
{
    uint8_t checksum = ChkSum(data + (e * sizeof(struct dir_entry)));
    if (e != 0) {
        prev = data + ((e - 1u) * sizeof(struct dir_entry));
    } else if (prev == NULL) {
        return LONG_NAME_NONE;
    }

    if ((prev[11] != 0x0F) || (prev[0] == 0xE5) || (prev[13] != checksum)) {
        return LONG_NAME_NONE;
    }

    if (e == 0) {
        // Check the entry from the previous sector on its own.
        data = prev;
        e = 1;
    }

    size_t len = 0;
    size_t name_len = strlen(name);
    for (uint32_t sequence = 1; sequence <= e; sequence += 1) {
        const uint8_t *lfn = data + ((e - sequence) * sizeof(struct dir_entry));
        if ((lfn[11] != 0x0F) || (lfn[0] == 0xE5) || (lfn[13] != checksum) ||
            ((lfn[0] & 0x1Fu) != sequence)) {
            return LONG_NAME_OTHER;
        }

        for (uint32_t c = 0; c < 13; c += 1) {
            uint16_t ch = (uint16_t)(lfn[lfn_char_offsets[c]] | (lfn[lfn_char_offsets[c] + 1u] << 8));
            if ((ch == 0x0000) || (ch == 0xFFFF)) {
                break;
            }

            if ((len >= name_len) || (ch > 0x7F) ||
                (toupper(ch) != toupper((unsigned char)name[len]))) {
                return LONG_NAME_OTHER;
            }

            len += 1;
        }

        if ((lfn[0] & 0x40u) != 0) {
            return (len == name_len) ? LONG_NAME_MATCH : LONG_NAME_OTHER;
        }
    }

    return LONG_NAME_OTHER;
}

// FAT cluster number of the first cluster of save file f.
static uint32_t save_first_cluster(enum save_file f)
{
    static const uint32_t starts[SAVE_COUNT] = {
        [SAVE_EEP]      = EEPROM_CLUSTER_START,
        [SAVE_FLA]      = FLASHRAM_CLUSTER_START,
        [SAVE_FLA_FLIP] = FLASHRAMFLIP_CLUSTER_START,
        [SAVE_EEP_FLIP] = EEPROMFLIP_CLUSTER_START,
    };

    return starts[f] + 2u;
}

// Number of clusters listed for save file f.
static uint32_t save_cluster_count(enum save_file f)
{
    if ((f == SAVE_EEP) || (f == SAVE_EEP_FLIP)) {
        return (gEepromSize != 0) ? 1u : 0u;
    }

    return save_ram_size() / CLUSTER_SIZE;
}

static bool save_has_cluster(enum save_file f, uint32_t cluster)
{
    uint32_t first = save_first_cluster(f);
    return (cluster >= first) && (cluster < first + save_cluster_count(f));
}

// File data is placed by the host from cached copies of the root
// directory and the FAT. Writes to those are dropped, but the sectors are
// examined to check that a write to the clusters of a save file comes
// from that file.
//
// When the host deletes or renames a save file, the clusters of that file
// become the only free space on the volume, and the next file the host
// creates, such as a macOS ._ file, lands on the save memory. A write to
// save file f therefore fails unless all of these hold, in the root
// directory and FAT sectors as last written by the host:
//
// - A file entry with the short name of f, and either the long name of f
//   or only the short name, starts at the first cluster of f, or at
//   cluster 0. A file truncated by cp has start cluster 0 until the new
//   data is written.
// - Every other entry starts outside the clusters of f.
// - The only FAT entries that link to a cluster of f are the links
//   between consecutive clusters of f.
// - The root directory lists only files. The generated volume does not
//   have any folders, so a folder is one the host created on the clusters
//   of a deleted save file. The entries of the files in it are written to
//   that folder, outside the root directory, and are never examined.
//
// Bit n of save_named[f] is set while root directory sector n holds an
// entry of the first kind, bit n of save_foreign_dir[f] while root
// directory sector n holds an entry of the second kind, bit n of
// save_foreign_fat[f][c] while sector n of FAT copy c holds an entry of
// the third kind, and bit n of save_folders while root directory sector n
// holds a folder. Each FAT copy has its own bits, so that a sector of one
// copy written without the link does not clear a link in the other. The
// generated directory lists every save file in sector 0.
//
// The long name of the first entry of a sector can start in the previous
// sector, so the first entry of each sector has its own bits in
// save_named_first[f] and save_foreign_first[f]. They are set again from
// root_first_entry whenever the previous sector is written.
//
// A save file replaced under the same name stays writable. This
// protection depends on the host writing the directory and FAT changes
// before the data of a new file.
static uint32_t save_named[SAVE_COUNT] = { 1u, 1u, 1u, 1u };
static uint32_t save_named_first[SAVE_COUNT];
static uint32_t save_foreign_dir[SAVE_COUNT];
static uint32_t save_foreign_first[SAVE_COUNT];
static uint64_t save_foreign_fat[SAVE_COUNT][FAT_COUNT];
static uint32_t save_folders;

static_assert(ROOT_DIRECTORY_SECTORS <= 32, "");
static_assert(SECTORS_PER_FAT <= 64, "");

// Sets the tracking to match the generated volume, which lists every save
// file in sector 0 of the root directory.
static void save_tracking_reset(void)
{
    for (uint32_t f = 0; f < SAVE_COUNT; f += 1) {
        save_named[f] = 1u;
        save_named_first[f] = 0;
        save_foreign_dir[f] = 0;
        save_foreign_first[f] = 0;
        for (uint32_t c = 0; c < FAT_COUNT; c += 1) {
            save_foreign_fat[f][c] = 0;
        }
    }

    save_folders = 0;
    memset(root_first_entry, 0, sizeof(root_first_entry));
    memset(root_last_entry, 0, sizeof(root_last_entry));
}

// Start cluster of a directory entry, from bytes 20-21 (high half) and
// 26-27 (low half).
static uint32_t dir_entry_start(const uint8_t *entry)
{
    return (uint32_t)entry[26] | ((uint32_t)entry[27] << 8) |
           ((uint32_t)entry[20] << 16) | ((uint32_t)entry[21] << 24);
}

// Returns true for free and deleted entries, the volume label and long
// name entries (attribute 0x0F, which includes the label bit). The name is
// in bytes 0-10 and the attributes in byte 11.
static bool dir_entry_skipped(const uint8_t *entry)
{
    return (entry[0] == 0x00) || (entry[0] == 0xE5) || ((entry[11] & ATTR_VOLUME_LABEL) != 0);
}

// Sets bit `sector` of named[f] or foreign[f] for each save file f that
// entry e of data names or overlaps. prev is the last entry of the
// previous sector, or NULL in the first sector.
static void save_dir_entry_check(uint32_t sector, const uint8_t *data, uint32_t e, const uint8_t *prev,
                                 uint32_t *named_bits, uint32_t *foreign_bits)
{
    const uint8_t *entry = data + (e * sizeof(struct dir_entry));
    if (dir_entry_skipped(entry)) {
        return;
    }

    uint32_t start = dir_entry_start(entry);
    bool folder = (entry[11] & ATTR_DIR) != 0;
    for (uint32_t f = 0; f < SAVE_COUNT; f += 1) {
        // Only the name listed for this cart counts. ROMF.RAM renamed
        // to ROMF.FLA then fails the check, and so does a long name
        // changed while the short name stays. With a matching long name,
        // any short name counts: a host that creates ROMF.eeprom or
        // ROMF.flash again gives it a short name such as ROMF~1.EEP.
        enum long_name long_name = dir_long_name(data, e, prev, save_long_names[f][save_name_index()]);
        bool named = (long_name == LONG_NAME_MATCH) ||
                     ((long_name == LONG_NAME_NONE) &&
                      (memcmp(entry, save_names[f][save_name_index()], 11) == 0));
        if (named && !folder && ((start == save_first_cluster(f)) || (start == 0))) {
            named_bits[f] |= 1u << sector;
        } else if (!named && save_has_cluster(f, start)) {
            foreign_bits[f] |= 1u << sector;
        }
    }
}

// Checks the first entry of a root directory sector again, against the
// last entry of the previous sector.
static void save_dir_first_entry_check(uint32_t sector)
{
    for (uint32_t f = 0; f < SAVE_COUNT; f += 1) {
        save_named_first[f] &= ~(1u << sector);
        save_foreign_first[f] &= ~(1u << sector);
    }

    const uint8_t *prev = (sector != 0) ? root_last_entry[sector - 1u] : NULL;
    save_dir_entry_check(sector, root_first_entry[sector], 0, prev, save_named_first, save_foreign_first);
}

static void save_dir_sector_written(uint32_t sector, const uint8_t *data)
{
    memcpy(root_first_entry[sector], data, sizeof(struct dir_entry));
    memcpy(root_last_entry[sector], data + SECTOR_SIZE - sizeof(struct dir_entry), sizeof(struct dir_entry));

    save_folders &= ~(1u << sector);
    for (uint32_t f = 0; f < SAVE_COUNT; f += 1) {
        save_named[f] &= ~(1u << sector);
        save_foreign_dir[f] &= ~(1u << sector);
    }

    for (uint32_t e = 0; e < (SECTOR_SIZE / sizeof(struct dir_entry)); e += 1) {
        const uint8_t *entry = data + (e * sizeof(struct dir_entry));
        if (!dir_entry_skipped(entry) && ((entry[11] & ATTR_DIR) != 0)) {
            save_folders |= 1u << sector;
        }

        if (e != 0) {
            save_dir_entry_check(sector, data, e, NULL, save_named, save_foreign_dir);
        }
    }

    save_dir_first_entry_check(sector);
    if ((sector + 1u) < ROOT_DIRECTORY_SECTORS) {
        save_dir_first_entry_check(sector + 1u);
    }
}

static void save_fat_sector_written(uint32_t copy, uint32_t sector, const uint8_t *data)
{
    for (uint32_t f = 0; f < SAVE_COUNT; f += 1) {
        save_foreign_fat[f][copy] &= ~(1ull << sector);
        for (uint32_t x = 0; x < (SECTOR_SIZE / 2u); x += 1) {
            uint32_t n = (sector * (SECTOR_SIZE / 2u)) + x;
            uint32_t next = (uint32_t)data[x * 2] | ((uint32_t)data[x * 2 + 1] << 8);

            // The only link to a cluster of f is from the cluster before
            // it in f.
            if (save_has_cluster(f, next) && !(save_has_cluster(f, n) && (next == n + 1u))) {
                save_foreign_fat[f][copy] |= 1ull << sector;
                break;
            }
        }
    }
}

static bool save_writable(enum save_file f)
{
    for (uint32_t c = 0; c < FAT_COUNT; c += 1) {
        if (save_foreign_fat[f][c] != 0) {
            return false;
        }
    }

    return (save_attr(f) & ATTR_READONLY) == 0 &&
           ((save_named[f] | save_named_first[f]) != 0) &&
           ((save_foreign_dir[f] | save_foreign_first[f]) == 0) && (save_folders == 0);
}

#define min(x, y) (x < y ? x : y)
static volatile uint32_t lock = 0;
int32_t tud_msc_read10_cb(uint8_t lun, uint32_t lba, uint32_t offset, void* buf, uint32_t buf_size)
{
    (void)lun;

    rw_sense.valid = false;

    // With CFG_TUD_MSC_EP_BUFSIZE equal to the sector size, each call fills
    // one whole sector of the volume.
    if (lba >= DISK_BLOCK_NUM) {
        return rw_fail(SCSI_SENSE_ILLEGAL_REQUEST, ASC_LBA_OUT_OF_RANGE);
    }

    if ((offset != 0) || (buf_size != SECTOR_SIZE)) {
        return rw_fail(SCSI_SENSE_ILLEGAL_REQUEST, ASC_INVALID_FIELD);
    }

    // After an eject, the drive reports that the medium is not present.
    if (ejected) {
        return rw_fail(SCSI_SENSE_NOT_READY, ASC_MEDIUM_NOT_PRESENT);
    }

    if (!lba) {
        memset(buf, 0, buf_size);
        uint8_t *ptable = buf + SECTOR_SIZE - 2 - 64;
        static_assert(!((SECTOR_COUNT - 1u) >> 24), "");
        static const uint8_t _ptable_data4[] = {
                PT_FAT16_LBA, 0, 0, 0,
                lsb_word(1), // sector 1
                // sector count, but we know the MS byte is zero
                (SECTOR_COUNT - 1u) & 0xffu,
                ((SECTOR_COUNT - 1u) >> 8u) & 0xffu,
                ((SECTOR_COUNT - 1u) >> 16u) & 0xffu,
        };
        memcpy(ptable + 4, _ptable_data4, sizeof(_ptable_data4));
        ptable[64] = 0x55;
        ptable[65] = 0xaa;

        uint32_t sn = msc_get_serial_number32();
        memcpy(buf + MBR_OFFSET_SERIAL_NUMBER, &sn, 4);
        lock = 0;
        return (int32_t)512;
    }
    lba--;

    if (!lba) {
        memset(buf, 0, buf_size);
        uint32_t sn = msc_get_serial_number32();
        memcpy(buf, boot_sector, sizeof(boot_sector));
        memcpy(buf + BOOT_OFFSET_SERIAL_NUMBER, &sn, 4);

        static_assert(!((SECTOR_COUNT - 1u) >> 24), "");
        uint8_t *ptable = buf + SECTOR_SIZE - 2 - 64;
        static const uint8_t _ptable_data4[] = {
                PT_FAT16_LBA, 0, 0, 0,
                lsb_word(1), // sector 1
                // sector count, but we know the MS byte is zero
                (SECTOR_COUNT - 1u) & 0xffu,
                ((SECTOR_COUNT - 1u) >> 8u) & 0xffu,
                ((SECTOR_COUNT - 1u) >> 16u) & 0xffu,
        };
        memcpy(ptable + 4, _ptable_data4, sizeof(_ptable_data4));

        ptable[64] = 0x55;
        ptable[65] = 0xaa;

        memcpy(buf + MBR_OFFSET_SERIAL_NUMBER, &sn, 4);
    } else {
        lba--;
        if (lba < SECTORS_PER_FAT * FAT_COUNT) {
            // mirror
            while (lba >= SECTORS_PER_FAT) lba -= SECTORS_PER_FAT;
            uint16_t *p = (uint16_t *) buf;
            for (uint32_t x = 0; x < (SECTOR_SIZE / 2u); x += 1) {
                p[x] = fat_entry((lba * (SECTOR_SIZE / 2u)) + x);
            }
        } else {
            lba -= SECTORS_PER_FAT * FAT_COUNT;
            if (lba < ROOT_DIRECTORY_SECTORS) {
                // we don't support that many directory entries actually
                if (!lba) {
                    memset(buf, 0, buf_size);
                    // root directory -- Do not use lower case letters, windows will show the file but it won't be able to "find" the data for the file.
                    struct dir_entry *entries = (struct dir_entry *) buf;
                    memcpy(entries[0].name, (boot_sector + BOOT_OFFSET_LABEL), 11);
                    entries[0].attr = ATTR_VOLUME_LABEL | ATTR_ARCHIVE;
                    uint32_t cluster_offset = 2;
                    uint32_t size = 2 * 1024;
                    assert(cluster_offset == (EEPROM_CLUSTER_START + 2));
                    if (gEepromSize != 0) {
                      init_dir_entry(++entries, save_names[SAVE_EEP][save_name_index()], save_long_names[SAVE_EEP][save_name_index()], cluster_offset, gEepromSize, save_attr(SAVE_EEP));
                      entries++;
                    }

                    cluster_offset += (size / CLUSTER_SIZE) + 1;
                    assert(cluster_offset == (FLASHRAM_CLUSTER_START + 2));
                    size = 128 * 1024;
                    if ((gSRAMPresent != false) || (gFramPresent != false)) {
                      init_dir_entry(++entries, save_names[SAVE_FLA][save_name_index()], save_long_names[SAVE_FLA][save_name_index()], cluster_offset, save_ram_size(), save_attr(SAVE_FLA)); // DaisyDrive64 doesn't differentiate between SRAM and FRAM for filenames.
                      entries++;
                    }

                    cluster_offset += size / CLUSTER_SIZE;
                    size = (64 * 1024 * 1024);
                    assert(cluster_offset == (N64ROM_CLUSTER_START + 2));
                    init_dir_entry(++entries, "ROM     V64", "ROM.v64", cluster_offset, gRomSize, ATTR_READONLY);
                    entries++;

                    cluster_offset += size / CLUSTER_SIZE;
                    size = (64 * 1024 * 1024);
                    assert(cluster_offset == (Z64ROM_CLUSTER_START + 2));
                    init_dir_entry(++entries, "ROMF    Z64", "ROMF.z64", cluster_offset, gRomSize, ATTR_READONLY); // Same as N64 just byteflipped.
                    entries++;

                    cluster_offset += size / CLUSTER_SIZE;
                    size = 128 * 1024;
                    assert(cluster_offset == (FLASHRAMFLIP_CLUSTER_START + 2));
                    if ((gSRAMPresent != false) || (gFramPresent != false)) {
                      // Same as N64 just byteflipped, .flash or .ram for ares.
                      init_dir_entry(++entries, save_names[SAVE_FLA_FLIP][save_name_index()], save_long_names[SAVE_FLA_FLIP][save_name_index()], cluster_offset, save_ram_size(), save_attr(SAVE_FLA_FLIP));
                      entries++;
                    }

                    cluster_offset += size / CLUSTER_SIZE;
                    size = 2 * 1024;
                    assert(cluster_offset == (EEPROMFLIP_CLUSTER_START + 2));
                    if (gEepromSize != 0) {
                      init_dir_entry(++entries, save_names[SAVE_EEP_FLIP][save_name_index()], save_long_names[SAVE_EEP_FLIP][save_name_index()], cluster_offset, gEepromSize, save_attr(SAVE_EEP_FLIP));
                      entries++;
                    }

                    cluster_offset += (size / CLUSTER_SIZE) + 1;
                    size = SECTOR_SIZE;
                    assert(cluster_offset == (CARTTEST_CLUSTER_START + 2));
                    init_dir_entry(++entries, "CARTTESTTXT", "CartTest.txt", cluster_offset, size, ATTR_READONLY);
                    entries++;
                } else {
                  memset(buf, 0, buf_size);
                }
            } else {
                lba -= ROOT_DIRECTORY_SECTORS;
                uint cluster = lba >> CLUSTER_SHIFT;
                uint cluster_offset = lba - (cluster << CLUSTER_SHIFT);
                {
                  // Lookup cluster by entry
                  if (cluster == CARTTEST_CLUSTER_START) {
                    memset(buf, 0, SECTOR_SIZE);
                      if (cluster_offset == 0) {
                        const char* NotPresent = "Not present";
                        const char* Failed = "Failed";
                        const char* OK = "OK!";
                        const char* PAL = "PAL";
                        const char* NTSC = "NTSC";
                        const char* EepString = Failed;
                        const char* CICString = Failed;
                        if (gEepromReadFailed) {
                          EepString = "Error, read failed, not listed";
                        } else if (gEepromSize == 0) {
                          EepString = NotPresent;
                        } else if (gEepromSize == 0x200) {
                          EepString = "4K OK!";
                        } else if (gEepromSize == 0x800) {
                          EepString = "16K OK!";
                        }
                        if (gCICType == CIC_TYPE_INVALID) {
                          CICString = Failed;
                        } else if (gCICType == CIC_TYPE_PAL) {
                          CICString = PAL;
                        } else if (gCICType == CIC_TYPE_NTSC) {
                          CICString = NTSC;
                        }
                        // After a failed restore, the original first
                        // 4 bytes are shown so that they can be written
                        // back by hand.
                        char SramBuf[96];
                        const char* SramString = (gSRAMPresent != 0) ? OK : NotPresent;
                        if (gSaveRamUnstable) {
                          SramString = "Error, unstable reads, probe skipped, not listed";
                        } else if (gSRAMRestoreFailed) {
                          snprintf(SramBuf, sizeof(SramBuf), "Error, not restored after the probe, bytes 0-3 were %08lX, %s",
                                   (unsigned long)gSaveHead, gProbeUnstable ? "not listed" : "read-only");
                          SramString = SramBuf;
                        } else if (gProbeUnstable) {
                          SramString = "Error, probe result unstable, not listed";
                        }
                        const char* FlashString = (gFramPresent != 0) ? OK : NotPresent;
                        if (gSaveRamUnstable) {
                          FlashString = "Not checked";
                        } else if (gProbeUnstable) {
                          FlashString = "Unknown, probe result unstable";
                        } else if (gFlashUnknown) {
                          FlashString = "Unknown type, not listed";
                        } else if (FlashRamFailed()) {
                          FlashString = "Write failed, eject to retry";
                        }

                        // The flash type is the low byte of the second
                        // word read after the probe, so it is shown only
                        // if the first word was the FlashRAM ID. On other
                        // carts that byte is save data.
                        char FlashType[8] = "";
                        if ((gFramPresent != 0) || gFlashUnknown) {
                          snprintf(FlashType, sizeof(FlashType), " (%02X)", gFlashType);
                        }

                        // The title field is 20 bytes and may lack a
                        // terminating zero, so the precision limits it.
                        // The file is listed as one sector, and the rest
                        // of the sector after the report is filled with
                        // spaces and ends with a newline, so that the file
                        // holds only text.
                        int len = snprintf(buf, SECTOR_SIZE,
                        "\nCart tester report:\n\n"
                        "    Firmware   - %s\n"
                        "    EEPROM     - %s\n"
                        "    SRAM       - %s\n"
                        "    FlashRam   - %s%s\n"
                        "    CIC        - %s %s\n"
                        "    Romsize    - %luMB\n"
                        "    RomName    - %.20s\n"
                        "    RomID      - %04X %c%c\n"
                        "    CartType   - %c\n"
                        "    RomRegion  - %c\n"
                        "    RomVersion - %02X\n",
                        N64XCART_VERSION,
                        EepString,
                        SramString,
                        FlashString, FlashType,
                        CICString,
                        gCICName,
                        (gRomSize / (1024 * 1024)),
                        (char*)gGameTitle,
                        gGameCode[1], ((gGameCode[1] >> 8) & 0xFF), (gGameCode[1] & 0xFF),
                        gGameCode[0] & 0xFF,
                        ((gGameCode[2] >> 8) & 0xFF),
                        (gGameCode[2] & 0xFF)
                        );
                        uint8_t *text = (uint8_t *)buf;
                        if ((len >= 0) && ((uint32_t)len < (SECTOR_SIZE - 1u))) {
                          memset(&text[len], ' ', (SECTOR_SIZE - 1u) - (uint32_t)len);
                        }

                        text[SECTOR_SIZE - 1u] = '\n';
                      } else {
                        memset(buf, 0, SECTOR_SIZE);
                      }
                  } else if (cluster == EEPROMFLIP_CLUSTER_START) {
                      if (!eeprom_read_sector(cluster_offset, buf)) {
                        return READ_ERROR();
                      }
                  } else if (cluster > CARTTEST_CLUSTER_START) {
                      // Past the last file. These clusters are marked bad.
                      memset(buf, 0, SECTOR_SIZE);
                  } else if (cluster >= FLASHRAMFLIP_CLUSTER_START) {
                      // Read SRAM/FRAM.
                      uint32_t address = (((uint32_t)cluster - (FLASHRAMFLIP_CLUSTER_START)) * CLUSTER_SIZE) + (cluster_offset * SECTOR_SIZE);
                      if (address >= save_ram_size()) {
                        memset(buf, 0, SECTOR_SIZE);
                      } else if (gFramPresent != 0) {
                        if (!FlashRamRead512B(address, (uint16_t*)buf, true)) {
                          return READ_ERROR();
                        }
                      } else {
                        if (!SRAMRead512B(address, (uint16_t*)buf, true)) {
                          return READ_ERROR();
                        }
                      }
                  } else if (cluster >= Z64ROM_CLUSTER_START) {
                      // Read Z64 rom
                      uint32_t address = (((uint32_t)cluster - (Z64ROM_CLUSTER_START)) * CLUSTER_SIZE) + (cluster_offset * SECTOR_SIZE);
                      if (address >= gRomSize) {
                        // Past the ROM. These clusters are marked bad.
                        memset(buf, 0, SECTOR_SIZE);
                        return (int32_t)512;
                      }
                      if (!RomRead512B(address, (uint16_t*)buf)) {
                        return READ_ERROR();
                      }

                      for (uint32_t i = 0; i < 256; i += 1) {
                          ((uint16_t*)buf)[i] = flip16(((uint16_t*)buf)[i]);
                      }
                  } else if (cluster >= N64ROM_CLUSTER_START) {
                      // Read N64 rom
                      volatile uint32_t n64romstart = N64ROM_CLUSTER_START;
                      n64romstart = n64romstart;
                      uint32_t address = (((uint32_t)cluster - (N64ROM_CLUSTER_START)) * CLUSTER_SIZE) + (cluster_offset * SECTOR_SIZE);
                      if (address >= gRomSize) {
                        // Past the ROM. These clusters are marked bad.
                        memset(buf, 0, SECTOR_SIZE);
                        return (int32_t)512;
                      }
                      uint32_t written = 0;
                      while (buf_size) {
                        if (!RomRead512B(address, &((uint16_t*)buf)[((uint32_t)written) / 2])) {
                          return READ_ERROR();
                        }
                        buf_size -= 512;
                        address += 512;
                        written += 512;
                      }
                  } else if (cluster >= FLASHRAM_CLUSTER_START) {
                      // Read SRAM/FRAM.
                      uint32_t address = (((uint32_t)cluster - (FLASHRAM_CLUSTER_START)) * CLUSTER_SIZE) + (cluster_offset * SECTOR_SIZE);
                      if (address >= save_ram_size()) {
                        memset(buf, 0, SECTOR_SIZE);
                      } else if (gFramPresent != 0) {
                        if (!FlashRamRead512B(address, (uint16_t*)buf, false)) {
                          return READ_ERROR();
                        }
                      } else {
                        if (!SRAMRead512B(address, (uint16_t*)buf, false)) {
                          return READ_ERROR();
                        }
                      }

                  } else if (cluster == EEPROM_CLUSTER_START) {
                      if (!eeprom_read_sector(cluster_offset, buf)) {
                        return READ_ERROR();
                      }
                  }
                }
            }
        }
    }

    return (int32_t)512;
}

//#define CFG_EXAMPLE_MSC_READONLY
bool tud_msc_is_writable_cb (uint8_t lun)
{
  (void) lun;

#ifdef CFG_EXAMPLE_MSC_READONLY
  return false;
#else
  return true;
#endif
}

// Callback invoked when received WRITE10 command.
// Process data in buffer to disk's storage and return number of written bytes
int32_t tud_msc_write10_cb(uint8_t lun, uint32_t lba, uint32_t offset,  uint8_t* buffer, uint32_t bufsize)
{
  (void) lun;
  rw_sense.valid = false;

  // After an eject, the drive reports that the medium is not present.
  if (ejected) {
    return rw_fail(SCSI_SENSE_NOT_READY, ASC_MEDIUM_NOT_PRESENT);
  }

  status_led_write_activity();

  // out of ramdisk
  if ( lba >= DISK_BLOCK_NUM ) {
    return rw_fail(SCSI_SENSE_ILLEGAL_REQUEST, ASC_LBA_OUT_OF_RANGE);
  }

  // With CFG_TUD_MSC_EP_BUFSIZE equal to the sector size, each call carries
  // one whole sector. After a transfer that ends early, the rest of the
  // buffer still holds data of an earlier sector, so the write fails.
  static_assert(CFG_TUD_MSC_EP_BUFSIZE == SECTOR_SIZE, "");
  if ((offset != 0) || (bufsize != SECTOR_SIZE)) {
    return rw_fail(SCSI_SENSE_ILLEGAL_REQUEST, ASC_INVALID_FIELD);
  }

    if (!lba) {
       return 512; // Not writable.
    }
    lba--;

    if (!lba) {
        return 512; // Not writable.
    } else {
        lba--;
        if (lba < SECTORS_PER_FAT * FAT_COUNT) {
            // FAT writes are dropped after checking for links into the
            // save files.
            save_fat_sector_written(lba / SECTORS_PER_FAT, lba % SECTORS_PER_FAT, buffer);
            return 512;
        } else {
            lba -= SECTORS_PER_FAT * FAT_COUNT;
            if (lba < ROOT_DIRECTORY_SECTORS) {
                // Directory writes are dropped after recording which save
                // files are still listed.
                save_dir_sector_written(lba, buffer);
                return 512;
            } else {
                lba -= ROOT_DIRECTORY_SECTORS;
                uint cluster = lba >> CLUSTER_SHIFT;
                uint cluster_offset = lba - (cluster << CLUSTER_SHIFT);
                {
                  // Lookup cluster by entry
                  // Only the save files are writable. Writes to the ROM
                  // files, the report and the bad clusters fail.
                  enum save_file f;
                  uint32_t first;
                  if ((cluster == EEPROM_CLUSTER_START) && (gEepromSize != 0)) {
                      f = SAVE_EEP;
                      first = EEPROM_CLUSTER_START;
                  } else if ((cluster == EEPROMFLIP_CLUSTER_START) && (gEepromSize != 0)) {
                      f = SAVE_EEP_FLIP;
                      first = EEPROMFLIP_CLUSTER_START;
                  } else if ((cluster >= FLASHRAM_CLUSTER_START) && (cluster < FLASHRAM_CLUSTER_START + (save_ram_size() / CLUSTER_SIZE))) {
                      f = SAVE_FLA;
                      first = FLASHRAM_CLUSTER_START;
                  } else if ((cluster >= FLASHRAMFLIP_CLUSTER_START) && (cluster < FLASHRAMFLIP_CLUSTER_START + (save_ram_size() / CLUSTER_SIZE))) {
                      f = SAVE_FLA_FLIP;
                      first = FLASHRAMFLIP_CLUSTER_START;
                  } else {
                      return WRITE_PROTECTED();
                  }

                  if (!save_writable(f)) {
                      return WRITE_PROTECTED();
                  }

                  bool written;
                  if ((f == SAVE_EEP) || (f == SAVE_EEP_FLIP)) {
                      written = eeprom_write_sector(cluster_offset, buffer);
                  } else {
                      // Write SRAM/FRAM. The flipped file holds the
                      // halfwords in the other byte order.
                      bool flip = (f == SAVE_FLA_FLIP);
                      uint32_t address = ((cluster - first) * CLUSTER_SIZE) + (cluster_offset * SECTOR_SIZE);
                      if (gFramPresent != 0) {
                          written = FlashRamWrite512B(address, buffer, flip);
                      } else {
                          written = SRAMWrite512B(address, buffer, flip);
                      }
                  }

                  if (!written) {
                      return WRITE_ERROR();
                  }
                }
            }
        }
    }

  return (int32_t) bufsize;
}

// Callback invoked when received an SCSI command not in built-in list below
// - READ_CAPACITY10, READ_FORMAT_CAPACITY, INQUIRY, MODE_SENSE6, REQUEST_SENSE
// - READ10 and WRITE10 has their own callbacks
int32_t tud_msc_scsi_cb (uint8_t lun, uint8_t const scsi_cmd[16], void* buffer, uint16_t bufsize)
{
  // read10 & write10 has their own callback and MUST not be handled here
  rw_sense.valid = false;

  void const* response = NULL;
  int32_t resplen = 0;

  // most scsi handled is input
  bool in_xfer = true;

  switch (scsi_cmd[0])
  {
    case 0x35: // SYNCHRONIZE CACHE (10)
      if (FlashRamFlush()) {
        resplen = 0;
      } else {
        tud_msc_set_sense(lun, SCSI_SENSE_MEDIUM_ERROR, 0x0C, 0x00);
        resplen = -1;
      }
    break;

    default:
      // Set Sense = Invalid Command Operation
      tud_msc_set_sense(lun, SCSI_SENSE_ILLEGAL_REQUEST, 0x20, 0x00);

      // negative means error -> tinyusb could stall and/or response with failed status
      resplen = -1;
    break;
  }

  // return resplen must not larger than bufsize
  if ( resplen > bufsize ) resplen = bufsize;

  if ( response && (resplen > 0) )
  {
    if(in_xfer)
    {
      memcpy(buffer, response, (size_t) resplen);
    }else
    {
      // SCSI output
    }
  }

  return (int32_t) resplen;
}

#endif
