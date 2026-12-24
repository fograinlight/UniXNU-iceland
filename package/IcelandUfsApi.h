// SPDX-License-Identifier: BSD-2-Clause-Patent
#ifndef ICELAND_UFS_API_H
#define ICELAND_UFS_API_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Verified SM8850P UFS 4.1 low-level primitives provided by pexpert/arm/pe_kprintf.c */
int  opd_ufs_unixnu_init(uint64_t *out_first_lba, uint64_t *out_last_lba);
void opd_ufs_unixnu_set_data_min_rel_lba(uint64_t min_rel_lba);
int  opd_ufs_unixnu_read(uint64_t rel_lba, uint32_t sectors, void *dst);
int  opd_ufs_unixnu_write(uint64_t rel_lba, uint32_t sectors, const void *src, int fua);
int  opd_ufs_unixnu_sync(void);
int  opd_ufs_unixnu_gpt_check(void);
void opd2513_ufs_heartbeat_flush(const char *tag);
void opd2513_psci_reset_now(const char *reason);
void opd2513_log_putc(char c);

/* Serialization of the external root cache. Persistent UFS is disabled. */
void iceland_ufs_io_lock(void);
void iceland_ufs_io_unlock(void);

/* Late-registration hooks (IOBlockStorageDevice.cpp / IcelandUfs.cpp / NativeRamBlock.cpp) */
struct IcelandWindowSpec {
    char     name[32];
    char     volume_uuid[37];
    uint64_t offset_bytes;
    uint64_t size_bytes;
    uint8_t  image_sha256[32];
    uint32_t block_size;
};

#ifdef __cplusplus
class IOService;
class OSMetaClass;

bool iceland_external_read(const IcelandWindowSpec &spec, uint64_t pos, size_t size, uint8_t *dst);
const OSMetaClass *native_source_storage_parent(void);
IOService *iceland_create_ufs_window(const struct IcelandWindowSpec *spec, IOService *provider);
int iceland_ufs_window_authenticates(IOService *service, const char *uuid, uint8_t manifest_sha384[48]);
IOService *iceland_create_ram_block(IOService *provider);
#endif

#ifdef __cplusplus
}
#endif

#endif /* ICELAND_UFS_API_H */
