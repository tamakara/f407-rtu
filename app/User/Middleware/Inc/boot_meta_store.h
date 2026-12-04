#ifndef BOOT_META_STORE_H
#define BOOT_META_STORE_H

#include "boot_meta.h"

#define BOOT_META_COPY_NONE   0xFFU
#define BOOT_META_COPY_A      0U
#define BOOT_META_COPY_B      1U

bool boot_meta_is_valid(const boot_meta_t *meta);
bool boot_meta_load(boot_meta_t *out, uint8_t *active_copy);
bool boot_meta_save(boot_meta_t *meta);

#endif /* BOOT_META_STORE_H */
