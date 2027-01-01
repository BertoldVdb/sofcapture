/*
 * Custom ESP32-S3 2nd-stage bootloader entry point.
 *
 * Verifies the selected app partition's Secure Boot V2 RSA-3072 signature using
 * the ESP32-S3 ROM verifier and an embedded 32-byte public key digest, without
 * enabling hardware Secure Boot or burning eFuses. If the preferred OTA slot
 * fails verification, falls back to the other OTA slot.
 */
#include <stdbool.h>
#include <string.h>

#include "bootloader_common.h"
#include "bootloader_flash_priv.h"
#include "bootloader_init.h"
#include "bootloader_utility.h"
#include "esp32s3/rom/secure_boot.h"
#include "esp_image_format.h"
#include "esp_log.h"
#include "esp_rom_crc.h"
#include "esp_rom_sys.h"
#include "trusted_rsa_digest.h"

void __attribute__((weak)) bootloader_before_init(void);
void __attribute__((weak)) bootloader_after_init(void);

#define ALIGN_UP(num, align) (((num) + ((align) - 1)) & ~((align) - 1))

static const char *TAG = "boot";

static int select_partition_number(bootloader_state_t *bs);
static int selected_boot_partition(const bootloader_state_t *bs);

static bool verify_partition_rsa3072(const esp_partition_pos_t *part)
{
    if (part == NULL || part->size == 0) {
        return false;
    }

    esp_image_metadata_t meta = {0};
    esp_err_t err = esp_image_verify(ESP_IMAGE_VERIFY, part, &meta);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Image at 0x%" PRIx32 " failed integrity check (%d)", part->offset, err);
        return false;
    }

    uint32_t padded_len = ALIGN_UP(meta.image_len, FLASH_SECTOR_SIZE);
    if (padded_len + sizeof(ets_secure_boot_signature_t) > part->size) {
        ESP_LOGE(TAG, "Image at 0x%" PRIx32 " too large for SBv2 signature block", part->offset);
        return false;
    }

    uint8_t image_digest[32] = {0};
    err = bootloader_sha256_flash_contents(part->offset, padded_len, image_digest);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "SHA-256 of image at 0x%" PRIx32 " failed (%d)", part->offset, err);
        return false;
    }

    const ets_secure_boot_signature_t *sig_block =
        bootloader_mmap(part->offset + padded_len, sizeof(ets_secure_boot_signature_t));
    if (sig_block == NULL) {
        ESP_LOGE(TAG, "bootloader_mmap failed at 0x%" PRIx32, part->offset + padded_len);
        return false;
    }

    ets_secure_boot_key_digests_t trusted = {0};
    trusted.key_digests[0] = kTrustedRsaKeyDigest;
    trusted.allow_key_revoke = false;

    uint8_t verified_digest[32] = {0};
    secure_boot_status_t sb_res =
        ets_secure_boot_verify_signature(sig_block, image_digest, &trusted, verified_digest);
    bootloader_munmap(sig_block);

    if (sb_res != SB_SUCCESS || memcmp(verified_digest, image_digest, sizeof image_digest) != 0) {
        ESP_LOGE(TAG, "RSA-3072 signature check FAILED for app at 0x%" PRIx32, part->offset);
        return false;
    }

    ESP_LOGI(TAG, "RSA-3072 signature verified for app at 0x%" PRIx32, part->offset);
    return true;
}

static esp_partition_pos_t *slot_ptr(bootloader_state_t *bs, int index)
{
    if (index == FACTORY_INDEX) {
        return &bs->factory;
    }
    if (index == TEST_APP_INDEX) {
        return &bs->test;
    }
    if (index >= 0 && index < (int)bs->app_count) {
        return &bs->ota[index];
    }
    return NULL;
}

// Walk candidate app slots in the same priority order as
// bootloader_utility_load_boot_image(), returning the first slot that passes
// RSA-3072 verification and zeroing all other slots in `bs` so no unverified
// slot can be loaded.
static int pick_verified_slot(bootloader_state_t *bs, int start_index)
{
    int verified = INVALID_INDEX;

    if (start_index == TEST_APP_INDEX) {
        if (verify_partition_rsa3072(&bs->test)) {
            verified = TEST_APP_INDEX;
        }
    } else {
        for (int idx = start_index; idx >= FACTORY_INDEX && verified == INVALID_INDEX; idx--) {
            esp_partition_pos_t *p = slot_ptr(bs, idx);
            if (p && p->size != 0 && verify_partition_rsa3072(p)) {
                verified = idx;
            }
        }
        for (int idx = start_index + 1; idx < (int)bs->app_count && verified == INVALID_INDEX; idx++) {
            esp_partition_pos_t *p = slot_ptr(bs, idx);
            if (p && p->size != 0 && verify_partition_rsa3072(p)) {
                verified = idx;
            }
        }
    }

    if (verified == INVALID_INDEX) {
        return INVALID_INDEX;
    }

    if (verified != start_index) {
        ESP_LOGW(TAG, "Preferred slot %d failed RSA-3072 check; falling back to slot %d",
                 start_index, verified);
    }

    // Clear all other slots in RAM so bootloader_utility_load_boot_image() can
    // only load the verified partition.
    if (verified != FACTORY_INDEX) {
        bs->factory.size = 0;
    }
    if (verified != TEST_APP_INDEX) {
        bs->test.size = 0;
    }
    for (int idx = 0; idx < (int)bs->app_count; idx++) {
        if (idx != verified) {
            bs->ota[idx].size = 0;
        }
    }
    return verified;
}

void __attribute__((noreturn)) call_start_cpu0(void)
{
    if (bootloader_before_init) {
        bootloader_before_init();
    }

    if (bootloader_init() != ESP_OK) {
        bootloader_reset();
    }

    if (bootloader_after_init) {
        bootloader_after_init();
    }

    bootloader_state_t bs = {0};
    int boot_index = select_partition_number(&bs);
    if (boot_index == INVALID_INDEX) {
        bootloader_reset();
    }

    int verified_index = pick_verified_slot(&bs, boot_index);
    if (verified_index == INVALID_INDEX) {
        ESP_LOGE(TAG, "No RSA-3072 verified app partition available; refusing to boot");
        bootloader_reset();
    }

    bootloader_utility_load_boot_image(&bs, verified_index);
}

static int select_partition_number(bootloader_state_t *bs)
{
    if (!bootloader_utility_load_partition_table(bs)) {
        ESP_LOGE(TAG, "load partition table error!");
        return INVALID_INDEX;
    }
    return selected_boot_partition(bs);
}

static int selected_boot_partition(const bootloader_state_t *bs)
{
    int boot_index = bootloader_utility_get_selected_boot_partition(bs);
    if (boot_index == INVALID_INDEX) {
        return boot_index;
    }
    return boot_index;
}

#if CONFIG_LIBC_NEWLIB
struct _reent *__getreent(void)
{
    return _GLOBAL_REENT;
}
#endif
