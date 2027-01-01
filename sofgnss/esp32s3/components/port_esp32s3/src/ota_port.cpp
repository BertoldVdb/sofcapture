// A/B firmware update through esp_ota, hybrid-verified with ESP-IDF's RSA-3072
// Secure Boot V2 check plus an appended FIPS 204 ML-DSA-65 signature trailer.
#include <cstddef>
#include <cstdio>
#include <cstring>

#include "esp32_mldsa_key.h"
#include "esp_app_desc.h"
#include "esp_image_format.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_system.h"
#include "mbedtls/sha256.h"
#include "port_internal.h"
#include "sofgnss/hal.h"
#include "sofgnss/mldsa65.h"
#include "sofgnss/pq_trailer.h"

namespace {

const char* TAG = "ota";

esp_ota_handle_t s_handle;
const esp_partition_t* s_target;
mbedtls_sha256_context s_sha;
uint32_t s_total_size;
bool s_active;

bool verify_pq_trailer(const esp_partition_t* part, uint32_t total_size) {
  if (total_size <= sizeof(sofgnss::sofgnss_pq_trailer_t)) {
    ESP_LOGE(TAG, "image too short for ML-DSA-65 trailer (%lu)", (unsigned long)total_size);
    return false;
  }
  const uint32_t trailer_off = total_size - sizeof(sofgnss::sofgnss_pq_trailer_t);
  if ((trailer_off & 4095u) != 0) {
    ESP_LOGE(TAG, "ML-DSA-65 trailer offset 0x%lx not 4 KB aligned", (unsigned long)trailer_off);
    return false;
  }

  // Confirm the trailer sits immediately after ESP-IDF's 4 KB SBv2 signature sector.
  esp_image_metadata_t meta{};
  const esp_partition_pos_t pos = {.offset = part->address, .size = part->size};
  esp_err_t err = esp_image_get_metadata(&pos, &meta);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "esp_image_get_metadata: %s", esp_err_to_name(err));
    return false;
  }
  const uint32_t sbv2_end = ((meta.image_len + 4095u) & ~4095u) + 4096u;
  if (sbv2_end != trailer_off) {
    ESP_LOGE(TAG, "ML-DSA-65 trailer offset 0x%lx != SBv2 end 0x%lx",
             (unsigned long)trailer_off, (unsigned long)sbv2_end);
    return false;
  }

  auto* trailer = static_cast<sofgnss::sofgnss_pq_trailer_t*>(malloc(sizeof(sofgnss::sofgnss_pq_trailer_t)));
  if (!trailer) {
    ESP_LOGE(TAG, "out of memory reading ML-DSA-65 trailer");
    return false;
  }
  err = esp_partition_read(part, trailer_off, trailer, sizeof *trailer);
  if (err != ESP_OK) {
    free(trailer);
    ESP_LOGE(TAG, "esp_partition_read trailer: %s", esp_err_to_name(err));
    return false;
  }
  if (trailer->magic != SOFGNSS_PQ_TRAILER_MAGIC || trailer->signed_len != trailer_off) {
    ESP_LOGE(TAG, "bad ML-DSA-65 trailer header (magic=0x%08lx len=%lu)",
             (unsigned long)trailer->magic, (unsigned long)trailer->signed_len);
    free(trailer);
    return false;
  }

  // Hash partition[0 .. signed_len) and compare against trailer->image_sha256.
  constexpr size_t kChunk = 1024;
  auto* buf = static_cast<uint8_t*>(malloc(kChunk));
  if (!buf) {
    free(trailer);
    ESP_LOGE(TAG, "out of memory hashing image");
    return false;
  }
  mbedtls_sha256_context ctx;
  mbedtls_sha256_init(&ctx);
  mbedtls_sha256_starts(&ctx, 0);
  for (uint32_t off = 0; off < trailer->signed_len; off += kChunk) {
    uint32_t n = trailer->signed_len - off < kChunk ? trailer->signed_len - off : kChunk;
    err = esp_partition_read(part, off, buf, n);
    if (err != ESP_OK) {
      free(buf);
      free(trailer);
      mbedtls_sha256_free(&ctx);
      ESP_LOGE(TAG, "esp_partition_read image: %s", esp_err_to_name(err));
      return false;
    }
    mbedtls_sha256_update(&ctx, buf, n);
    sofgnss::hal::watchdog_feed();
  }
  free(buf);
  uint8_t digest[32];
  mbedtls_sha256_finish(&ctx, digest);
  mbedtls_sha256_free(&ctx);
  if (memcmp(digest, trailer->image_sha256, sizeof digest) != 0) {
    free(trailer);
    ESP_LOGE(TAG, "ML-DSA-65 trailer image digest mismatch");
    return false;
  }

  bool ok = sofgnss_mldsa65_verify(
      trailer->mldsa_sig, reinterpret_cast<const uint8_t*>(trailer),
      offsetof(sofgnss::sofgnss_pq_trailer_t, mldsa_sig),
      reinterpret_cast<const uint8_t*>(SOFGNSS_MLDSA_CTX_ESP32),
      sizeof(SOFGNSS_MLDSA_CTX_ESP32) - 1, kEsp32MldsaPublicKey);
  free(trailer);
  sofgnss::hal::watchdog_feed();
  if (!ok) {
    ESP_LOGE(TAG, "ML-DSA-65 signature verification failed");
    return false;
  }
  return true;
}

}  // namespace

namespace sofgnss::hal {

bool ota_begin(uint32_t size) {
  if (s_active) return false;
  s_target = esp_ota_get_next_update_partition(nullptr);
  if (!s_target) {
    ESP_LOGE(TAG, "no update partition");
    return false;
  }
  if (size > s_target->size) {
    ESP_LOGE(TAG, "image %lu bytes exceeds slot %s (%lu)", (unsigned long)size, s_target->label,
             (unsigned long)s_target->size);
    return false;
  }
  // Also erase the sector after the image, where the signature lives. A stale
  // signature from an earlier upload would let an unsigned image pass.
  const uint32_t sector = 4096;
  uint32_t erase = (size + sector - 1) / sector * sector + sector;
  if (erase > s_target->size) erase = s_target->size;
  esp_err_t err = esp_ota_begin(s_target, erase, &s_handle);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "esp_ota_begin: %s", esp_err_to_name(err));
    return false;
  }
  mbedtls_sha256_init(&s_sha);
  mbedtls_sha256_starts(&s_sha, 0);
  s_total_size = size;
  s_active = true;
  ESP_LOGI(TAG, "receiving %lu bytes into %s", (unsigned long)size, s_target->label);
  return true;
}

bool ota_write(const uint8_t* data, size_t len) {
  if (!s_active) return false;
  esp_err_t err = esp_ota_write(s_handle, data, len);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "esp_ota_write: %s", esp_err_to_name(err));
    return false;
  }
  mbedtls_sha256_update(&s_sha, data, len);
  return true;
}

bool ota_end(const uint8_t expected_sha256[32]) {
  if (!s_active) return false;
  s_active = false;
  uint8_t digest[32];
  mbedtls_sha256_finish(&s_sha, digest);
  mbedtls_sha256_free(&s_sha);
  if (memcmp(digest, expected_sha256, 32) != 0) {
    ESP_LOGE(TAG, "sha256 mismatch");
    esp_ota_abort(s_handle);
    return false;
  }
  // 1) ESP-IDF image + Secure Boot V2 RSA-3072 verification.
  esp_err_t err = esp_ota_end(s_handle);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "esp_ota_end: %s", esp_err_to_name(err));
    return false;
  }
  // 2) Post-quantum ML-DSA-65 trailer verification.
  if (!verify_pq_trailer(s_target, s_total_size)) {
    return false;
  }
  err = esp_ota_set_boot_partition(s_target);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "esp_ota_set_boot_partition: %s", esp_err_to_name(err));
    return false;
  }
  ESP_LOGI(TAG, "image verified (RSA-3072 + ML-DSA-65), %s selected for the next boot",
           s_target->label);
  return true;
}

void ota_abort() {
  if (!s_active) return;
  s_active = false;
  mbedtls_sha256_free(&s_sha);
  esp_ota_abort(s_handle);
  ESP_LOGW(TAG, "update aborted");
}

bool ota_pending_verify() {
  esp_ota_img_states_t state;
  const esp_partition_t* running = esp_ota_get_running_partition();
  return esp_ota_get_state_partition(running, &state) == ESP_OK &&
         state == ESP_OTA_IMG_PENDING_VERIFY;
}

void ota_confirm() {
  if (!ota_pending_verify()) return;
  esp_err_t err = esp_ota_mark_app_valid_cancel_rollback();
  ESP_LOGI(TAG, "running image confirmed (%s)", esp_err_to_name(err));
}

AppInfo app_info() {
  AppInfo info{};
  const esp_app_desc_t* desc = esp_app_get_description();
  strncpy(info.version, desc->version, sizeof info.version - 1);
  strncpy(info.idf, desc->idf_ver, sizeof info.idf - 1);
  strncpy(info.partition, esp_ota_get_running_partition()->label, sizeof info.partition - 1);
  for (int i = 0; i < 32; ++i) snprintf(info.elf_sha256 + 2 * i, 3, "%02x", desc->app_elf_sha256[i]);
  return info;
}

void restart() {
  // Drop off the bus first so the host notices the device is gone.
  port::usb_detach(port::kUsbDetachMs);
  esp_restart();
}

}  // namespace sofgnss::hal
