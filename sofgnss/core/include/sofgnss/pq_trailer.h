// Post-quantum (ML-DSA-65) trailer appended after ESP-IDF's 4 KB Secure Boot V2
// RSA-3072 signature sector. Existing ESP32-S3 firmware ignores bytes after the
// SBv2 sector during OTA, allowing in-place upgrade to hybrid RSA-3072 + ML-DSA-65.
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "sofgnss/mldsa65.h"

#ifdef __cplusplus
namespace sofgnss {
#endif

// "SPQ1" little-endian
#define SOFGNSS_PQ_TRAILER_MAGIC 0x31515053u

typedef struct {
  uint32_t magic;                               // SOFGNSS_PQ_TRAILER_MAGIC
  uint32_t signed_len;                          // byte offset where this trailer starts (= SBv2 end)
  uint8_t image_sha256[32];                     // SHA-256 of partition[0 .. signed_len)
  uint8_t mldsa_sig[SOFGNSS_MLDSA65_SIG_BYTES]; // ML-DSA-65 over the 40 bytes above
  uint8_t pad[11];                              // zero pad to 16-byte multiple
} sofgnss_pq_trailer_t;

#ifdef __cplusplus
static_assert(sizeof(sofgnss_pq_trailer_t) == 3360, "PQ trailer size");
static_assert(offsetof(sofgnss_pq_trailer_t, mldsa_sig) == 40, "PQ signed prefix size");
}  // namespace sofgnss
#else
_Static_assert(sizeof(sofgnss_pq_trailer_t) == 3360, "PQ trailer size");
_Static_assert(offsetof(sofgnss_pq_trailer_t, mldsa_sig) == 40, "PQ signed prefix size");
#endif
