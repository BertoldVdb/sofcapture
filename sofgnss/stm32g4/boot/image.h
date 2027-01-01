// Flash layout and the signed image header. sign.py writes the same layout.
// Hybrid signature: RSA-3072 RSASSA-PSS (SHA-256) + FIPS 204 ML-DSA-65.
#pragma once

#include <cstdint>

#include "sofgnss/mldsa65.h"
#include "sofgnss/rsa3072_pss.h"

namespace boot {

constexpr uint32_t kInfoAddr = 0x0800A000;  // the header, alone in its 4 KB page
constexpr uint32_t kAppAddr = 0x0800B000;
constexpr uint32_t kMagic = 0x32464753;     // "SGF2"

struct Header {
  uint32_t magic;
  uint32_t app_addr;
  uint32_t app_len;
  uint32_t desc_off;  // app descriptor, from the app start
  uint32_t sig_off;   // SigBlock offset from kAppAddr (8-byte aligned, >= app_len)
  uint32_t sig_len;   // sizeof(SigBlock)
  uint8_t reserved[8];
  uint8_t app_sha256[32];
};
static_assert(sizeof(Header) == 64, "Header layout");

struct SigBlock {
  uint8_t rsa_sig[SOFGNSS_RSA3072_BYTES];      // RSA-3072 RSASSA-PSS (SHA-256, saltLen=32) over Header
  uint8_t mldsa_sig[SOFGNSS_MLDSA65_SIG_BYTES]; // ML-DSA-65 (ctx="sofgnss-stm32-v2") over Header
  uint8_t pad[3];                               // zero pad to 8-byte multiple
};
static_assert(sizeof(SigBlock) == 3696, "SigBlock layout");

}  // namespace boot
