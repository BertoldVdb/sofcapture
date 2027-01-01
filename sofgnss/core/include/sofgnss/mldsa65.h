// FIPS 204 ML-DSA-65 signature verification (shared between STM32G4 and ESP32-S3).
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define SOFGNSS_MLDSA65_PK_BYTES 1952
#define SOFGNSS_MLDSA65_SIG_BYTES 3309

// Domain-separation context strings for FIPS 204 ML-DSA-65.
#define SOFGNSS_MLDSA_CTX_STM32 "sofgnss-stm32-v2"
#define SOFGNSS_MLDSA_CTX_ESP32 "sofgnss-esp32-v1"

#ifdef __cplusplus
extern "C" {
#endif

// Verify a FIPS 204 ML-DSA-65 signature over msg[0..msg_len) with domain context ctx[0..ctx_len).
bool sofgnss_mldsa65_verify(const uint8_t sig[SOFGNSS_MLDSA65_SIG_BYTES],
                            const uint8_t* msg, size_t msg_len,
                            const uint8_t* ctx, size_t ctx_len,
                            const uint8_t pk[SOFGNSS_MLDSA65_PK_BYTES]);

#ifdef __cplusplus
}
#endif
