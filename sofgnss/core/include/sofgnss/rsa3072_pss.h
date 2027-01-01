// RFC 8017 RSA-3072 RSASSA-PSS-VERIFY (SHA-256, MGF1-SHA-256, saltLen = 32).
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define SOFGNSS_RSA3072_BYTES 384

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*sofgnss_sha256_fn)(const uint8_t* data, size_t len, uint8_t out[32]);

// Verify a 384-byte RSASSA-PSS signature (SHA-256, MGF1-SHA-256, saltLen = 32)
// over a precomputed 32-byte SHA-256 digest `mhash`, using big-endian 3072-bit
// modulus `n` (with MSB set) and big-endian public exponent `e[0..elen)`.
bool sofgnss_rsa3072_pss_verify(const uint8_t sig[SOFGNSS_RSA3072_BYTES],
                                const uint8_t mhash[32],
                                const uint8_t n[SOFGNSS_RSA3072_BYTES],
                                const uint8_t* e, size_t elen,
                                sofgnss_sha256_fn sha256);

#ifdef __cplusplus
}
#endif
