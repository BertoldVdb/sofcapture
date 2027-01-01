// Single compilation unit for verify-only ML-DSA-65 (FIPS 204) via mldsa-native.
#define MLD_CONFIG_FILE "mldsa65_verify_config.h"
#include "mldsa_native.c"
#include "mldsa_native.h"

#include "sofgnss/mldsa65.h"

bool sofgnss_mldsa65_verify(const uint8_t sig[SOFGNSS_MLDSA65_SIG_BYTES],
                            const uint8_t* msg, size_t msg_len,
                            const uint8_t* ctx, size_t ctx_len,
                            const uint8_t pk[SOFGNSS_MLDSA65_PK_BYTES]) {
  return sofgnss_mldsa65_impl_verify(sig, msg, msg_len, ctx, ctx_len, pk) == 0;
}
