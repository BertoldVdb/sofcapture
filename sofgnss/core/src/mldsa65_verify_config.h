// Verify-only, low-RAM mldsa-native configuration for ML-DSA-65.
#ifndef SOFGNSS_MLDSA65_VERIFY_CONFIG_H
#define SOFGNSS_MLDSA65_VERIFY_CONFIG_H

#define MLD_CONFIG_PARAMETER_SET 65
#define MLD_CONFIG_NAMESPACE_PREFIX sofgnss_mldsa65_impl
#define MLD_CONFIG_NO_KEYPAIR_API
#define MLD_CONFIG_NO_SIGN_API
#define MLD_CONFIG_NO_RANDOMIZED_API
#define MLD_CONFIG_REDUCE_RAM

// On ESP-IDF, allocate the ~10 KB verification workspace from heap rather than
// the FreeRTOS task stack.
#ifdef ESP_PLATFORM
#define MLD_CONFIG_CUSTOM_ALLOC_FREE
#if !defined(__ASSEMBLER__)
#include "esp_heap_caps.h"
#define MLD_CUSTOM_ALLOC(v, T, N)                                                  \
  T*(v) = (T*)heap_caps_aligned_alloc(MLD_DEFAULT_ALIGN, MLD_ALIGN_UP(sizeof(T) * (N)), \
                                      MALLOC_CAP_8BIT)
#define MLD_CUSTOM_FREE(v, T, N) heap_caps_free(v)
#endif
#endif

#endif
