# Fetch mldsa-native (PQCA FIPS 204 ML-DSA reference C implementation).
include(FetchContent)
FetchContent_Declare(mldsa_native
    URL https://github.com/pq-code-package/mldsa-native/archive/refs/tags/v2.1.0.tar.gz
    URL_HASH SHA256=6983c47f9df878dc327d09bf512ccbf092b8077f8dcde8c7c4c43935f5220a5f)
FetchContent_GetProperties(mldsa_native)
if(NOT mldsa_native_POPULATED)
  FetchContent_Populate(mldsa_native)
endif()
