// RFC 8017 RSA-3072 RSASSA-PSS-VERIFY (SHA-256, MGF1-SHA-256, saltLen = 32)
// built on BearSSL's i31 public-key modular exponentiation.
#include "sofgnss/rsa3072_pss.h"

#include <string.h>

#include "bearssl_rsa.h"

#define HASH_LEN 32
#define SALT_LEN 32
#define EM_LEN SOFGNSS_RSA3072_BYTES
#define DB_LEN (EM_LEN - HASH_LEN - 1)  // 351

bool sofgnss_rsa3072_pss_verify(const uint8_t sig[SOFGNSS_RSA3072_BYTES],
                                const uint8_t mhash[32],
                                const uint8_t n[SOFGNSS_RSA3072_BYTES],
                                const uint8_t* e, size_t elen,
                                sofgnss_sha256_fn sha256) {
  if (!sig || !mhash || !n || !e || elen == 0 || !sha256) return false;
  // Require a full 3072-bit modulus (MSB set -> emBits = 3071 -> 1 masked leading bit).
  if ((n[0] & 0x80u) == 0) return false;

  uint8_t em[EM_LEN];
  memcpy(em, sig, EM_LEN);

  br_rsa_public_key pk;
  pk.n = (unsigned char*)n;
  pk.nlen = EM_LEN;
  pk.e = (unsigned char*)e;
  pk.elen = elen;
  if (!br_rsa_i31_public(em, EM_LEN, &pk)) return false;

  // Step 4: trailer byte must be 0xBC.
  if (em[EM_LEN - 1] != 0xBCu) return false;

  // Step 6: leftmost 8*emLen - emBits = 1 bit of maskedDB must be 0.
  if ((em[0] & 0x80u) != 0) return false;

  const uint8_t* h = em + DB_LEN;

  // Steps 7-8: DB = maskedDB ^ MGF1-SHA256(H, DB_LEN).
  uint8_t db[DB_LEN];
  uint8_t mgf_in[HASH_LEN + 4];
  memcpy(mgf_in, h, HASH_LEN);
  for (uint32_t ctr = 0, off = 0; off < DB_LEN; ++ctr) {
    mgf_in[HASH_LEN + 0] = (uint8_t)(ctr >> 24);
    mgf_in[HASH_LEN + 1] = (uint8_t)(ctr >> 16);
    mgf_in[HASH_LEN + 2] = (uint8_t)(ctr >> 8);
    mgf_in[HASH_LEN + 3] = (uint8_t)(ctr);
    uint8_t mask[HASH_LEN];
    sha256(mgf_in, sizeof mgf_in, mask);
    size_t chunk = DB_LEN - off < HASH_LEN ? DB_LEN - off : HASH_LEN;
    for (size_t i = 0; i < chunk; ++i) {
      db[off + i] = em[off + i] ^ mask[i];
    }
    off += (uint32_t)chunk;
  }

  // Step 9: clear leftmost 1 bit of DB[0].
  db[0] &= 0x7Fu;

  // Step 10: DB must be PS (0x00 * (DB_LEN - SALT_LEN - 1)) || 0x01 || salt[SALT_LEN].
  const size_t ps_len = DB_LEN - SALT_LEN - 1;  // 318
  uint8_t bad = 0;
  for (size_t i = 0; i < ps_len; ++i) bad |= db[i];
  bad |= db[ps_len] ^ 0x01u;
  if (bad != 0) return false;

  // Steps 12-13: M' = 0x00*8 || mHash || salt; H' = SHA-256(M').
  uint8_t mprime[8 + HASH_LEN + SALT_LEN];
  memset(mprime, 0, 8);
  memcpy(mprime + 8, mhash, HASH_LEN);
  memcpy(mprime + 8 + HASH_LEN, db + ps_len + 1, SALT_LEN);
  uint8_t hprime[HASH_LEN];
  sha256(mprime, sizeof mprime, hprime);

  // Step 14: constant-time compare H == H'.
  uint8_t diff = 0;
  for (size_t i = 0; i < HASH_LEN; ++i) diff |= h[i] ^ hprime[i];
  return diff == 0;
}
