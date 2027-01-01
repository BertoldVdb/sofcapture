#include <cstdio>
#include <cstring>
#include <vector>

#include "check.h"
#include "sha256.h"
#include "sofgnss/mldsa65.h"
#include "sofgnss/pq_trailer.h"
#include "sofgnss/rsa3072_pss.h"
#include "test_crypto_vectors.h"

namespace {

void sha256_once(const uint8_t* data, size_t len, uint8_t out[32]) {
  sha256_ctx c;
  sha256_init(&c);
  sha256_update(&c, data, len);
  sha256_final(&c, out);
}

bool read_file(const char* path, std::vector<uint8_t>* out) {
  FILE* f = fopen(path, "rb");
  if (!f) return false;
  fseek(f, 0, SEEK_END);
  long sz = ftell(f);
  if (sz < 0) {
    fclose(f);
    return false;
  }
  rewind(f);
  out->resize(static_cast<size_t>(sz));
  bool ok = sz == 0 || fread(out->data(), 1, static_cast<size_t>(sz), f) == static_cast<size_t>(sz);
  fclose(f);
  return ok;
}

}  // namespace

TEST(rsa3072_pss_valid_and_tamper) {
  uint8_t digest[32];
  sha256_once(kTestMsg, sizeof kTestMsg, digest);
  CHECK(memcmp(digest, kTestMsgSha256, 32) == 0);

  CHECK(sofgnss_rsa3072_pss_verify(kTestRsaSig, digest, kTestRsaN, kTestRsaE, sizeof kTestRsaE,
                                   sha256_once));

  // Flipped bit in signature must fail.
  uint8_t bad_sig[sizeof kTestRsaSig];
  memcpy(bad_sig, kTestRsaSig, sizeof bad_sig);
  bad_sig[100] ^= 0x01;
  CHECK(!sofgnss_rsa3072_pss_verify(bad_sig, digest, kTestRsaN, kTestRsaE, sizeof kTestRsaE,
                                    sha256_once));

  // Flipped bit in message digest must fail.
  uint8_t bad_digest[32];
  memcpy(bad_digest, digest, 32);
  bad_digest[15] ^= 0x80;
  CHECK(!sofgnss_rsa3072_pss_verify(kTestRsaSig, bad_digest, kTestRsaN, kTestRsaE, sizeof kTestRsaE,
                                    sha256_once));

  // Flipped bit in modulus must fail.
  uint8_t bad_n[sizeof kTestRsaN];
  memcpy(bad_n, kTestRsaN, sizeof bad_n);
  bad_n[200] ^= 0x04;
  CHECK(!sofgnss_rsa3072_pss_verify(kTestRsaSig, digest, bad_n, kTestRsaE, sizeof kTestRsaE,
                                    sha256_once));

  // Wrong exponent must fail.
  const uint8_t bad_e[1] = {0x03};
  CHECK(!sofgnss_rsa3072_pss_verify(kTestRsaSig, digest, kTestRsaN, bad_e, sizeof bad_e,
                                    sha256_once));
}

TEST(mldsa65_valid_and_tamper) {
  const auto* ctx = reinterpret_cast<const uint8_t*>(SOFGNSS_MLDSA_CTX_STM32);
  const size_t ctx_len = sizeof(SOFGNSS_MLDSA_CTX_STM32) - 1;

  CHECK(sofgnss_mldsa65_verify(kTestMldsaSig, kTestMsg, sizeof kTestMsg, ctx, ctx_len,
                               kTestMldsaPk));

  // Flipped bit in signature must fail.
  uint8_t bad_sig[sizeof kTestMldsaSig];
  memcpy(bad_sig, kTestMldsaSig, sizeof bad_sig);
  bad_sig[500] ^= 0x02;
  CHECK(!sofgnss_mldsa65_verify(bad_sig, kTestMsg, sizeof kTestMsg, ctx, ctx_len, kTestMldsaPk));

  // Flipped bit in message must fail.
  uint8_t bad_msg[sizeof kTestMsg];
  memcpy(bad_msg, kTestMsg, sizeof bad_msg);
  bad_msg[0] ^= 0x01;
  CHECK(!sofgnss_mldsa65_verify(kTestMldsaSig, bad_msg, sizeof bad_msg, ctx, ctx_len,
                                kTestMldsaPk));

  // Wrong domain-separation context (e.g. ESP32 context on STM32 sig) must fail.
  const auto* other_ctx = reinterpret_cast<const uint8_t*>(SOFGNSS_MLDSA_CTX_ESP32);
  const size_t other_ctx_len = sizeof(SOFGNSS_MLDSA_CTX_ESP32) - 1;
  CHECK(!sofgnss_mldsa65_verify(kTestMldsaSig, kTestMsg, sizeof kTestMsg, other_ctx, other_ctx_len,
                                kTestMldsaPk));

  // Flipped bit in public key must fail.
  uint8_t bad_pk[sizeof kTestMldsaPk];
  memcpy(bad_pk, kTestMldsaPk, sizeof bad_pk);
  bad_pk[42] ^= 0x10;
  CHECK(!sofgnss_mldsa65_verify(kTestMldsaSig, kTestMsg, sizeof kTestMsg, ctx, ctx_len, bad_pk));
}

#ifdef HAVE_REAL_STM32_BUILD
#include "../../stm32g4/boot/image.h"
#include "../../stm32g4/build/boot_mldsa_key.h"
#include "../../stm32g4/build/boot_rsa_key.h"

TEST(stm32_real_signed_image) {
  std::vector<uint8_t> img;
  CHECK(read_file(STM32_SIGNED_BIN_PATH, &img));
  if (img.size() <= sizeof(boot::Header) + sizeof(boot::SigBlock)) return;

  boot::Header h{};
  memcpy(&h, img.data(), sizeof h);
  CHECK_EQ(h.magic, boot::kMagic);
  CHECK_EQ(h.app_addr, boot::kAppAddr);
  CHECK_EQ(h.sig_len, sizeof(boot::SigBlock));
  CHECK_EQ(sizeof(boot::Header) + h.sig_off + sizeof(boot::SigBlock), img.size());

  uint8_t app_sha[32];
  sha256_once(img.data() + sizeof h, h.app_len, app_sha);
  CHECK(memcmp(app_sha, h.app_sha256, 32) == 0);

  uint8_t hdr_sha[32];
  sha256_once(img.data(), sizeof h, hdr_sha);
  boot::SigBlock sb{};
  memcpy(&sb, img.data() + sizeof h + h.sig_off, sizeof sb);

  CHECK(sofgnss_rsa3072_pss_verify(sb.rsa_sig, hdr_sha, kRsaModulus, kRsaExponent,
                                   sizeof kRsaExponent, sha256_once));
  CHECK(sofgnss_mldsa65_verify(sb.mldsa_sig, img.data(), sizeof h,
                               reinterpret_cast<const uint8_t*>(SOFGNSS_MLDSA_CTX_STM32),
                               sizeof(SOFGNSS_MLDSA_CTX_STM32) - 1, kMldsaPublicKey));
}
#endif

#ifdef HAVE_REAL_ESP32_BUILD
#include "../../esp32s3/build/esp-idf/port_esp32s3/esp32_mldsa_key.h"

TEST(esp32_real_pq_trailer) {
  std::vector<uint8_t> img;
  CHECK(read_file(ESP32_SIGNED_BIN_PATH, &img));
  if (img.size() <= sizeof(sofgnss::sofgnss_pq_trailer_t)) return;

  const size_t trailer_off = img.size() - sizeof(sofgnss::sofgnss_pq_trailer_t);
  CHECK_EQ(trailer_off % 4096, 0u);

  sofgnss::sofgnss_pq_trailer_t t{};
  memcpy(&t, img.data() + trailer_off, sizeof t);
  CHECK_EQ(t.magic, SOFGNSS_PQ_TRAILER_MAGIC);
  CHECK_EQ(t.signed_len, trailer_off);

  uint8_t img_sha[32];
  sha256_once(img.data(), t.signed_len, img_sha);
  CHECK(memcmp(img_sha, t.image_sha256, 32) == 0);

  CHECK(sofgnss_mldsa65_verify(t.mldsa_sig, reinterpret_cast<const uint8_t*>(&t),
                               offsetof(sofgnss::sofgnss_pq_trailer_t, mldsa_sig),
                               reinterpret_cast<const uint8_t*>(SOFGNSS_MLDSA_CTX_ESP32),
                               sizeof(SOFGNSS_MLDSA_CTX_ESP32) - 1, kEsp32MldsaPublicKey));
}
#endif
