/* Host tool for FIPS 204 ML-DSA-65 keygen, public-key C header export, signing,
 * and verification, built directly against mldsa-native.
 *
 * Key format: PEM-armored 32-byte FIPS 204 seed ("BEGIN ML-DSA-65 SEED").
 *
 * Usage:
 *   mldsa65_tool keygen KEY.pem
 *   mldsa65_tool pubkey KEY.pem OUT.h [SYMBOL]
 *   mldsa65_tool sign   KEY.pem CTX MSG.bin SIG.bin
 *   mldsa65_tool verify KEY.pem CTX MSG.bin SIG.bin
 */
#define MLD_CONFIG_PARAMETER_SET 65
#define MLD_CONFIG_NAMESPACE_PREFIX mldsa65_host
#define MLD_CONFIG_CUSTOM_RANDOMBYTES

#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

static int mld_randombytes(uint8_t* out, size_t outlen) {
  int fd = open("/dev/urandom", O_RDONLY);
  if (fd < 0) return -1;
  size_t got = 0;
  while (got < outlen) {
    ssize_t n = read(fd, out + got, outlen - got);
    if (n <= 0) {
      if (n < 0 && errno == EINTR) continue;
      close(fd);
      return -1;
    }
    got += (size_t)n;
  }
  close(fd);
  return 0;
}

#include "mldsa_native.c"
#include "mldsa_native.h"

static const char kPemBegin[] = "-----BEGIN ML-DSA-65 SEED-----";
static const char kPemEnd[] = "-----END ML-DSA-65 SEED-----";

static void die(const char* msg) {
  fprintf(stderr, "mldsa65_tool: %s\n", msg);
  exit(1);
}

static void zeroize(void* p, size_t n) {
  volatile uint8_t* b = (volatile uint8_t*)p;
  while (n--) *b++ = 0;
}

static int b64_val(int c) {
  if (c >= 'A' && c <= 'Z') return c - 'A';
  if (c >= 'a' && c <= 'z') return c - 'a' + 26;
  if (c >= '0' && c <= '9') return c - '0' + 52;
  if (c == '+') return 62;
  if (c == '/') return 63;
  return -1;
}

static void b64_encode(const uint8_t* in, size_t len, char* out) {
  static const char T[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  size_t j = 0;
  for (size_t i = 0; i < len; i += 3) {
    uint32_t v = (uint32_t)in[i] << 16;
    if (i + 1 < len) v |= (uint32_t)in[i + 1] << 8;
    if (i + 2 < len) v |= (uint32_t)in[i + 2];
    out[j++] = T[(v >> 18) & 63];
    out[j++] = T[(v >> 12) & 63];
    out[j++] = (i + 1 < len) ? T[(v >> 6) & 63] : '=';
    out[j++] = (i + 2 < len) ? T[v & 63] : '=';
  }
  out[j] = '\0';
}

static int b64_decode(const char* in, uint8_t* out, size_t cap, size_t* out_len) {
  uint32_t buf = 0;
  int bits = 0;
  size_t n = 0;
  for (; *in; ++in) {
    unsigned char c = (unsigned char)*in;
    if (c == '\r' || c == '\n' || c == ' ' || c == '\t') continue;
    if (c == '=') break;
    int v = b64_val(c);
    if (v < 0) return -1;
    buf = (buf << 6) | (uint32_t)v;
    bits += 6;
    if (bits >= 8) {
      bits -= 8;
      if (n >= cap) return -1;
      out[n++] = (uint8_t)(buf >> bits);
    }
  }
  *out_len = n;
  return 0;
}

static void load_seed(const char* path, uint8_t seed[MLDSA_SEEDBYTES]) {
  FILE* f = fopen(path, "rb");
  if (!f) {
    fprintf(stderr, "mldsa65_tool: cannot open %s: %s\n", path, strerror(errno));
    exit(1);
  }
  char buf[512];
  size_t n = fread(buf, 1, sizeof buf - 1, f);
  fclose(f);
  buf[n] = '\0';
  char* b = strstr(buf, kPemBegin);
  char* e = b ? strstr(b + sizeof kPemBegin - 1, kPemEnd) : NULL;
  if (!b || !e) {
    fprintf(stderr, "mldsa65_tool: %s: not an ML-DSA-65 seed PEM\n", path);
    exit(1);
  }
  *e = '\0';
  size_t decoded = 0;
  if (b64_decode(b + sizeof kPemBegin - 1, seed, MLDSA_SEEDBYTES, &decoded) != 0 ||
      decoded != MLDSA_SEEDBYTES) {
    fprintf(stderr, "mldsa65_tool: %s: invalid 32-byte seed\n", path);
    exit(1);
  }
}

static uint8_t* read_file_all(const char* path, size_t* out_len) {
  FILE* f = fopen(path, "rb");
  if (!f) {
    fprintf(stderr, "mldsa65_tool: cannot open %s: %s\n", path, strerror(errno));
    exit(1);
  }
  if (fseek(f, 0, SEEK_END) != 0) die("fseek failed");
  long sz = ftell(f);
  if (sz < 0) die("ftell failed");
  rewind(f);
  uint8_t* data = (uint8_t*)malloc((size_t)sz + 1);
  if (!data) die("out of memory");
  if (sz > 0 && fread(data, 1, (size_t)sz, f) != (size_t)sz) die("fread failed");
  fclose(f);
  *out_len = (size_t)sz;
  return data;
}

static int cmd_keygen(const char* path) {
  uint8_t seed[MLDSA_SEEDBYTES];
  if (mld_randombytes(seed, sizeof seed) != 0) die("randombytes failed");
  // Sanity-check key derivation before writing.
  uint8_t pk[MLDSA65_PUBLICKEYBYTES];
  uint8_t sk[MLDSA65_SECRETKEYBYTES];
  if (mldsa65_host_keypair_internal(pk, sk, seed) != 0) die("keypair_internal failed");
  zeroize(sk, sizeof sk);

  char b64[64];
  b64_encode(seed, sizeof seed, b64);
  zeroize(seed, sizeof seed);

  int fd = open(path, O_WRONLY | O_CREAT | O_EXCL, 0600);
  if (fd < 0) {
    fprintf(stderr, "mldsa65_tool: cannot create %s: %s\n", path, strerror(errno));
    return 1;
  }
  FILE* f = fdopen(fd, "wb");
  if (!f) {
    close(fd);
    die("fdopen failed");
  }
  fprintf(f, "%s\n%s\n%s\n", kPemBegin, b64, kPemEnd);
  zeroize(b64, sizeof b64);
  if (fclose(f) != 0) die("fclose failed");
  return 0;
}

static int cmd_pubkey(const char* key_path, const char* out_path, const char* symbol) {
  uint8_t seed[MLDSA_SEEDBYTES];
  uint8_t pk[MLDSA65_PUBLICKEYBYTES];
  uint8_t sk[MLDSA65_SECRETKEYBYTES];
  load_seed(key_path, seed);
  int rc = mldsa65_host_keypair_internal(pk, sk, seed);
  zeroize(seed, sizeof seed);
  zeroize(sk, sizeof sk);
  if (rc != 0) die("keypair_internal failed");

  const char* base = strrchr(key_path, '/');
  base = base ? base + 1 : key_path;

  size_t cap = MLDSA65_PUBLICKEYBYTES * 7 + 512;
  char* text = (char*)malloc(cap);
  if (!text) die("out of memory");
  size_t pos = (size_t)snprintf(
      text, cap,
      "// From %s by mldsa65_tool (FIPS 204 ML-DSA-65).\n"
      "#pragma once\n"
      "#include <stdint.h>\n"
      "static const uint8_t %s[%d] = {\n",
      base, symbol, MLDSA65_PUBLICKEYBYTES);
  for (size_t i = 0; i < MLDSA65_PUBLICKEYBYTES; i += 16) {
    pos += (size_t)snprintf(text + pos, cap - pos, "    ");
    size_t end = i + 16 < MLDSA65_PUBLICKEYBYTES ? i + 16 : MLDSA65_PUBLICKEYBYTES;
    for (size_t j = i; j < end; ++j) {
      pos += (size_t)snprintf(text + pos, cap - pos, "0x%02x%s", pk[j],
                              j + 1 < MLDSA65_PUBLICKEYBYTES ? (j + 1 < end ? ", " : ",\n") : "\n");
    }
  }
  pos += (size_t)snprintf(text + pos, cap - pos, "};\n");

  // Only rewrite if contents changed, preserving incremental builds.
  FILE* oldf = fopen(out_path, "rb");
  int same = 0;
  if (oldf) {
    fseek(oldf, 0, SEEK_END);
    long oldsz = ftell(oldf);
    if (oldsz == (long)pos) {
      rewind(oldf);
      char* oldbuf = (char*)malloc(pos);
      if (oldbuf && fread(oldbuf, 1, pos, oldf) == pos && memcmp(oldbuf, text, pos) == 0) {
        same = 1;
      }
      free(oldbuf);
    }
    fclose(oldf);
  }
  if (!same) {
    FILE* f = fopen(out_path, "wb");
    if (!f) {
      fprintf(stderr, "mldsa65_tool: cannot write %s: %s\n", out_path, strerror(errno));
      free(text);
      return 1;
    }
    if (fwrite(text, 1, pos, f) != pos || fclose(f) != 0) die("write failed");
  }
  free(text);
  return 0;
}

static int cmd_sign(const char* key_path, const char* ctx, const char* msg_path,
                    const char* sig_path) {
  uint8_t seed[MLDSA_SEEDBYTES];
  uint8_t pk[MLDSA65_PUBLICKEYBYTES];
  uint8_t sk[MLDSA65_SECRETKEYBYTES];
  load_seed(key_path, seed);
  int rc = mldsa65_host_keypair_internal(pk, sk, seed);
  zeroize(seed, sizeof seed);
  if (rc != 0) {
    zeroize(sk, sizeof sk);
    die("keypair_internal failed");
  }

  size_t mlen = 0;
  uint8_t* msg = read_file_all(msg_path, &mlen);
  uint8_t sig[MLDSA65_BYTES];
  rc = mldsa65_host_signature(sig, msg, mlen, (const uint8_t*)ctx, strlen(ctx), sk);
  zeroize(sk, sizeof sk);
  if (rc != 0) {
    free(msg);
    die("signature failed");
  }
  // Self-verify before writing.
  if (mldsa65_host_verify(sig, msg, mlen, (const uint8_t*)ctx, strlen(ctx), pk) != 0) {
    free(msg);
    die("self-verify failed");
  }
  free(msg);

  FILE* f = fopen(sig_path, "wb");
  if (!f) {
    fprintf(stderr, "mldsa65_tool: cannot write %s: %s\n", sig_path, strerror(errno));
    return 1;
  }
  if (fwrite(sig, 1, sizeof sig, f) != sizeof sig || fclose(f) != 0) die("write failed");
  return 0;
}

static int cmd_verify(const char* key_path, const char* ctx, const char* msg_path,
                      const char* sig_path) {
  uint8_t seed[MLDSA_SEEDBYTES];
  uint8_t pk[MLDSA65_PUBLICKEYBYTES];
  uint8_t sk[MLDSA65_SECRETKEYBYTES];
  load_seed(key_path, seed);
  int rc = mldsa65_host_keypair_internal(pk, sk, seed);
  zeroize(seed, sizeof seed);
  zeroize(sk, sizeof sk);
  if (rc != 0) die("keypair_internal failed");

  size_t mlen = 0, slen = 0;
  uint8_t* msg = read_file_all(msg_path, &mlen);
  uint8_t* sig = read_file_all(sig_path, &slen);
  int ok = (slen == MLDSA65_BYTES) &&
           (mldsa65_host_verify(sig, msg, mlen, (const uint8_t*)ctx, strlen(ctx), pk) == 0);
  free(msg);
  free(sig);
  if (!ok) {
    fprintf(stderr, "mldsa65_tool: signature verification FAILED\n");
    return 1;
  }
  return 0;
}

int main(int argc, char** argv) {
  if (argc < 2) die("expected command: keygen | pubkey | sign | verify");
  if (strcmp(argv[1], "keygen") == 0 && argc == 3) {
    return cmd_keygen(argv[2]);
  }
  if (strcmp(argv[1], "pubkey") == 0 && (argc == 4 || argc == 5)) {
    return cmd_pubkey(argv[2], argv[3], argc == 5 ? argv[4] : "kMldsaPublicKey");
  }
  if (strcmp(argv[1], "sign") == 0 && argc == 6) {
    return cmd_sign(argv[2], argv[3], argv[4], argv[5]);
  }
  if (strcmp(argv[1], "verify") == 0 && argc == 6) {
    return cmd_verify(argv[2], argv[3], argv[4], argv[5]);
  }
  die("usage: mldsa65_tool keygen|pubkey|sign|verify ...");
  return 1;
}
