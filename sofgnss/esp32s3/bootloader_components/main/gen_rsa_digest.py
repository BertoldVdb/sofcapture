#!/usr/bin/env python3
"""Generate a C header with the 32-byte Secure Boot V2 RSA-3072 public key digest."""
import os
import subprocess
import sys
import tempfile


def main():
    if len(sys.argv) < 4:
        sys.exit("usage: gen_rsa_digest.py KEY.pem OUT.h ESPSECURE_CMD...")
    key_path = sys.argv[1]
    out_path = sys.argv[2]
    espsecure_cmd = sys.argv[3:]

    with tempfile.TemporaryDirectory() as td:
        digest_path = os.path.join(td, "digest.bin")
        subprocess.run(
            espsecure_cmd + ["digest_sbv2_public_key", "--keyfile", key_path, "-o", digest_path],
            check=True,
        )
        digest = open(digest_path, "rb").read()
    if len(digest) != 32:
        sys.exit(f"expected 32-byte SBv2 public key digest, got {len(digest)}")

    rows = ",\n".join(
        "    " + ", ".join(f"0x{b:02x}" for b in digest[i:i + 16])
        for i in range(0, 32, 16)
    )
    text = (
        f"// From {os.path.basename(key_path)} by gen_rsa_digest.py (SBv2 RSA-3072 public key digest).\n"
        f"#pragma once\n"
        f"#include <stdint.h>\n"
        f"static const uint8_t kTrustedRsaKeyDigest[32] = {{\n{rows}\n}};\n"
    )
    old = open(out_path).read() if os.path.exists(out_path) else None
    if text != old:
        with open(out_path, "w") as f:
            f.write(text)


if __name__ == "__main__":
    main()
