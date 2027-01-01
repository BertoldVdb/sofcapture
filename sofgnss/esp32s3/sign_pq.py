#!/usr/bin/env python3
"""ML-DSA-65 post-quantum trailer signing for ESP32-S3 images (sofgnss/core/include/sofgnss/pq_trailer.h).

Appends a 3,360-byte SPQ1 trailer after ESP-IDF's 4 KB Secure Boot V2 RSA-3072
signature sector. Existing ESP32-S3 firmware ignores bytes after the SBv2 sector,
allowing seamless OTA upgrade to hybrid RSA-3072 + ML-DSA-65 verification.

    sign_pq.py keygen KEY.pem                      new ML-DSA-65 seed key
    sign_pq.py sign   KEY.pem MLDSA_TOOL IMG.bin   append SPQ1 ML-DSA-65 trailer in place
"""
import base64
import hashlib
import os
import struct
import subprocess
import sys
import tempfile

MAGIC = 0x31515053  # "SPQ1"
TRAILER_LEN = 3360
SIG_LEN = 3309
PREFIX_LEN = 40
MLDSA_CTX = "sofgnss-esp32-v1"


def keygen(path):
    if os.path.exists(path):
        sys.exit(f"{path} exists")
    seed = os.urandom(32)
    b64 = base64.b64encode(seed).decode("ascii")
    pem = f"-----BEGIN ML-DSA-65 SEED-----\n{b64}\n-----END ML-DSA-65 SEED-----\n".encode("ascii")
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    with os.fdopen(fd, "wb") as f:
        f.write(pem)


def sign(key_path, mldsa_tool, bin_path):
    data = open(bin_path, "rb").read()
    # Idempotent: strip any existing SPQ1 trailer if re-signing.
    if len(data) > TRAILER_LEN:
        cand = data[-TRAILER_LEN:]
        magic, signed_len = struct.unpack_from("<II", cand, 0)
        if magic == MAGIC and signed_len == len(data) - TRAILER_LEN:
            data = data[:-TRAILER_LEN]

    if len(data) == 0 or (len(data) % 4096) != 0:
        sys.exit(
            f"{bin_path}: length {len(data)} is not a multiple of 4096; "
            "expected an ESP-IDF Secure Boot V2 RSA-3072 signed binary"
        )

    prefix = struct.pack("<II", MAGIC, len(data)) + hashlib.sha256(data).digest()
    assert len(prefix) == PREFIX_LEN

    with tempfile.TemporaryDirectory() as td:
        msg_path = os.path.join(td, "prefix.bin")
        sig_path = os.path.join(td, "mldsa.sig")
        with open(msg_path, "wb") as f:
            f.write(prefix)
        subprocess.run([mldsa_tool, "sign", key_path, MLDSA_CTX, msg_path, sig_path], check=True)
        sig = open(sig_path, "rb").read()
    if len(sig) != SIG_LEN:
        sys.exit(f"unexpected ML-DSA-65 signature length: {len(sig)}")

    trailer = prefix + sig + b"\x00" * (TRAILER_LEN - PREFIX_LEN - SIG_LEN)
    assert len(trailer) == TRAILER_LEN

    tmp_out = bin_path + ".pqtmp"
    with open(tmp_out, "wb") as f:
        f.write(data + trailer)
    os.replace(tmp_out, bin_path)


if __name__ == "__main__":
    cmds = {"keygen": (keygen, 1), "sign": (sign, 3)}
    if len(sys.argv) < 2 or sys.argv[1] not in cmds or len(sys.argv) - 2 != cmds[sys.argv[1]][1]:
        sys.exit(__doc__)
    cmds[sys.argv[1]][0](*sys.argv[2:])
