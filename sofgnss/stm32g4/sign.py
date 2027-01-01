#!/usr/bin/env python3
"""Hybrid-signed images (RSA-3072-PSS + ML-DSA-65) for the STM32 bootloader (boot/image.h).

    sign.py keygen RSA_KEY.pem MLDSA_KEY.pem                      new RSA-3072 + ML-DSA-65 keys
    sign.py pubkey RSA_KEY.pem OUT.h                              RSA public key C header
    sign.py sign RSA_KEY.pem MLDSA_KEY.pem MLDSA_TOOL app.bin OUT.bin
                                                                  header + app + sig block (OTA)
    sign.py full boot.bin signed.bin OUT.bin                      bootloader + header + app + sigs
"""
import base64
import hashlib
import os
import struct
import subprocess
import sys
import tempfile

from cryptography.hazmat.backends import default_backend
from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import padding, rsa

MAGIC = 0x32464753  # "SGF2"
HEADER = 64
SIG_RSA_BYTES = 384
SIG_MLDSA_BYTES = 3309
SIG_BLOCK = 3696  # 384 + 3309 + 3 zero pad bytes
BOOT_SIZE = 0xA000
APP_OFFSET = 0xB000  # from flash start: 40 KB bootloader, 4 KB info page
APP_ADDR = 0x08000000 + APP_OFFSET
DESC_MAGIC = struct.pack("<I", 0xABCD5432)
MLDSA_CTX = "sofgnss-stm32-v2"


def load_rsa_key(path):
    with open(path, "rb") as f:
        key = serialization.load_pem_private_key(f.read(), None, default_backend())
    if not isinstance(key, rsa.RSAPrivateKey) or key.key_size != 3072:
        sys.exit(f"{path}: not an RSA-3072 key")
    return key


def keygen(rsa_path, mldsa_path):
    for p in (rsa_path, mldsa_path):
        if os.path.exists(p):
            sys.exit(f"{p} exists")
    key = rsa.generate_private_key(public_exponent=65537, key_size=3072, backend=default_backend())
    pem = key.private_bytes(serialization.Encoding.PEM, serialization.PrivateFormat.PKCS8,
                            serialization.NoEncryption())
    fd = os.open(rsa_path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    with os.fdopen(fd, "wb") as f:
        f.write(pem)

    seed = os.urandom(32)
    b64 = base64.b64encode(seed).decode("ascii")
    mldsa_pem = f"-----BEGIN ML-DSA-65 SEED-----\n{b64}\n-----END ML-DSA-65 SEED-----\n".encode("ascii")
    fd = os.open(mldsa_path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    with os.fdopen(fd, "wb") as f:
        f.write(mldsa_pem)


def pubkey(rsa_path, out):
    pub = load_rsa_key(rsa_path).public_key().public_numbers()
    n_bytes = pub.n.to_bytes(SIG_RSA_BYTES, "big")
    e_len = (pub.e.bit_length() + 7) // 8
    e_bytes = pub.e.to_bytes(e_len, "big")
    n_rows = ",\n".join("    " + ", ".join(f"0x{b:02x}" for b in n_bytes[i:i + 16])
                        for i in range(0, len(n_bytes), 16))
    e_row = ", ".join(f"0x{b:02x}" for b in e_bytes)
    text = (
        f"// From {os.path.basename(rsa_path)} by sign.py (RSA-3072).\n"
        f"#pragma once\n"
        f"#include <stdint.h>\n"
        f"static const uint8_t kRsaModulus[{SIG_RSA_BYTES}] = {{\n{n_rows}\n}};\n"
        f"static const uint8_t kRsaExponent[{e_len}] = {{{e_row}}};\n"
    )
    old = open(out).read() if os.path.exists(out) else None
    if text != old:
        with open(out, "w") as f:
            f.write(text)


def sign(rsa_path, mldsa_path, mldsa_tool, app_path, out):
    rsa_key = load_rsa_key(rsa_path)
    app = open(app_path, "rb").read()
    found = [i for i in range(0, min(len(app), 1024), 4) if app[i:i + 4] == DESC_MAGIC]
    if len(found) != 1:
        sys.exit(f"{app_path}: no app descriptor in the first 1 KB")
    sp, reset = struct.unpack_from("<II", app, 0)
    if not APP_ADDR <= reset < APP_ADDR + len(app):
        sys.exit(f"{app_path}: reset vector 0x{reset:08x} is outside the app, linked for another address?")

    sig_off = (len(app) + 7) & ~7
    app_pad = b"\x00" * (sig_off - len(app))
    head = (
        struct.pack("<IIIIII8x", MAGIC, APP_ADDR, len(app), found[0], sig_off, SIG_BLOCK)
        + hashlib.sha256(app).digest()
    )
    assert len(head) == HEADER

    rsa_sig = rsa_key.sign(
        head,
        padding.PSS(mgf=padding.MGF1(hashes.SHA256()), salt_length=32),
        hashes.SHA256(),
    )
    assert len(rsa_sig) == SIG_RSA_BYTES

    with tempfile.TemporaryDirectory() as td:
        msg_path = os.path.join(td, "hdr.bin")
        sig_path = os.path.join(td, "mldsa.sig")
        with open(msg_path, "wb") as f:
            f.write(head)
        subprocess.run([mldsa_tool, "sign", mldsa_path, MLDSA_CTX, msg_path, sig_path], check=True)
        mldsa_sig = open(sig_path, "rb").read()
    if len(mldsa_sig) != SIG_MLDSA_BYTES:
        sys.exit(f"unexpected ML-DSA-65 signature length: {len(mldsa_sig)}")

    sig_block = rsa_sig + mldsa_sig + b"\x00\x00\x00"
    assert len(sig_block) == SIG_BLOCK

    with open(out, "wb") as f:
        f.write(head + app + app_pad + sig_block)


def full(boot_path, signed_path, out):
    boot = open(boot_path, "rb").read()
    signed = open(signed_path, "rb").read()
    if len(boot) > BOOT_SIZE:
        sys.exit(f"{boot_path}: {len(boot)} bytes, the bootloader has {BOOT_SIZE}")
    image = boot.ljust(BOOT_SIZE, b"\xff") + signed[:HEADER].ljust(APP_OFFSET - BOOT_SIZE, b"\xff")
    with open(out, "wb") as f:
        f.write(image + signed[HEADER:])


if __name__ == "__main__":
    cmds = {"keygen": (keygen, 2), "pubkey": (pubkey, 2), "sign": (sign, 5), "full": (full, 3)}
    if len(sys.argv) < 2 or sys.argv[1] not in cmds or len(sys.argv) - 2 != cmds[sys.argv[1]][1]:
        sys.exit(__doc__)
    cmds[sys.argv[1]][0](*sys.argv[2:])
