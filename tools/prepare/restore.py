"""Read the Erase identity from verified Apple media. Never mount or edit the IPSW."""
import ctypes
import hashlib
from pathlib import Path
import plistlib
import subprocess
import progress
import zipfile

from sources import digest

# Verified unpacked APFS payloads, distinct from the compressed archive members.
SYSTEM = "6a7a7d1e4ddf03760b976527e9ede8585dc4c1357ce5127e9079445d274efbc1"
CRYPTEX = "51af8c0b45364da2c0156bf552645ebbb453672f75686263c087c337bee299f9"
INTEL = "d2d35e62654a74b0eb9eaa71fe49733ca2d70c0b239af38054772f38b8d97551"
CACHES = ["Ap,BaseSystemTrustCache", "StaticTrustCache", "Cryptex1,SystemTrustCache", "Cryptex1,AppTrustCache"]


def identity(manifest, build):
    if build != "26B131" or hashlib.sha256(manifest).hexdigest() != "45be69d19a69efd09e7ccf75664e524117604dc8257a4e1a03e6462f952face2":
        raise ValueError("Unsupported Apple build manifest")
    data = plistlib.loads(manifest)
    match, = [i["Manifest"] for i in data["BuildIdentities"]
              if i["Info"]["DeviceClass"] == "vma2macosap" and i["Info"]["Variant"] == "Customer Erase Install (IPSW)"]
    return match


def payload(im4p, kind):
    """The first four DER fields identify the IM4P container, type, description and content."""
    def take(offset, tag):
        if im4p[offset] != tag:
            raise ValueError("Unexpected IM4P field")
        size = im4p[offset + 1]
        offset += 2
        if size >= 128:
            length = size & 127
            if not 1 <= length <= 4:
                raise ValueError("Invalid DER length")
            size = int.from_bytes(im4p[offset:offset+length], "big")
            offset += length
        if offset + size > len(im4p):
            raise ValueError("Truncated IM4P")
        return offset, offset + size
    pos, end = take(0, 0x30)
    for expected in [b"IM4P", kind, None]:
        start, pos = take(pos, 0x16)
        if expected and im4p[start:pos] != expected:
            raise ValueError("Wrong IM4P type")
    start, stop = take(pos, 4)
    if stop > end:
        raise ValueError("Invalid IM4P payload size")
    return im4p[start:stop]


def decompress(blob, size, sha):
    decode = ctypes.CDLL("/usr/lib/libcompression.dylib").compression_decode_buffer
    decode.restype = ctypes.c_size_t
    decode.argtypes = [ctypes.c_void_p, ctypes.c_size_t, ctypes.c_void_p, ctypes.c_size_t, ctypes.c_void_p, ctypes.c_int]
    output = ctypes.create_string_buffer(size + 1)
    if decode(output, len(output), blob, len(blob), None, 0x801) != size:
        raise ValueError("Unexpected LZFSE data length")
    result = output[:size]
    if hashlib.sha256(result).hexdigest() != sha:
        raise ValueError("Unexpected unpacked Apple image")
    return result


def read_components(archive, manifest, directory):
    apple = directory / "inputs/apple"
    apple.mkdir(parents=True, exist_ok=True)

    def read(key):
        entry = manifest[key]
        data = archive.read(entry["Info"]["Path"])
        if hashlib.sha384(data).digest() != entry["Digest"]:
            raise ValueError(f"Incorrect IPSW component: {key}")
        return data

    for key in CACHES:
        (apple / Path(manifest[key]["Info"]["Path"]).name).write_bytes(read(key))
    (apple / "vma2_raw.img").write_bytes(decompress(payload(read("KernelCache"), b"krnl"), 81674240,
        "b9dd1cdf46a499b43fbd2a304ee0da2a2311bfbde5f7bc7bd1cf1e3b9c4b8142"))
    (apple / "DeviceTree.vma2macosap.bin").write_bytes(decompress(payload(read("DeviceTree"), b"dtre"), 61212,
        "c37e061292b2f9c21f5f30c735f0fa5702dd3dd8cd1606b3189e4dce50946903"))
    # AppOS is already a raw APFS image.
    (directory / "app.raw").write_bytes(read("Cryptex1,AppOS"))


def extract(archive, manifest, directory, key, name, sha, label):
    """Write one APFS image of the IPSW, unless a verified copy is there already."""
    out = directory / name
    if out.exists() and digest(out, f"Checking {label}") == sha:
        return
    member = directory / manifest[key]["Info"]["Path"]
    with archive.open(member.name) as src, member.open("wb") as target:
        progress.stream(f"Extracting {label}", src, archive.getinfo(member.name).file_size, target.write)
    decoded = member
    if member.suffix == ".aea":
        with progress.activity(f"Decoding {label}"):
            subprocess.run(["/opt/homebrew/bin/ipsw", "fw", "aea", member, "-o", directory], check=True)
        decoded = member.with_suffix("")
    if digest(decoded, f"Checking {label}") != sha:
        raise ValueError(f"Unexpected {key} payload")
    decoded.replace(out)
    member.unlink(missing_ok=True)


def unpack(ipsw, build, directory, *, intel):
    with zipfile.ZipFile(ipsw) as archive:
        with progress.activity("Reading Apple boot components and App cryptex"):
            manifest = identity(archive.read("BuildManifest.plist"), build)
            read_components(archive, manifest, directory)
        unpack_system(archive, manifest, directory)
        extract(archive, manifest, directory, "Cryptex1,SystemOS", "cryptex.raw", CRYPTEX, "system libraries")
        if intel:
            unpack_intel(archive, manifest, directory)


def unpack_system(archive, manifest, directory):
    extract(archive, manifest, directory, "OS", "system.raw", SYSTEM, "macOS")


def unpack_intel(archive, manifest, directory):
    extract(archive, manifest, directory, "Cryptex1,RosettaOS", "intel.raw", INTEL, "Intel system libraries")
