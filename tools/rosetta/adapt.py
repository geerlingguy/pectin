"""Adapt Apple's Rosetta 2 to the Cortex-A76.

Apple cores have a mode for x86 floating point that the Cortex-A76 lacks. The patch makes both translators,
the one for programs and the one that runs ahead of time, replace the instructions that need it, see hook.c.
Apple's translations of the system libraries still contain them, so the installer makes new ones.
"""
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
from pathlib import Path
import re
import shutil
import struct
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
RUNTIME, AOT = FILES = ("libexec/oah/libRosettaRuntime", "lib/libRosettaAot.dylib")
LINKS = ("runtime", "debugserver", "translate_tool")
PACKAGE = "RosettaUpdateAuto.pkg"
HELPER = "usr/libexec/rosetta/oahd-helper"

# emit_word, with None for the call that grows the buffer. The hook replaces the first instruction.
EMIT_WORD = [
    0xA9BE4FF4, 0xA9017BFD, 0x910043FD, 0xAA0103F4, 0xAA0003F3, 0xA940A408, 0x9100110A, 0xEB09015F,
    0x54000083, 0xAA1303E0, None, 0xF9400668, 0xF9400269, 0xB8286934, 0xF9400668, 0x91001108,
    0xF9000668, 0xA9417BFD, 0xA8C24FF4, 0xD65F03C0,
]


def hook(address, emit_word):
    # Rosetta keeps its thread state in x18.
    with tempfile.TemporaryDirectory() as directory:
        program = Path(directory) / "hook"
        subprocess.run(["aarch64-elf-gcc", "-Os", "-ffreestanding", "-mgeneral-regs-only", "-ffixed-x18",
                        "-fno-jump-tables", "-nostdlib", "-static", "-Wl,--build-id=none,-e,0", f"-Wl,-Ttext={address:#x}",
                        f"-Wl,--defsym=emit_word={emit_word:#x}", HERE / "hook.S", HERE / "hook.c", "-o", program], check=True)
        code = program.with_suffix(".bin")
        subprocess.run(["aarch64-elf-objcopy", "-O", "binary", "-j", ".text", program, code], check=True)
        return code.read_bytes()


def arm64_slice(data):
    if struct.unpack_from(">I", data)[0] != 0xCAFEBABE:
        return 0
    for i in range(struct.unpack_from(">I", data, 4)[0]):
        kind, _, offset, _, _ = struct.unpack_from(">5I", data, 8 + 20 * i)
        if kind == 0x0100000C:
            return offset
    raise ValueError("Rosetta has no arm64 code")


def text_segment(data, start):
    """The end of the last section and of the segment, both from the start of the slice."""
    magic, kind, _, _, count = struct.unpack_from("<5I", data, start)
    if (magic, kind) != (0xFEEDFACF, 0x0100000C):
        raise ValueError("Unexpected Rosetta file format")
    command = start + 32
    for _ in range(count):
        number, size = struct.unpack_from("<II", data, command)
        if number == 0x19 and data[command + 8:command + 24].rstrip(b"\0") == b"__TEXT":
            offset, length = struct.unpack_from("<QQ", data, command + 40)
            sections = struct.unpack_from("<I", data, command + 64)[0]
            ends = []
            for section in range(command + 72, command + 72 + 80 * sections, 80):
                section_size, section_offset = struct.unpack_from("<QI", data, section + 40)
                ends.append(section_offset + section_size)
            return max(ends), offset + length
        command += size
    raise ValueError("Rosetta has no __TEXT segment")


def patch(data):
    start = arm64_slice(data)
    sections_end, segment_end = text_segment(data, start)
    pattern = b"".join(rb"[\s\S]{3}[\x94-\x97]" if word is None else re.escape(struct.pack("<I", word)) for word in EMIT_WORD)
    found = [match.start() - start for match in re.finditer(pattern, data[:start + sections_end]) if match.start() >= start]
    if len(found) != 1 or found[0] % 4:
        raise ValueError("Unknown version of Rosetta")
    emit_word, address = found[0], (sections_end + 15) & ~15
    code = hook(address, emit_word)
    end = address + len(code)
    if end > segment_end or any(data[start + address:start + end]):
        raise ValueError("No room for the hook in this version of Rosetta")
    result = bytearray(data)
    result[start + address:start + end] = code
    struct.pack_into("<I", result, start + emit_word, 0x14000000 | (address - emit_word) >> 2)
    return bytes(result)


def translators(usr):
    """The two files that contain a translator, or none if they are missing."""
    files = [usr / name for name in FILES]
    return files if all(path.is_file() for path in files) else []


@contextmanager
def unpacked(package):
    """The /Library/Apple/usr folder in Apple's package, or an empty one without the package."""
    with tempfile.TemporaryDirectory() as directory:
        contents = Path(directory) / "contents"
        if package.is_file():
            subprocess.run(["pkgutil", "--expand-full", package, contents], check=True)
        yield contents / PACKAGE / "Payload/Library/Apple/usr"


def install(source, target):
    """Write a patched and signed copy of /Library/Apple/usr."""
    shutil.rmtree(target, ignore_errors=True)
    if not translators(source):
        return []
    for name in FILES:
        output = target / name
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_bytes(patch((source / name).read_bytes()))
        output.chmod(0o755)
        # libRosettaRuntime names no macOS version, so codesign on macOS 15 would put a SHA-1 signature first.
        # The kernel's trust cache takes the first one, but macOS uses SHA-256.
        subprocess.run(["codesign", "-f", "-s", "-", "--digest-algorithm=sha256", "--preserve-metadata=identifier", output], check=True, capture_output=True)
    for name in LINKS:
        (target / "libexec/oah" / name).symlink_to("/usr/libexec/rosetta/" + name)
    return translators(target)


@contextmanager
def mounted(image):
    with tempfile.TemporaryDirectory() as directory:
        subprocess.run(["hdiutil", "attach", "-quiet", "-readonly", "-nobrowse", "-noverify",
                        "-imagekey", "diskimage-class=CRawDiskImage", "-mountpoint", directory, image], check=True)
        try:
            yield Path(directory)
        finally:
            subprocess.run(["hdiutil", "detach", "-quiet", directory], check=True)


def copy(source, name, target, *options):
    """Copy a file or folder with APFS compression, which Apple's own copies use as well."""
    with subprocess.Popen(["tar", "-C", source, *options, "-cf", "-", name], stdout=subprocess.PIPE) as archive:
        subprocess.run(["tar", "-C", target, "--no-fflags", "--hfsCompression", "-xf", "-"], stdin=archive.stdout, check=True)
    if archive.returncode:
        raise ValueError(f"Could not copy {source / name}")


def copy_libraries(intel, target):
    """Copy the Intel system libraries without Apple's translations."""
    dyld = "System/Library/dyld"
    (target / dyld).mkdir(parents=True)
    with ThreadPoolExecutor(4) as pool:
        jobs = [pool.submit(copy, intel, ".", target, "--exclude", f"./{dyld}/*")]
        jobs += [pool.submit(copy, path.parent, path.name, target / dyld)
                 for path in (intel / dyld).glob("dyld_shared_cache_x86_64*")]
        for job in jobs:
            job.result()


def translate(dyld, system, usr, target):
    """Translate the x86_64 system libraries with the helper in macOS for the Pi and the patched translator in usr."""
    libraries = sorted(path for path in dyld.glob("dyld_shared_cache_x86_64*") if path.suffix not in (".atlas", ".map"))
    if not libraries:
        raise ValueError("Missing the Intel system libraries")
    target.mkdir()
    with tempfile.TemporaryDirectory(dir=target.parent) as directory, ThreadPoolExecutor(4) as pool:
        helper = Path(directory) / "oahd-helper"
        shutil.copyfile(system / HELPER, helper)
        shutil.copyfile(usr / AOT, helper.with_name("translator.dylib"))
        helper.chmod(0o755)
        for command in (["install_name_tool", "-change", "/Library/Apple/usr/" + AOT, "@executable_path/translator.dylib"],
                        ["codesign", "-f", "-s", "-"]):
            subprocess.run([*command, helper], check=True, capture_output=True)
        jobs = []
        for i, library in enumerate(libraries):
            translation = helper.with_name(f"aot_shared_cache.{i}")
            with library.open("rb") as source, translation.open("xb+") as output:
                files = (source.fileno(), output.fileno())
                subprocess.run([helper, *map(str, files)], pass_fds=files, check=True)
                output.seek(0)
                if output.read(8) != b"AotCache":
                    raise ValueError("Unexpected translation of the Intel system libraries")
            jobs.append(pool.submit(copy, translation.parent, translation.name, target))
        for job in jobs:
            job.result()
