"""Run CPU entry, the EL1 fast path and the emulated instructions on an emulated Cortex-A76, without Apple media."""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import os
import selectors
import time
import subprocess
import sys
import tempfile

root = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(root))
from kernel.image import keep_panic_log

shim = root / "kernel/shim"
translation = root / "kernel/translation"
tests = root / "tests/cpu"
compiler = ["aarch64-elf-gcc", "-ffreestanding", "-nostdlib", "-mcpu=cortex-a76", "-mgeneral-regs-only"]


def run(image, machine, expected, seconds, *options):
    command = ["qemu-system-aarch64", "-machine", machine, "-cpu", "cortex-a76",
               "-nodefaults", "-display", "none", "-serial", "stdio", "-nic", "none", "-kernel", image, *options]
    with subprocess.Popen(command, stdout=subprocess.PIPE) as vm, selectors.DefaultSelector() as poll:
        try:
            poll.register(vm.stdout, selectors.EVENT_READ)
            deadline = time.monotonic() + seconds
            line = b""
            while b"\n" not in line:
                if not poll.select(max(0, deadline - time.monotonic())):
                    raise TimeoutError(f"Incomplete result: {line!r}")
                chunk = os.read(vm.stdout.fileno(), 128)
                if not chunk or len(line) > 256:
                    raise RuntimeError(f"Unexpected console: {line!r}")
                line += chunk
            if line != expected:
                raise RuntimeError(line)
            return line.decode().strip()
        finally:
            vm.terminate()
            vm.wait(timeout=3)


def entry(work):
    image = work / "entry.elf"
    build = [*compiler, "-Os", "-I", shim, "-T", shim / "resident.ld",
             "-Wl,--defsym=resident_base=0x40080000,-e,test_entry",
             shim / "cpu.S", tests / "entry.S", tests / "handlers.c", "-o", image]
    small = subprocess.run([*build, "-Wl,--defsym=resident_bytes=2048"], capture_output=True)
    if not small.returncode or b"resident" not in small.stderr:
        raise RuntimeError("The linker did not reject an undersized reservation")
    subprocess.run([*build, "-Wl,--defsym=resident_bytes=65536"], check=True)
    return run(image, "virt,virtualization=on", b"PASS CPU entry and frame\n", 5)


def fast_path(work):
    image = work / "fast_path.elf"
    subprocess.run([*compiler, "-O2", "-Wall", "-Wextra", "-Werror", "-ffixed-x18", "-mstrict-align",
                    "-I", translation, "-Wl,-Ttext=0x40080000,--no-warn-rwx-segments", tests / "fast_path_entry.S",
                    tests / "fast_path.c", translation / "fast_path.S", translation / "x86_float.S",
                    "-o", image], check=True)
    return run(image, "virt", b"PASS fast path for undefined instructions\n", 30)


def emulation(work):
    image = work / "emulation.elf"
    subprocess.run([*compiler, "-Os", "-Wall", "-Wextra", "-Werror", "-ffixed-x18", "-mstrict-align", "-fno-pic",
                    "-I", translation, "-Wl,-Ttext=0x40080000,--no-warn-rwx-segments", tests / "emulation_entry.S",
                    tests / "emulation.c", translation / "el1_shim.c", translation / "float_path.c",
                    translation / "x86_float.S", translation / "complex_float.S", translation / "unaligned.S",
                    "-o", image], check=True)
    return run(image, "virt", b"PASS unaligned atomics and runs of complex instructions\n", 120, "-smp", "4")


def device_memory(work):
    image = work / "device_memory.elf"
    subprocess.run([*compiler, "-O2", "-Wall", "-Wextra", "-ffixed-x18", "-mstrict-align",
                    "-I", translation, "-Wl,-Ttext=0x40080000,--no-warn-rwx-segments,-e,test_entry",
                    tests / "device_memory.c", translation / "float_path.c", translation / "x86_float.S",
                    translation / "complex_float.S", "-o", image], check=True)
    return run(image, "virt", b"PASS emulated access to device memory\n", 10)


def panic_log(work):
    image, source = work / "panic_log.elf", work / "keep.S"
    source.write_text(keep_panic_log(0x48200004, 0x4820002c, 0x42d00000, 0x100000))
    subprocess.run([*compiler, "-I", work, "-Wl,-Ttext=0x40080000,--no-warn-rwx-segments", tests / "panic_log.S",
                    "-o", image], check=True)
    return run(image, "virt", b"PASS panic log kept once\n", 10, "-m", "1G")


def sleep(work):
    image, guest = work / "shim.elf", work / "guest.elf"
    subprocess.run([*compiler, "-Os", "-Wall", "-Wextra", "-Werror", "-DTARGET_PI5", "-DGICD_BASE=0x08000000",
                    "-DGICC_BASE=0x08010000", "-DPOWER_BASE=0x5f000000", "-DCORE_AFFINITY_SHIFT=0", "-T", shim / "resident.ld",
                    "-Wl,--defsym=resident_base=0x40080000,--defsym=resident_bytes=65536",
                    shim / "cpu.S", shim / "el2.c", "-o", image], check=True)
    # KERNEL_ENTRY_PA of the shim
    subprocess.run([*compiler, "-O2", "-Wall", "-Wextra", "-Werror", "-mstrict-align", "-I", shim,
                    "-Wl,--section-start=.entry=0x45ed0480,-Ttext=0x45ed1000,--no-warn-rwx-segments",
                    tests / "sleep.c", "-o", guest], check=True)
    return run(image, "virt,virtualization=on,gic-version=2", b"PASS core off, suspend and wake\n", 20,
               "-smp", "4", "-m", "512", "-device", f"loader,file={guest}")


with tempfile.TemporaryDirectory() as directory, ThreadPoolExecutor() as pool:
    for result in pool.map(lambda test: test(Path(directory)), (entry, fast_path, emulation, device_memory, panic_log, sleep)):
        print(result)
