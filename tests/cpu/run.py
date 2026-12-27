"""Run CPU entry, the EL1 fast path and the emulated instructions on an emulated Cortex-A76, without Apple media."""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import os
import selectors
import time
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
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


with tempfile.TemporaryDirectory() as directory, ThreadPoolExecutor() as pool:
    for result in pool.map(lambda test: test(Path(directory)), (entry, fast_path, emulation, device_memory)):
        print(result)
