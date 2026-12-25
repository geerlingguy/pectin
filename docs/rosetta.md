# Rosetta 2

pectin runs Intel (x86_64) apps with Apple’s Rosetta 2. The [installer](../tools/prepare/README.md) includes everything on drives of at least 64 GB, if Rosetta is installed on the Mac that prepares the drive. There is nothing to turn on.

Intel apps start and look as usual, but they run slower than native ones. Prefer the Apple silicon version of an app if there is one.

## How it works

The Cortex-A76 lacks several features of Apple’s cores that Rosetta relies on.

| Rosetta needs | pectin |
| --- | --- |
| Apple’s bits in AIDR_EL1, which the kernel checks before it starts an Intel program | The [EL2 shim](../kernel/shim/el2.c) answers with these bits. |
| Flag instructions (`CFINV`, `RMIF`, `SETF8`, `SETF16`) after most x86 arithmetic | If nothing reads the flags, the [EL1 shim](../kernel/translation/flag_sites.h) removes the instruction the first time it runs. Otherwise a [short exception path](../kernel/translation/fast_path.S) emulates it. |
| A processor mode for x86 floating-point rules (FEAT_AFP) | The build [adapts Rosetta](../tools/rosetta/adapt.py) so that it uses [a few ordinary instructions](../tools/rosetta/hook.c) instead of each one that depends on this mode. Rare cases, such as results that are not a number, go to the [EL1 shim](../kernel/translation/x86_float.h). |
| Rounding and comparison instructions (`FRINT32Z`, `FRINT64Z`, `AXFLAG` and similar) for floating point | The adapted Rosetta replaces them in the same way. |
| A processor mode for the stricter x86 memory order | All Intel threads run on one CPU core, so they can’t see each other’s reordering. |
| Apple’s AFPCR_EL0 register | Reads return 0 and writes are ignored. |

Native apps are unaffected.

**Adapted Rosetta.** pectin contains no Apple software. The build copies Rosetta from your Mac’s `/Library/Apple/usr`, adapts and signs the copy, and adds its signature to the kernel’s trust cache. Your Mac’s own copy stays as it is. The kernel and the adapted copy belong together, like the kernel and `PectinMetal.bundle`.

**System libraries.** Apple ships the Intel system libraries with a finished translation. That translation depends on Apple’s floating-point mode, so `sinf` or `log` would return wrong numbers. The installer replaces it with one made by the adapted Rosetta.

**Metal.** An Intel app needs an Intel version of the graphics driver. If Rosetta is installed on the Mac, the build adds one to `PectinMetal`, together with [the parts of LLVM](../third_party/llvm/build.sh) that compile shaders. The first build takes about a minute longer on a fast Mac.

**Signature checks.** AMFI expects the translation of an Apple program to be in Apple’s own trust cache. Adapted translations can’t be, so [one check](../kernel/translation/el1.py) in `supplementalVnodeCheckSignature` is off. Rosetta’s helper still signs every translation, and AMFI still verifies that signature.

## Speed

Measured on a Pi 5 with 8 GB. Each job gave the same result both ways.

| Job | Native | Intel |
| --- | --- | --- |
| `gzip`, 19 MB of text | 1.3 s | 2.4 s |
| `bzip2`, 19 MB of text | 1.9 s | 11 s |
| `sqlite3`, 100,000 rows | 0.3 s | 2.5 s |
| `perl`, sorting and math | 0.2 s | 2.8 s |

A window with an animated layer reaches the display’s full refresh rate. The GPU runs shaders at full speed, but the app and the driver prepare each frame through Rosetta. These tests ran at 75 Hz in a window of 960 × 600 points.

| Metal test | Native | Intel |
| --- | --- | --- |
| 400 objects, one draw each | 75 fps | 58 fps |
| SpriteKit, 200 sprites | 72 fps | 48 fps |
| Core Image, six filters on 1024 × 768 | 450 images/s | 308 images/s |

## Existing installations

1. Install Rosetta on your Mac with `softwareupdate --install-rosetta`, if it isn’t there yet.
2. Build pectin and [update the installation](runtime.md#updating-an-existing-installation), including `Library/Apple/usr`.
3. Prepare the Intel system libraries on the Mac. The folder takes about 5.5 GB.

   ```sh
   python3 -B tools/rosetta/libraries.py UniversalMac_27.2.1_26B131_Restore.ipsw Rosetta
   ```

4. Copy the `Rosetta` folder to the Pi. In Terminal on the Pi, put it into place and restart.

   ```sh
   sudo ditto Rosetta /System/Volumes/Preboot/Cryptexes/Rosetta
   sudo chown -R root:wheel /System/Volumes/Preboot/Cryptexes/Rosetta
   ```

Prepare the folder again when a pectin update changes the adapted Rosetta. Don’t leave out the `aot_shared_cache` files. macOS would then translate the libraries on the Pi for over ten minutes, and Intel programs can’t load the result.

## Limits

- **One CPU core.** All Intel programs share one core. A single program with many threads doesn’t get faster with more cores.
- **Slow first Metal start.** Rosetta translates the driver when the first Intel app uses Metal. That took 24 seconds right after a restart. macOS keeps the result until the next driver update.
- **No HEVC hardware decoding** in Intel apps.
- **AVX is hidden**, as on a Mac. Start a program with `ROSETTA_ADVERTISE_AVX=1` in its environment to offer AVX, AVX2 and FMA.
- **Rare floating-point differences.** Vector instructions such as `addpd` and `minps` follow Arm rules for NaN. `rcpss` and `rsqrtss` are less precise than on Apple’s cores. The flush-to-zero and denormals-are-zero settings are ignored.
- **Parity and adjust flags.** The parity flag is right after a floating-point comparison, which is where compilers use it. After integer arithmetic and x87 comparisons with NaN it is wrong, and the adjust flag always reads as 0.
- **No Rosetta for Linux virtual machines.**
