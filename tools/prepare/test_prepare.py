import hashlib
import io
import json
import progress
from pathlib import Path
import plistlib
import shutil
import struct
import subprocess
import tempfile
import unittest
from unittest.mock import patch
from uuid import uuid4, UUID
import zipfile
from zlib import crc32

import apfs
import layout
import prepare
import restore
import sources
from rosetta import adapt

ROSETTA = prepare.ROOT / "inputs/apple" / adapt.PACKAGE


class Tests(unittest.TestCase):
    def universal_boot(self, root):
        boot = root / "BOOT"
        (boot / "overlays").mkdir(parents=True)
        (boot / "config.txt").write_bytes((prepare.ROOT / "config/config.txt").read_bytes())
        for name in ("armstub8-2712.bin", "bcm2712-rpi-500.dtb", "bcm2712-rpi-5-b.dtb",
                     "bcm2712d0-rpi-5-b.dtb", "bcm2712-rpi-cm5-cm5io.dtb", "bcm2712-rpi-cm5l-cm5io.dtb",
                     "overlays/bcm2712d0.dtbo", "overlays/dwc2.dtbo"):
            (boot / name).write_bytes(b"fixture")
        return boot

    def test_universal_runtime_requires_every_device_tree(self):
        with tempfile.TemporaryDirectory() as tmp:
            boot = self.universal_boot(Path(tmp))
            prepare.verify_boot_files(boot)
            for tree in sorted(boot.rglob("*.dtb*")):
                with self.subTest(tree=tree.name):
                    tree.unlink()
                    with self.assertRaisesRegex(ValueError, tree.name):
                        prepare.verify_boot_files(boot)
                    tree.touch()
                    with self.assertRaisesRegex(ValueError, tree.name):
                        prepare.verify_boot_files(boot)
                    tree.write_bytes(b"fixture")

    def test_prebuilt_runtime_requires_license_resource(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self.universal_boot(root)
            (root / "installer.json").write_text(json.dumps(prepare.receipt(root, "26B131")))
            with self.assertRaisesRegex(ValueError, "Missing or outdated notices"):
                prepare.verify(root, "26B131")

    def test_stream_progress(self):
        data = bytes((4 << 20) + 1)
        out = io.BytesIO()
        with patch("progress.display") as display, patch("progress.time.monotonic", side_effect=[0, 12, 13]):
            progress.stream("Extracting", io.BytesIO(data), len(data), out.write)
        self.assertEqual(out.getvalue(), data)
        self.assertIn("ETA", display.call_args_list[1].args[0])
        self.assertIn("100%", display.call_args.args[0])
        with patch("progress.display"), self.assertRaises(ValueError):
            progress.stream("Extracting", io.BytesIO(b"short"), 100, out.write)

    def test_map(self):
        for size in (layout.MIN_DRIVE, 123_060_879_360, 64 << 30, 512_110_190_592, 4_000_000_000_000):
            root = uuid4()
            start, end, parts = layout.partition_map(size, root)
            self.assertEqual(start[510:512], b"\x55\xaa")
            self.assertEqual(start[1024:], end[:-512])
            for head in [start[512:1024], end[-512:]]:
                self.assertEqual(head[:8], b"EFI PART")
                crc = struct.unpack_from("<I", head, 16)[0]
                head[16:20] = bytes(4)
                self.assertEqual(crc, crc32(head[:92]))
                self.assertEqual(crc32(start[1024:]), struct.unpack_from("<I", head, 88)[0])
            self.assertEqual([p[0] for p in parts], [layout.STORE, layout.EFI, layout.APFS, layout.ISC])
            self.assertEqual(UUID(bytes_le=bytes(start[1296:1312])), root)
            self.assertEqual(UUID(bytes_le=bytes(start[1424:1440])), parts[3][4])
            self.assertTrue(all(p[2] % 4096 == 0 and p[2] < p[3] for p in parts))
            self.assertTrue(all(a[3] == b[2] for a, b in zip(parts[:3], parts[1:4])))
            self.assertEqual(parts[3][3] - parts[3][2], 2 << 30)
            self.assertEqual(UUID(bytes_le=bytes(start[1408:1424])), UUID(layout.ISC))
            last_usable = struct.unpack_from("<Q", start, 512 + 48)[0]
            self.assertEqual((last_usable + 1) * 512, size - len(end))
            gap = size - len(end) - parts[-1][3]
            self.assertGreaterEqual(gap, 0)
            self.assertLess(gap, 1 << 20)
        for bad in [4 << 30, layout.MIN_DRIVE - 512, layout.MIN_DRIVE + 1]:
            with self.assertRaises(ValueError):
                layout.partition_map(bad, uuid4())

    def test_reject_wrong_media(self):
        with self.assertRaises(ValueError):
            restore.identity(b"untrusted", "26B131")
        with self.assertRaises(ValueError):
            restore.payload(b"wrong", b"rdsk")

    def test_app_cryptex_uses_manifest_digest(self):
        with tempfile.TemporaryDirectory() as d, zipfile.ZipFile(io.BytesIO(), "w") as archive:
            manifest = {}
            for key in [*restore.CACHES, "KernelCache", "DeviceTree", "Cryptex1,AppOS"]:
                path = f"component-{len(manifest)}"
                archive.writestr(path, key.encode())
                manifest[key] = {"Info": {"Path": path}, "Digest": hashlib.sha384(key.encode()).digest()}
            image = Path(d) / "app.raw"
            with patch.object(restore, "payload"), patch.object(restore, "decompress", return_value=b"fixture"):
                restore.read_components(archive, manifest, Path(d))
                self.assertEqual(image.read_bytes(), b"Cryptex1,AppOS")
                manifest["Cryptex1,AppOS"]["Digest"] = bytes(48)
                with self.assertRaisesRegex(ValueError, "Incorrect IPSW component: Cryptex1,AppOS"):
                    restore.read_components(archive, manifest, Path(d))

    def test_install_metal(self):
        source = Path(__file__).with_name("install.sh").read_text()
        start = source.index('notice "Installing macOS Data and Metal"')
        section = source[start:source.index("\nnotice ", start)]
        script = "notice() { :; }\nchown() { :; }\nsystem=System data=Data\n" + section
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            types = "System/Library/CoreServices/CoreTypes.bundle/Contents/Library"
            (root / "System/System/Library/Templates/Data" / types / "Apple.bundle").mkdir(parents=True)
            (root / "Data").mkdir()
            binary = root / "PectinMetal.bundle/Contents/MacOS/PectinMetal"
            binary.parent.mkdir(parents=True)
            shutil.copy("/usr/bin/true", binary)
            (root / "PectinMetal.bundle/Contents/Info.plist").write_bytes(plistlib.dumps({
                "CFBundleExecutable": "PectinMetal", "CFBundleIdentifier": "test.Metal", "CFBundlePackageType": "BNDL"
            }))
            subprocess.run(["codesign", "--force", "--sign", "-", root / "PectinMetal.bundle"], check=True)
            shutil.copytree(prepare.ROOT / "platform/PectinTypes.bundle", root / "PectinTypes.bundle")
            command = ["/bin/sh", "-eu", "-c", script]
            subprocess.run(command, cwd=root, check=True)
            pictures = root / "Data" / types / "PectinTypes.bundle/Contents"
            for item in plistlib.loads((pictures / "Info.plist").read_bytes())["UTExportedTypeDeclarations"]:
                icon = pictures / "Resources" / item["UTTypeIcons"]["UTTypeIconFile"]
                self.assertEqual(icon.read_bytes()[:4], b"icns")
                self.assertEqual(icon.stat().st_mode & 0o777, 0o644)
            link = (root / "Data/Library/GPUBundles" / binary.relative_to(root)).readlink()
            self.assertEqual(link.parts[:-4], ("/", *Path(types).parts))
            driver = root / "Data" / link.relative_to("/")
            self.assertEqual(driver.read_bytes(), binary.read_bytes())
            self.assertEqual(driver.stat().st_mode & 0o777, 0o755)
            self.assertTrue((root / "Data" / types / "Apple.bundle").is_dir())
            shutil.rmtree(root / "Data")
            (root / "Data").mkdir()
            binary.write_bytes(b"damaged")
            with self.assertRaises(subprocess.CalledProcessError):
                subprocess.run(command, cwd=root, check=True, capture_output=True)

    def test_install_cryptexes(self):
        source = Path(__file__).with_name("install.sh").read_text()
        start = source.index('mkdir -p "$preboot/Cryptexes/OS"')
        section = source[start:source.index("\nnotice ", start)]
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            script = "system=. data=. preboot=System/Volumes/Preboot libraries=Libraries apps=Apps\n" + section
            cache = Path("System/Library/dyld/dyld_shared_cache_arm64e")
            agent = Path("System/Library/LaunchAgents/com.apple.Safari.History.plist")
            for path in [root / "Libraries" / cache, root / "Apps" / agent]:
                path.parent.mkdir(parents=True)
                path.write_bytes(b"fixture")
            app = root / "Apps/System/Applications/Safari.app"
            binary = app / "Contents/MacOS/Safari"
            binary.parent.mkdir(parents=True)
            shutil.copy("/usr/bin/true", binary)
            (app / "Contents/Info.plist").write_bytes(plistlib.dumps({
                "CFBundleExecutable": "Safari", "CFBundleIdentifier": "test.Safari", "CFBundlePackageType": "APPL"
            }))
            subprocess.run(["codesign", "--force", "--sign", "-", app], check=True)
            link = root / "Applications/Safari.app"
            link.parent.mkdir()
            link.symlink_to("../System/Cryptexes/App/System/Applications/Safari.app")
            apps = root / "System/Cryptexes/App"
            apps.parent.mkdir(parents=True)
            apps.symlink_to("../../System/Volumes/Preboot/Cryptexes/App")
            self.assertFalse(link.exists())
            command = ["/bin/sh", "-eu", "-c", script]
            subprocess.run(command, cwd=root, check=True)
            self.assertEqual((link / "Contents/MacOS/Safari").read_bytes(), binary.read_bytes())
            self.assertEqual((apps / agent).read_bytes(), b"fixture")
            self.assertEqual((root / "System/Volumes/Preboot/Cryptexes/OS" / cache).read_bytes(), b"fixture")
            shutil.rmtree(root / "System/Volumes/Preboot/Cryptexes")
            binary.unlink()
            with self.assertRaises(subprocess.CalledProcessError):
                subprocess.run(command, cwd=root, check=True)

    def test_install_rosetta(self):
        source = Path(__file__).with_name("install.sh").read_text()
        start = source.index('if [ "$#" = 12 ]; then')
        section = source[start:source.index("\nfi\n", start) + 4]
        script = "notice() { :; }\nchown() { echo \"$@\" >> owners; }\ndata=Data preboot=Preboot intel=Intel\n" + section
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            caches = Path("System/Library/dyld")
            for path, text in {
                f"Intel/{caches}/dyld_shared_cache_x86_64": "libraries", f"Intel/{caches}/aot_shared_cache.0": "Apple",
                f"Intel/{caches}/aot_shared_cache.1": "Apple", "Intel/usr/lib/test.dylib": "library",
                "translations/aot_shared_cache.0": "adapted",
            }.items():
                (root / path).parent.mkdir(parents=True, exist_ok=True)
                (root / path).write_text(text)
            for name in adapt.FILES:
                file = root / "rosetta" / name
                file.parent.mkdir(parents=True)
                shutil.copy("/usr/bin/true", file)
                subprocess.run(["codesign", "-f", "-s", "-", file], check=True, capture_output=True)
            (root / "rosetta/libexec/oah/runtime").symlink_to("/usr/libexec/rosetta/runtime")
            (root / "Data").mkdir()
            (root / "Preboot").mkdir()
            subprocess.run(["/bin/sh", "-eu", "-c", script, "install", *map(str, range(12))], cwd=root, check=True)
            rosetta = root / "Preboot/Cryptexes/Rosetta"
            self.assertEqual({p.name: p.read_text() for p in (rosetta / caches).iterdir()},
                             {"dyld_shared_cache_x86_64": "libraries", "aot_shared_cache.0": "adapted"})
            self.assertEqual((rosetta / "usr/lib/test.dylib").read_text(), "library")
            self.assertEqual((rosetta / caches / "aot_shared_cache.0").stat().st_mode & 0o777, 0o755)
            owners = (root / "owners").read_text()
            self.assertNotRegex(owners, r"(^|\s)(translations|rosetta)")
            self.assertIn(f"{rosetta.relative_to(root) / caches}/aot_shared_cache.0", owners)
            usr = root / "Data/Library/Apple/usr"
            self.assertEqual(len(adapt.translators(usr)), 2)
            self.assertTrue((usr / "libexec/oah/runtime").is_symlink())
            shutil.rmtree(root / "Preboot/Cryptexes")
            subprocess.run(["/bin/sh", "-eu", "-c", script, "install", *map(str, range(10))], cwd=root, check=True)
            self.assertFalse((root / "Preboot/Cryptexes").exists())

    @unittest.skipUnless(ROSETTA.is_file(), "Rosetta is not downloaded")
    def test_rosetta_has_only_a_sha256_signature(self):
        with tempfile.TemporaryDirectory() as tmp, adapt.unpacked(ROSETTA) as usr:
            for path in adapt.install(usr, Path(tmp) / "usr"):
                text = subprocess.run(["codesign", "-dvvv", path], check=True, capture_output=True, text=True).stderr
                self.assertIn("\nHash choices=sha256\n", text)

    def test_intel_apps_need_a_matching_runtime(self):
        with tempfile.TemporaryDirectory() as tmp:
            command = ["prepare.py", "--build", "26B131", "--ipsw", tmp, "--work", tmp, "--intel-apps", "--runtime", tmp]
            with patch.object(prepare.sys, "argv", command), self.assertRaisesRegex(ValueError, "does not support Intel apps"):
                prepare.main()

    def test_rosetta_is_only_there_if_wanted(self):
        with tempfile.TemporaryDirectory() as tmp:
            package = Path(tmp) / "apple" / adapt.PACKAGE
            package.parent.mkdir()
            (Path(tmp) / "pydeps").mkdir()
            (Path(tmp) / "pydeps/.ready").touch()
            for intel in (True, False):
                package.touch()
                with patch.object(sources, "fetch") as fetch:
                    sources.runtime(Path(tmp), intel=intel)
                self.assertEqual(package in [call.args[0] for call in fetch.call_args_list], intel)
                self.assertEqual(package.exists(), intel)
        self.assertNotEqual(prepare.source_key("26B131", True), prepare.source_key("26B131", False))

    def test_rosetta_is_optional(self):
        with tempfile.TemporaryDirectory() as tmp:
            runtime = Path(tmp) / "runtime"
            (runtime / "BOOT").mkdir(parents=True)
            shutil.copy(prepare.ROOT / "config/config.txt", runtime / "BOOT")
            (runtime / "Library/GPUBundles/PectinMetal.bundle").mkdir(parents=True)
            usr = runtime / "Library/Apple/usr"
            for name in adapt.FILES:
                (usr / name).parent.mkdir(parents=True)
                (usr / name).write_bytes(b"translator")
            self.assertEqual({p for p in prepare.receipt(runtime, "26B131")["sha256"] if p.startswith("Library/Apple")},
                             {"Library/Apple/usr/" + name for name in adapt.FILES})
            for intel in (False, True):
                work = Path(tmp) / str(intel)
                work.mkdir()
                with patch.object(layout, "volume"), patch.object(layout.apfs, "iboot"), \
                     patch.object(layout, "rosetta", side_effect=InterruptedError) as rosetta, \
                     patch.object(layout.apfs, "system", side_effect=InterruptedError):
                    with self.assertRaises(InterruptedError):
                        layout.assemble(work, None, runtime, 64_000_000_000, None, intel=intel)
                self.assertEqual(rosetta.call_count, intel)

    def test_installed_boot_files(self):
        with tempfile.TemporaryDirectory() as tmp:
            runtime = Path(tmp) / "runtime"
            (runtime / "BOOT").mkdir(parents=True)
            config = (prepare.ROOT / "config/config.txt").read_bytes()
            (runtime / "BOOT/config.txt").write_bytes(config)
            roots = set()
            for drive in ("first", "second"):
                work = Path(tmp) / drive
                work.mkdir()
                with patch.object(layout, "partition_map", wraps=layout.partition_map) as partition_map, \
                     patch.object(layout, "volume", side_effect=InterruptedError):
                    with self.assertRaises(InterruptedError):
                        layout.assemble(work, None, runtime, 32_000_000_000, None)
                root = partition_map.call_args.args[1]
                roots.add(root)
                self.assertEqual((work / "boot/config.txt").read_bytes(), config)
                self.assertEqual((work / "boot/cmdline.txt").read_text(),
                                 f"console=serial0,115200 quiet root=PARTUUID={str(root).upper()} modules-load=snd-dummy\n")
                self.assertTrue((work / "boot/.metadata_never_index").is_file())
                self.assertEqual((work / "boot/nvram.bin").read_bytes(), layout.empty_banks())
            self.assertEqual(len(roots), 2)
            self.assertFalse((runtime / "BOOT/cmdline.txt").exists())

    def test_boot_command_template(self):
        root = uuid4()
        option = "root=PARTUUID={root_uuid}"
        for extra in ("", " console=serial0,115200", " console=serial0,115200 quiet"):
            self.assertEqual(layout.boot_command(option + extra, root),
                             f"root=PARTUUID={str(root).upper()}" + extra)
        for bad in ("", "quiet", "root=PARTUUID=" + str(uuid4()), option + " root=other",
                    option + " " + option, option + "\nquiet", option + "\0", "extra={root_uuid} " + option):
            with self.subTest(template=bad), self.assertRaisesRegex(ValueError, "config/cmdline.txt"):
                layout.boot_command(bad, root)

    def test_universal_boot_settings(self):
        profile = (prepare.ROOT / "config/config.txt").read_text().splitlines()
        boards = ("[board-type=0x17]", "[pi500]", "[cm5]")
        common = ["kernel=kernel_2712.img", "kernel_address=0x80000", "initramfs nvram.bin 0x08000000", "uart_2ndstage=0",
                  "framebuffer_depth=32", "framebuffer_ignore_alpha=1",
                  "pciex4_reset=0", "dtparam=pciex1", "pciex1_reset=0"]
        for board in boards:
            with self.subTest(board=board):
                active, settings = True, []
                for line in profile:
                    if line.startswith("["):
                        self.assertIn(line, ("[all]", *boards))
                        active = line in ("[all]", board)
                    elif line and not line.startswith("#") and active:
                        settings.append(line)
                expected = common.copy()
                if board == "[board-type=0x17]":
                    expected.extend(["dtparam=uart0=on", "dtparam=i2c_arm=on", "dtparam=spi=on"])
                if board == "[cm5]":
                    expected.append("dtoverlay=dwc2,dr_mode=host")
                self.assertCountEqual(settings, expected)

    def test_reject_old_or_disk_specific_runtime(self):
        with tempfile.TemporaryDirectory() as d:
            runtime = Path(d)
            boot = runtime / "BOOT"
            boot.mkdir()
            (boot / "config.txt").write_bytes((prepare.ROOT / "config/config.txt").read_bytes())
            receipt = prepare.receipt(runtime, "26B131")
            self.assertEqual(receipt["format"], 5)
            previous = dict(receipt, format=4)
            (runtime / "installer.json").write_text(json.dumps(previous))
            with self.assertRaisesRegex(ValueError, "Rebuild"):
                prepare.verify(runtime, "26B131")
            (runtime / "installer.json").write_text(json.dumps(dict(receipt, board="pi500")))
            with self.assertRaisesRegex(ValueError, "universal installer"):
                prepare.verify(runtime, "26B131")
            (boot / "cmdline.txt").write_text("root=PARTUUID=" + str(uuid4()))
            (runtime / "installer.json").write_text(json.dumps(prepare.receipt(runtime, "26B131")))
            with self.assertRaisesRegex(ValueError, "particular disk"):
                prepare.verify(runtime, "26B131")

    def test_volume_group_on_reattached_clone(self):
        size = 252836839424
        group = str(uuid4())
        uuids = {role: str(uuid4()) for role in ("System", "Preboot", "VM", "Data")}

        def verify(ref, expected=None, **data_overrides):
            volumes = [dict(DeviceIdentifier=f"{ref}s{i}", Roles=[role], APFSVolumeUUID=uid)
                       for i, (role, uid) in enumerate(uuids.items(), 1)]
            item = dict(ContainerReference=ref, CapacityCeiling=size, Volumes=volumes)

            def disk(command, option, device):
                # listVolumeGroups can mix disk19's members into disk21's report.
                self.assertEqual((command, option), ("info", "-plist"))
                self.assertIn(device, (ref + "s1", ref + "s4"))
                role = "System" if device == ref + "s1" else "Data"
                info = dict(DeviceIdentifier=device, APFSContainerReference=ref,
                            DiskUUID=uuids[role], APFSVolumeGroupID=group)
                if role == "Data":
                    info.update(data_overrides)
                return plistlib.dumps(info)

            with patch.object(apfs, "disk", side_effect=disk):
                return apfs.check_group(item, size, expected)

        _, identity = verify("disk20")
        volumes, reopened = verify("disk21", identity)
        self.assertEqual(reopened, identity)
        self.assertEqual([v["DeviceIdentifier"] for v in volumes], ["disk21s1", "disk21s4", "disk21s2"])
        for field, value in [("APFSContainerReference", "disk19"), ("DeviceIdentifier", "disk19s4"),
                             ("DiskUUID", str(uuid4())), ("APFSVolumeGroupID", str(uuid4())),
                             ("APFSVolumeGroupID", ""), ("APFSVolumeGroupID", str(UUID(int=0)))]:
            with self.subTest(field=field, value=value), self.assertRaises(ValueError):
                verify("disk21", identity, **{field: value})
        uuids["Data"] = str(uuid4())
        with self.assertRaisesRegex(ValueError, "changed after installation"):
            verify("disk21", identity)

    def test_container_uuid(self):
        def superblock(uid):
            block = bytearray(4096)
            struct.pack_into("<4sI", block, 32, b"NXSB", 4096)
            block[0x48:0x58] = uid.bytes
            struct.pack_into("<I", block, 0x68, 4)
            struct.pack_into("<Q", block, 0x70, 2)
            block[:8] = apfs.checksum(block)
            return block

        source = uuid4()
        good, other, mapping = superblock(source), superblock(uuid4()), bytes([1]) * 4096
        damaged = bytearray(good)
        damaged[200] ^= 1
        scattered = bytearray(good)
        struct.pack_into("<I", scattered, 0x68, 1 << 31 | 4)
        scattered[:8] = apfs.checksum(scattered)
        # Block 1 is outside the descriptor area, like the copies left behind when a container is resized.
        original = good + good + mapping + good + mapping + good
        with tempfile.TemporaryDirectory() as d:
            image = Path(d) / "macos.raw"
            for blocks in (good + good + mapping + good + mapping + damaged,
                           good + good + mapping + good + mapping + other,
                           damaged + original[4096:], scattered + original[4096:],
                           good + good + mapping * 4, mapping + original[4096:]):
                image.write_bytes(blocks)
                with self.assertRaises(ValueError):
                    apfs.assign_container(image)
                self.assertEqual(image.read_bytes(), blocks)
            link = Path(d) / "link.raw"
            link.symlink_to(image)
            with self.assertRaises(ValueError):
                apfs.assign_container(link)
            identities = {source}
            for _ in range(2):
                image.write_bytes(original)
                identity = apfs.assign_container(image)
                identities.add(identity)
                updated = image.read_bytes()
                for i in range(6):
                    block = updated[i*4096:(i+1)*4096]
                    if i in (0, 3, 5):
                        self.assertEqual(block[0x48:0x58], identity.bytes)
                        self.assertEqual(block[:8], apfs.checksum(block))
                        self.assertEqual(block[8:0x48] + block[0x58:], good[8:0x48] + good[0x58:])
                    else:
                        self.assertEqual(block, original[i*4096:(i+1)*4096])
            self.assertEqual(len(identities), 3)

    def test_detached_role_change(self):
        with tempfile.TemporaryDirectory() as d:
            image = Path(d) / "isc.raw"
            header, block = bytearray(4096), bytearray(4096)
            struct.pack_into("<4sI", header, 32, b"NXSB", 4096)
            uid = uuid4()
            block[32:36] = b"APSB"
            block[0xf0:0x100] = uid.bytes
            block[0x2c0:0x2c5] = b"xART" + bytes(1)
            block[:8] = apfs.checksum(block)
            damaged = bytearray(block)
            damaged[200] ^= 1
            image.write_bytes(header + block + damaged)
            for identity in (uid, uuid4()):
                with self.assertRaises(ValueError):
                    apfs.assign_xart(image, identity)
                self.assertEqual(image.read_bytes(), header + block + damaged)
            image.write_bytes(header + block * 2)
            apfs.assign_xart(image, uid)
            for offset in (4096, 8192):
                updated = image.read_bytes()[offset:offset+4096]
                self.assertEqual(struct.unpack_from("<H", updated, 0x3c4)[0], 256)
                self.assertEqual(updated[:8], apfs.checksum(updated))

    def test_sparse_plan(self):
        with tempfile.TemporaryDirectory() as d:
            image = Path(d) / "store.raw"
            with image.open("wb") as file:
                file.write(b"A" * 4096)
                file.seek(64 << 20)
                file.write(b"B" * 4096)
                file.truncate(128 << 20)
            ranges = list(apfs.extents(image, 512))
            self.assertEqual(len(ranges), 2)
            for entry in ranges:
                self.assertEqual(entry["sourceSize"], 128 << 20)
                self.assertEqual(entry["offset"], 512 + entry["skip"])
            self.assertLess(sum(r["length"] for r in ranges), 48 << 20)

    def test_account(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "user"
            for bad in ["root", "../other", "x;echo", ""]:
                with self.assertRaises(ValueError):
                    layout.account(bad, path)
            with patch("getpass.getpass", return_value="sample hidden password"):
                layout.account("testuser", path)
            self.assertNotIn(b"sample hidden password", path.read_bytes())
            user = plistlib.loads(path.read_bytes())
            self.assertEqual(user["home"], ["/Users/testuser"])
            self.assertIn("SALTED-SHA512-PBKDF2", plistlib.loads(user["ShadowHashData"][0]))

    def test_login_password_format(self):
        encode = layout.automatic_login_password
        self.assertEqual(encode("abc"), bytes.fromhex("1ceb3123d2bcddeaa3b91f7d"))
        self.assertEqual(len(encode("é" * 6)), 24)
        with self.assertRaises(ValueError):
            encode("abc\0def")

    def test_mac_account_options(self):
        source = Path(__file__).with_name("install.sh").read_text()
        section = source[source.index("login=$data/Library/Preferences/"):]
        # Exercise the actual Mac script and plutil on a disposable Data tree.
        script = "notice() { :; }\nchown() { :; }\n" + "data=Data\n" + section
        for user, auto, ssh, ssh_key in [
            (False, False, False, False), (False, False, True, False),
            (True, False, False, False), (True, False, True, False),
            (True, False, True, True), (True, True, False, False),
            (True, True, True, False), (True, True, True, True),
        ]:
            with self.subTest(user=user, auto=auto, ssh=ssh, ssh_key=ssh_key), tempfile.TemporaryDirectory() as d:
                stage = Path(d)
                data = stage / "Data"
                db = data / "private/var/db"
                records = db / "dslocal/nodes/Default"
                login = data / "Library/Preferences/com.apple.loginwindow.plist"
                overrides = db / "com.apple.xpc.launchd/disabled.plist"
                sample_key = "ssh-ed25519 AAAAC3NzaC1lZDI1NTE5AAAAIMockKeyMaterialForTestingOnly1234567890 test@mac"
                for folder in [login.parent, overrides.parent, data / "private/etc", data / "Users",
                               records / "users", records / "groups", data / "Library/User Template/Non_localized"]:
                    folder.mkdir(parents=True)
                if user:
                    for group in ("admin", "staff"):
                        (records / "groups" / (group + ".plist")).write_bytes(plistlib.dumps({"users": ["root"]}))
                    with patch("getpass.getpass", return_value="sample hidden password"):
                        layout.account("testuser", stage / "account.plist", auto_login=auto)
                if ssh:
                    (stage / "enable-ssh").touch()
                if ssh_key:
                    pub = stage / "test.pub"
                    pub.write_text(sample_key + "\n")
                    layout.authorized_keys(pub, stage / "authorized_keys")
                if user and ssh:
                    overrides.write_bytes(plistlib.dumps({"example.other": True}))
                if ssh:
                    login.write_bytes(plistlib.dumps({"GuestEnabled": False, "SHOWFULLNAME": False}))
                self.assertEqual((stage / "kcpassword").exists(), auto)
                subprocess.run(["/bin/sh", "-eu", "-c", script], cwd=stage, check=True)
                self.assertEqual((db / ".AppleSetupDone").exists(), user)
                prefs = plistlib.loads(login.read_bytes())
                self.assertIs(prefs["SHOWFULLNAME"], True)
                self.assertEqual(login.stat().st_mode & 0o777, 0o644)
                if ssh:
                    self.assertIs(prefs["GuestEnabled"], False)
                compositor = login.with_name("com.apple.WindowServer.plist")
                self.assertEqual(plistlib.loads(compositor.read_bytes()), {"CAEnableIOSurfaceCompression": False})
                self.assertEqual(compositor.stat().st_mode & 0o777, 0o644)
                expected = {"com.apple.fairplayd": True}
                if ssh:
                    expected["com.openssh.sshd"] = False
                    if user:
                        expected["example.other"] = True
                self.assertEqual(plistlib.loads(overrides.read_bytes()), expected)
                self.assertEqual(overrides.stat().st_mode & 0o777, 0o644)
                key = data / "private/etc/kcpassword"
                self.assertEqual(key.exists(), auto)
                if auto:
                    self.assertEqual(prefs["autoLoginUser"], "testuser")
                    self.assertEqual(prefs["autoLoginUserUID"], 501)
                    self.assertEqual(key.stat().st_mode & 0o777, 0o600)
                    self.assertEqual(key.read_bytes(), layout.automatic_login_password("sample hidden password"))
                else:
                    self.assertNotIn("autoLoginUser", prefs)
                    self.assertNotIn("autoLoginUserUID", prefs)
                ssh_dir = data / "Users/testuser/.ssh"
                auth_keys = ssh_dir / "authorized_keys"
                self.assertEqual(auth_keys.exists(), ssh_key)
                if ssh_key:
                    self.assertEqual(ssh_dir.stat().st_mode & 0o777, 0o700)
                    self.assertEqual(auth_keys.stat().st_mode & 0o777, 0o600)
                    self.assertEqual(auth_keys.read_text(), sample_key + "\n")

    def test_no_historical_programs_in_profile(self):
        profile = json.loads(Path(__file__).with_name("26B131.json").read_text())
        self.assertNotIn("records", profile)
        self.assertNotIn("amfi", profile["arguments"])

    def test_boot_logging_and_uart_console(self):
        root = uuid4()
        uid = str(root).upper()
        cmd_tpl = (prepare.ROOT / "config/cmdline.txt").read_text()
        cfg_tpl = (prepare.ROOT / "config/config.txt").read_text()

        gadget = " modules-load=snd-dummy"
        cases = [
            ("logo", "brief", f"console=serial0,115200 quiet root=PARTUUID={uid}{gadget}\n"),
            ("logo", "verbose", f"console=serial0,115200 root=PARTUUID={uid}{gadget}\n"),
            ("logo", "firmware", f"console=serial0,115200 quiet root=PARTUUID={uid}{gadget}\n"),
            ("logo", "off", f"root=PARTUUID={uid}{gadget}\n"),
            ("verbose", "brief", f"console=serial0,115200 quiet -v root=PARTUUID={uid}{gadget}\n"),
            ("verbose", "firmware", f"console=serial0,115200 quiet -v root=PARTUUID={uid}{gadget}\n"),
            ("verbose", "off", f"-v root=PARTUUID={uid}{gadget}\n"),
        ]
        for hdmi, uart, expected in cases:
            with self.subTest(hdmi=hdmi, uart=uart):
                self.assertEqual(layout.boot_command(cmd_tpl, root, hdmi_boot=hdmi, uart_log=uart), expected)

        for hdmi, uart in [("invalid", "brief"), ("logo", "invalid"), ("verbose", "verbose")]:
            with self.subTest(bad=(hdmi, uart)), self.assertRaises(ValueError):
                layout.boot_command(cmd_tpl, root, hdmi_boot=hdmi, uart_log=uart)

        self.assertEqual(layout.boot_config(cfg_tpl, uart_log="brief", uart_console="debug"), cfg_tpl)
        self.assertEqual(layout.boot_config(cfg_tpl, uart_log="off", uart_console="debug"), cfg_tpl)

        for mode in ("verbose", "firmware"):
            uart_cfg = layout.boot_config(cfg_tpl, uart_log=mode, uart_console="debug")
            self.assertIn("\nuart_2ndstage=1\n", uart_cfg)
            self.assertNotIn("\nuart_2ndstage=0\n", uart_cfg)
            self.assertIn("\ndtparam=uart0=on\n", uart_cfg)
            self.assertEqual(uart_cfg.count("\n#enable_rp1_uart=1\n"), 3)

        hdr_cfg = layout.boot_config(cfg_tpl, uart_log="verbose", uart_console="header")
        self.assertIn("\nuart_2ndstage=1\n", hdr_cfg)
        self.assertIn("\n#dtparam=uart0=on\n", hdr_cfg)
        self.assertNotIn("\ndtparam=uart0=on\n", hdr_cfg)
        self.assertEqual(hdr_cfg.count("\nenable_rp1_uart=1\n"), 3)
        self.assertEqual(hdr_cfg.count("\ndtparam=uart0_console=on\n"), 3)
        self.assertNotIn("\n#enable_rp1_uart=1\n", hdr_cfg)
        self.assertNotIn("\n#dtparam=uart0_console=on\n", hdr_cfg)

        with self.assertRaises(ValueError):
            layout.boot_config(cfg_tpl, uart_log="invalid")
        with self.assertRaises(ValueError):
            layout.boot_config(cfg_tpl, uart_console="invalid")
        with self.assertRaises(ValueError):
            layout.boot_config(cfg_tpl, uart_log="off", uart_console="header")
        with self.assertRaises(ValueError):
            layout.boot_config(cfg_tpl, fan_curve="invalid")

        quiet_cfg = layout.boot_config(cfg_tpl, fan_curve="quiet")
        self.assertTrue(quiet_cfg.startswith(cfg_tpl))
        for line in layout.QUIET_FAN_CURVE:
            self.assertIn(f"\n{line}\n", quiet_cfg)

        combo_cfg = layout.boot_config(cfg_tpl, uart_log="firmware", uart_console="header", fan_curve="quiet")
        self.assertIn("\nuart_2ndstage=1\n", combo_cfg)
        self.assertEqual(combo_cfg.count("\ndtparam=uart0_console=on\n"), 3)
        self.assertIn("\ndtparam=fan_temp0=55000\n", combo_cfg)
        self.assertIn("\ndtparam=fan_temp3_speed=255\n", combo_cfg)

        with self.assertRaisesRegex(ValueError, r"\[all\]"):
            layout.boot_config("[pi500]\n#dtparam=spi=on\n", fan_curve="quiet")

    def test_authorized_keys(self):
        good_key = "ssh-ed25519 AAAAC3NzaC1lZDI1NTE5AAAAIMockKeyMaterialForTestingOnly1234567890 devran@mac"
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            pub = root / "id_ed25519.pub"
            pub.write_text(f"# comment\n\n{good_key}\n")
            dst = root / "authorized_keys"
            layout.authorized_keys(pub, dst)
            self.assertEqual(dst.read_text(), good_key + "\n")
            self.assertEqual(dst.stat().st_mode & 0o777, 0o600)

            for name, content in [
                ("empty.pub", "\n# only comments\n"),
                ("private", "-----BEGIN OPENSSH PRIVATE KEY-----\nabc\n-----END OPENSSH PRIVATE KEY-----\n"),
                ("bad_type.pub", "ssh-unknown AAAA\n"),
                ("bad_b64.pub", "ssh-ed25519 !!!notbase64!!!\n"),
                ("short.pub", "ssh-ed25519 AAAA\n"),
                ("binary.pub", b"\x00\x01\x02"),
            ]:
                src = root / name
                if isinstance(content, bytes):
                    src.write_bytes(content)
                else:
                    src.write_text(content)
                with self.subTest(bad=name), self.assertRaises(ValueError):
                    layout.authorized_keys(src, root / f"out-{name}")

            with self.assertRaisesRegex(ValueError, "--ssh-key requires"):
                layout.assemble(root, None, root, 32_000_000_000, None, ssh=True, ssh_key=pub)
            with self.assertRaisesRegex(ValueError, "--ssh-key requires"):
                layout.assemble(root, None, root, 32_000_000_000, "devran", ssh=False, ssh_key=pub)


if __name__ == "__main__":
    unittest.main()
