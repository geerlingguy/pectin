import CryptoKit
import Foundation

public enum Requirements {
    public static func missing(prebuilt: Bool) -> [String] {
        var tools = ["blacktop/tap/ipsw": "bin/ipsw", "python": "bin/python3"]
        if !prebuilt {
            tools.merge(["make": "bin/gmake", "meson": "bin/meson", "ninja": "bin/ninja",
                         "dtc": "bin/dtc", "llvm": "opt/llvm/bin/llvm-config",
                         "lld": "opt/lld/bin/ld64.lld", "aarch64-elf-gcc": "bin/aarch64-elf-gcc",
                         "aarch64-elf-binutils": "bin/aarch64-elf-objcopy"]) { a, _ in a }
            // LLVM for Metal in Intel apps, built if this Mac has Rosetta 2.
            if FileManager.default.fileExists(atPath: "/Library/Apple/usr/libexec/oah/libRosettaRuntime") {
                tools["cmake"] = "bin/cmake"
            }
        }
        return tools.compactMap { name, path in
            FileManager.default.isExecutableFile(atPath: "/opt/homebrew/" + path) ? nil : name
        }.sorted()
    }

    public static func install(prebuilt: Bool) throws {
        let tools = missing(prebuilt: prebuilt)
        if !tools.isEmpty { try Command.run("/opt/homebrew/bin/brew", ["install"] + tools) }
        guard missing(prebuilt: prebuilt).isEmpty else { throw SetupError("Check your Homebrew installation.") }
    }
}

public extension Release {
    func verify(_ file: URL) throws {
        let attrs = try file.resourceValues(forKeys: [.fileSizeKey, .isRegularFileKey, .isSymbolicLinkKey])
        guard attrs.isRegularFile == true, attrs.isSymbolicLink != true, attrs.fileSize == Int(downloadBytes) else {
            throw SetupError("Expected the complete \(label) IPSW (\(downloadBytes) bytes). File left untouched.")
        }
        guard try Self.checksum(file) == archiveHash else {
            throw SetupError("SHA-256 mismatch for \(file.path). File left untouched. Choose another copy.")
        }
    }

    internal static func checksum(_ file: URL) throws -> String {
        let input = try FileHandle(forReadingFrom: file)
        defer { try? input.close() }
        let size = try input.seekToEnd()
        try input.seek(toOffset: 0)
        var progress = ByteProgress("Checking IPSW", total: Int64(size))
        var hash = SHA256()
        while true {
            let consumed = try autoreleasepool {
                guard let chunk = try input.read(upToCount: 4 << 20), !chunk.isEmpty else { return false }
                hash.update(data: chunk)
                progress.advance(chunk.count)
                return true
            }
            if !consumed { break }
        }
        return hash.finalize().map { String(format: "%02x", $0) }.joined()
    }

    func download(to directory: URL) throws -> URL {
        let fm = FileManager.default
        try fm.createDirectory(at: directory, withIntermediateDirectories: true)
        let file = directory.appendingPathComponent(url.lastPathComponent)
        if fm.fileExists(atPath: file.path) {
            try verify(file)
            return file
        }
        let partial = file.appendingPathExtension("pectin-part")
        // Resume only regular files in this user's directory. Never truncate an existing IPSW.
        let fd = open(partial.path, O_RDWR | O_CREAT | O_NOFOLLOW | O_NONBLOCK, 0o600)
        guard fd >= 0 else { throw SetupError("Can't open \(partial.path).") }
        defer { close(fd) }
        var info = stat()
        guard flock(fd, LOCK_EX | LOCK_NB) == 0, fstat(fd, &info) == 0,
              info.st_mode & S_IFMT == S_IFREG, info.st_uid == getuid(), info.st_nlink == 1,
              info.st_size <= downloadBytes else { throw SetupError("Unsafe or busy partial download.") }
        if info.st_size < downloadBytes {
            try Command.run("/usr/bin/curl", ["-q", "--fail", "--location", "--proto", "=https",
                "--retry", "3", "--continue-at", "-", "--output", partial.path, url.absoluteString])
        }
        try verify(partial)
        try fm.moveItem(at: partial, to: file)
        return file
    }
}
