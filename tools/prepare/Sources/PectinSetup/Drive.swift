import Foundation
import IOKit

typealias Report = [String: Any]
private let diskutil = "/usr/sbin/diskutil"

func report(_ args: String...) throws -> Report {
    let data = try Command.read(diskutil, args)
    guard let result = try PropertyListSerialization.propertyList(from: data, format: nil) as? Report else {
        throw SetupError("Could not read disk information.")
    }
    return result
}

private func registryID(_ name: String) throws -> UInt64 {
    let service = IOServiceGetMatchingService(kIOMainPortDefault, IOBSDNameMatching(kIOMainPortDefault, 0, name))
    guard service != 0 else { throw SetupError("Drive disconnected.") }
    defer { IOObjectRelease(service) }
    var number: UInt64 = 0
    guard IORegistryEntryGetRegistryEntryID(service, &number) == KERN_SUCCESS, number != 0 else {
        throw SetupError("Cannot identify the selected drive.")
    }
    return number
}

private extension String {
    var cleanLabel: String { components(separatedBy: .controlCharacters).joined(separator: " ") }
}

public struct Drive: Equatable {
    // A bit less than 32 GB and 64 GB, because some drives are slightly smaller than sold.
    public static func minimumBytes(intelApps: Bool) -> Int64 { intelApps ? 60_000_000_000 : 31_000_000_000 }
    public let name: String
    public let bytes: Int64
    public let model: String
    public let volumes: [String]
    let id: UInt64
    public var label: String {
        "\(name) · \(model) · \(ByteCountFormatter.string(fromByteCount: bytes, countStyle: .decimal))"
    }

    static func allowed(_ disk: Report, name: String, excluding protected: Set<String>) -> Bool {
        // A Mac's built-in SD reader reports the removable card as internal.
        let card = disk["Internal"] as? Bool == true && disk["BusProtocol"] as? String == "Secure Digital"
            && disk["RemovableMedia"] as? Bool == true && disk["Ejectable"] as? Bool == true
            && disk["OSInternalMedia"] as? Bool == false
        return name.range(of: #"\Adisk[0-9]+\z"#, options: .regularExpression) != nil && !protected.contains(name)
            && disk["DeviceIdentifier"] as? String == name
            && disk["VirtualOrPhysical"] as? String == "Physical"
            && (disk["Internal"] as? Bool == false || card) && disk["WholeDisk"] as? Bool == true
            && disk["WritableMedia"] as? Bool == true && disk["DeviceBlockSize"] as? Int == 512
            && (disk["TotalSize"] as? Int64 ?? 0) >= minimumBytes(intelApps: false)
    }

    static func backing(_ volume: Report) throws -> Set<String> {
        if let stores = volume["APFSPhysicalStores"] as? [Report], !stores.isEmpty {
            return try Set(stores.map { store in
                guard let part = store["APFSPhysicalStore"] as? String,
                      part.range(of: #"\Adisk[0-9]+s[0-9]+\z"#, options: .regularExpression) != nil,
                      let separator = part.lastIndex(of: "s") else {
                    throw SetupError("Cannot determine the APFS backing store.")
                }
                return String(part[..<separator])
            })
        }
        guard volume["VirtualOrPhysical"] as? String == "Physical",
              let disk = volume["ParentWholeDisk"] as? String else {
            throw SetupError("Could not exclude a source drive. Use a local file on the preparation Mac.")
        }
        return [disk]
    }

    public static func list(protecting sources: [URL] = []) throws -> [Drive] {
        var excluded = try backing(report("info", "-plist", "/"))
        for path in sources {
            let url = path.resolvingSymlinksInPath()
            guard let volume = try url.resourceValues(forKeys: [.volumeURLKey]).volume else {
                throw SetupError("Cannot identify the source volume for \(path.path).")
            }
            excluded.formUnion(try backing(report("info", "-plist", volume.path)))
        }
        guard let disks = try report("list", "-plist", "physical")["AllDisksAndPartitions"] as? [Report]
        else { throw SetupError("Cannot list physical drives.") }
        return try disks.compactMap { item in
            guard let name = item["DeviceIdentifier"] as? String else { return nil }
            let disk = try report("info", "-plist", name)
            guard allowed(disk, name: name, excluding: excluded),
                  let bytes = disk["TotalSize"] as? Int64, let model = disk["MediaName"] as? String else { return nil }
            let names = (item["Partitions"] as? [Report] ?? []).compactMap {
                ($0["VolumeName"] ?? $0["Content"] ?? $0["DeviceIdentifier"]) as? String
            }
            return try Drive(name: name, bytes: bytes, model: model.cleanLabel, volumes: names.map(\.cleanLabel), id: registryID(name))
        }
    }

    func recheck() throws {
        guard try registryID(name) == id else { throw SetupError("Drive changed. Start over.") }
    }

    public func write(_ plan: URL, verify: Bool = true) throws {
        try recheck()
        try Command.run("/usr/bin/sudo", [URL(fileURLWithPath: CommandLine.arguments[0]).standardizedFileURL.path,
                         "write-confirmed", name, String(id), String(bytes), plan.path, verify ? "verify" : "skip"])
    }

    // Only the open and unmount need administrator access. The files are read as the calling user.
    public static func writeConfirmed(_ args: [String]) throws {
        guard geteuid() == 0, args.count == 5, ["verify", "skip"].contains(args[4]),
              let uid = UInt32(ProcessInfo.processInfo.environment["SUDO_UID"] ?? ""),
              let gid = UInt32(ProcessInfo.processInfo.environment["SUDO_GID"] ?? ""), uid > 0,
              let drive = try list().first(where: { $0.name == args[0] && String($0.id) == args[1] && String($0.bytes) == args[2] })
        else { throw SetupError("No matching drive or SD card.") }
        try drive.recheck()
        try Command.run(diskutil, ["unmountDisk", drive.name])
        try drive.recheck()
        let fd = open("/dev/r" + drive.name, O_RDWR | O_EXCL | O_NOFOLLOW)
        guard fd >= 0 else { throw SetupError("Cannot open the unmounted disk for exclusive writing.") }
        let target = FileHandle(fileDescriptor: fd, closeOnDealloc: true)
        defer { try? target.close() }
        try drive.recheck()
        guard setgroups(0, nil) == 0, setgid(gid) == 0, setuid(uid) == 0, geteuid() == uid else {
            throw SetupError("Cannot return to the original user.")
        }
        let plan = try Data(contentsOf: URL(fileURLWithPath: args[3]))
        let entries = try JSONDecoder().decode([Extent].self, from: plan)
        let interactive = isatty(STDIN_FILENO) == 1
        let verified = try transfer(entries, to: target, capacity: drive.bytes, verify: args[4] == "verify",
                                    skipRequested: interactive ? skipRequested : nil)
        try target.close()
        try drive.recheck()
        print("Ejecting \(drive.name)…")
        try Command.run(diskutil, ["eject", drive.name])
        print(verified ? "Verified and ejected." : "Ejected. Drive verification was skipped.")
    }
}

struct Extent: Decodable {
    let file: String
    let offset, skip, length: Int64
    var sourceSize: Int64?
}

// Read a complete line only when one is waiting. The terminal stays in
// normal line-editing mode, including on an error or interrupt.
private func skipRequested() -> Bool {
    var input = pollfd(fd: STDIN_FILENO, events: Int16(POLLIN), revents: 0)
    guard poll(&input, 1, 0) > 0, input.revents & Int16(POLLIN) != 0 else { return false }
    return readLine() == "SKIP"
}

@discardableResult
func transfer(_ entries: [Extent], to target: FileHandle, capacity: Int64,
              verify: Bool = true, skipRequested: (() -> Bool)? = nil) throws -> Bool {
    var ranges: [Range<Int64>] = []
    guard !entries.isEmpty else { throw SetupError("Empty disk plan.") }
    for entry in entries {
        guard entry.offset >= 0, entry.skip >= 0, entry.length > 0, entry.length <= capacity,
              entry.offset <= capacity - entry.length, entry.skip <= Int64.max - entry.length,
              [entry.offset, entry.skip, entry.length].allSatisfy({ $0 % 512 == 0 }) else {
            throw SetupError("Invalid partition extent.")
        }
        let range = entry.offset..<(entry.offset + entry.length)
        let attrs = try FileManager.default.attributesOfItem(atPath: entry.file)
        guard !ranges.contains(where: { $0.overlaps(range) }),
              attrs[.type] as? FileAttributeType == .typeRegular,
              let size = attrs[.size] as? Int64, size == (entry.sourceSize ?? entry.skip + entry.length),
              entry.skip + entry.length <= size else { throw SetupError("Invalid disk input.") }
        ranges.append(range)
    }
    let total = entries.reduce(Int64(0)) { $0 + $1.length }
    func pass(readBack: Bool) throws -> Bool {
        var progress = ByteProgress(readBack ? "Verifying" : "Writing", total: total)
        for entry in entries {
            let input = try FileHandle(forReadingFrom: URL(fileURLWithPath: entry.file))
            defer { try? input.close() }
            try target.seek(toOffset: UInt64(entry.offset))
            try input.seek(toOffset: UInt64(entry.skip))
            var remaining = entry.length
            while remaining > 0 {
                if readBack && skipRequested?() == true {
                    print("\nStopping verification at your request.")
                    return false
                }
                let count = Int(min(4 << 20, remaining))
                try autoreleasepool {
                    guard let bytes = try input.read(upToCount: count), bytes.count == count else {
                        throw SetupError("Unexpected end of \(entry.file).")
                    }
                    if readBack {
                        guard try target.read(upToCount: count) == bytes else {
                            throw SetupError("Read-back verification failed for \(entry.file).")
                        }
                    } else {
                        try target.write(contentsOf: bytes)
                    }
                }
                remaining -= Int64(count)
                progress.advance(count)
            }
        }
        return true
    }
    _ = try pass(readBack: false)
    print("Syncing writes to the drive…")
    try target.synchronize()
    guard verify else { return false }
    if skipRequested != nil {
        print("To skip the remaining drive check, type SKIP and press Return. Write errors may go undetected.")
    }
    return try pass(readBack: true)
}
