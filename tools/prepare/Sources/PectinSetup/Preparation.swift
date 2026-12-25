import Foundation

public struct Preparation {
    public let release: Release
    public let archive: URL
    public let runtime: URL?

    public init(release: Release, archive: URL, runtime: URL?) {
        self.release = release
        self.archive = archive
        self.runtime = runtime
    }

    public func assemble(for drive: Drive?, account: String?, autoLogin: Bool = false,
                         ssh: Bool = false, sshKey: URL? = nil, hdmiBoot: String = "logo",
                         uartLog: String = "brief", uartConsole: String = "debug",
                         fanCurve: String = "default", intelApps: Bool = false,
                         use: (URL) throws -> Void) throws {
        let fm = FileManager.default
        let base = URL(fileURLWithPath: fm.currentDirectoryPath).appendingPathComponent("build/prepare")
        let scratch = base.appendingPathComponent(UUID().uuidString)
        try fm.createDirectory(at: scratch, withIntermediateDirectories: true, attributes: [.posixPermissions: 0o700])
        defer { try? fm.removeItem(at: scratch) }
        var arguments = ["-B", "tools/prepare/prepare.py", "--build", release.build,
                         "--ipsw", archive.path, "--work", scratch.path]
        if let runtime { arguments += ["--runtime", runtime.path] }
        if let drive { arguments += ["--size", String(drive.bytes)] }
        if let account { arguments += ["--account", account] }
        if autoLogin { arguments.append("--auto-login") }
        if ssh { arguments.append("--ssh") }
        if let sshKey { arguments += ["--ssh-key", sshKey.path] }
        if hdmiBoot != "logo" { arguments += ["--hdmi-boot", hdmiBoot] }
        if uartLog != "brief" { arguments += ["--uart-log", uartLog] }
        if uartConsole != "debug" { arguments += ["--uart-console", uartConsole] }
        if fanCurve != "default" { arguments += ["--fan-curve", fanCurve] }
        if intelApps { arguments.append("--intel-apps") }
        try Command.run("/opt/homebrew/bin/python3", arguments)
        if drive != nil { try use(scratch.appendingPathComponent("writes.json")) }
    }
}

extension Drive {
    // Keep the iBoot container beyond the reclaimable setup partition.
    public func completedSetup() throws -> String {
        try recheck()
        guard let physical = try report("list", "-plist", "physical")["AllDisksAndPartitions"] as? [Report],
              let map = physical.first(where: { $0["DeviceIdentifier"] as? String == name }),
              let partitions = map["Partitions"] as? [Report],
              partitions.compactMap({ $0["DeviceIdentifier"] as? String }) == (1...5).map({ name + "s" + String($0) }),
              partitions.last?["Content"] as? String == "Apple_APFS_ISC",
              partitions.first?["Content"] as? String == "F89ABB7A-0FAE-4FDF-8BE8-25943763B01B"
        else { throw SetupError("Expected the five partitions created by pectin.") }
        let part = name + "s4"
        let setup = try report("info", "-plist", part)
        guard setup["ParentWholeDisk"] as? String == name, setup["DeviceIdentifier"] as? String == part,
              setup["Content"] as? String == "Apple_HFS", setup["VolumeName"] as? String == "Pectin Setup",
              setup["TotalSize"] as? Int64 == 4 << 30,
              let id = setup["DiskUUID"] as? String, UUID(uuidString: id) != nil,
              let path = setup["MountPoint"] as? String, !path.isEmpty else {
            throw SetupError("Expected a mounted Pectin Setup volume on this drive.")
        }
        let marker = URL(fileURLWithPath: path).appendingPathComponent("completed")
        let attributes = try FileManager.default.attributesOfItem(atPath: marker.path)
        guard attributes[.type] as? FileAttributeType == .typeRegular, attributes[.size] as? Int == 37,
              try String(contentsOf: marker, encoding: .utf8) == id.uppercased() + "\n" else {
            throw SetupError("No matching completed installation. Keep the setup volume.")
        }
        let boot = try report("info", "-plist", name + "s2")
        let root = try report("info", "-plist", name + "s3")
        guard boot["Content"] as? String == "EFI", boot["VolumeName"] as? String == "BOOT",
              root["Content"] as? String == "Apple_APFS" else { throw SetupError("Unexpected drive layout.") }
        try recheck()
        return id
    }

    public func removeSetup(matching id: String) throws {
        guard try completedSetup() == id else { throw SetupError("Setup volume changed.") }
        try Command.run("/usr/sbin/diskutil", ["eraseVolume", "free", "none", name + "s4"])
        try recheck()
        try Command.run("/usr/sbin/diskutil", ["apfs", "resizeContainer", name + "s3", "0"])
    }
}
