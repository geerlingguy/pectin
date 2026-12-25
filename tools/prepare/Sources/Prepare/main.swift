import Foundation
import PectinSetup

let rosettaLicense = "https://www.apple.com/legal/sla/docs/macOS27.pdf"
let usage = """
Usage: ./pectin-prepare [options]
       ./pectin-prepare build [options]
       ./pectin-prepare releases | drives
       ./pectin-prepare remove-installer-volumes [--disk diskN]

  --build 26B131                Choose an exact supported Apple build
  --ipsw PATH                   Use a local restore image
  --downloads DIR               Download or reuse a verified IPSW here
  --runtime DIR                 Reuse a verified installer runtime
  --account NAME                Create a local admin and prompt for its password
  --auto-login                  Automatically sign in the --account user at startup
  --ssh                         Enable Remote Login on the Pi
  --ssh-key PATH                Install an SSH public key for --account (requires --ssh)
  --hdmi-boot MODE              HDMI startup display: logo (default) or verbose (-v)
  --uart-log MODE               UART logging: brief (default), verbose, firmware, or off
  --uart-console PORT           UART connector: debug (UART10) or header (40-pin GPIO14/15)
  --fan-curve MODE              Fan curve: default (firmware) or quiet (55/65/72/78 °C)
  --intel-apps                  Run Intel apps with Apple's Rosetta 2 (about 6 GB, drives of at least 64 GB)
                                License: \(rosettaLicense)
  --disk diskN                  Select a whole drive or SD card
  --skip-verify                 Skip drive read-back after writing and syncing
  --help                        Show this message

No arguments starts guided setup. The build command prepares files only.
The installer requires a typed confirmation before erasing a drive.
"""

func ask(_ text: String) throws -> String {
    print(text, terminator: " ")
    fflush(stdout)
    guard let line = readLine() else { throw SetupError("Cancelled.") }
    return line.trimmingCharacters(in: .whitespacesAndNewlines)
}

func pick(_ title: String, _ items: [String], defaultFirst: Bool = true) throws -> Int {
    guard !items.isEmpty else { throw SetupError("No eligible drive or SD card. Connect a writable drive of at least 32 GB with 512-byte logical sectors.") }
    print("\n" + title)
    for (i, label) in items.enumerated() { print("  \(i+1). \(label)") }
    while true {
        let entry = try ask(defaultFirst ? "Selection [1]" : "Selection")
        if entry.isEmpty && defaultFirst { return 0 }
        if let index = Int(entry), (1...items.count).contains(index) { return index-1 }
        print("Enter a number from the list.")
    }
}

func file(_ string: String) -> URL {
    URL(fileURLWithPath: (string as NSString).expandingTildeInPath).standardizedFileURL
}

func discoveredSSHPublicKeys() -> [URL] {
    let dir = file("~/.ssh")
    guard let items = try? FileManager.default.contentsOfDirectory(
        at: dir, includingPropertiesForKeys: [.isRegularFileKey], options: [.skipsHiddenFiles]
    ) else { return [] }
    return items.filter {
        $0.pathExtension == "pub" &&
        (try? $0.resourceValues(forKeys: [.isRegularFileKey]).isRegularFile) == true
    }.sorted { $0.lastPathComponent < $1.lastPathComponent }
}

func validatedSSHPublicKey(_ url: URL) throws -> URL {
    guard let text = try? String(contentsOf: url, encoding: .utf8) else {
        throw SetupError("Could not read SSH public key at \(url.path).")
    }
    if text.contains("PRIVATE KEY") {
        throw SetupError("Expected an SSH public key (.pub), not a private key: \(url.path)")
    }
    let hasKey = text.split(whereSeparator: \.isNewline).contains { raw in
        let line = raw.trimmingCharacters(in: .whitespaces)
        return !line.isEmpty && !line.hasPrefix("#")
    }
    guard hasKey else { throw SetupError("No SSH public key found in \(url.path).") }
    return url
}

func confirm(_ phrase: String, _ drive: Drive) throws {
    print("\n\(drive.label)")
    print("Current partitions: " + (drive.volumes.isEmpty ? "none listed" : drive.volumes.joined(separator: ", ")))
    let cancelled = SetupError("Cancelled. No partitions were changed.")
    guard isatty(STDIN_FILENO) == 1 else { throw cancelled }
    print("\nType the text below to continue. Leave it blank to cancel.")
    while true {
        print("\n    \(phrase)\n")
        let answer = try ask("Confirmation >")
        if answer == phrase { return }
        if answer.isEmpty || answer.lowercased() == "cancel" { throw cancelled }
        print("That didn’t match. No changes made. Try again or press Return to cancel.")
    }
}

func run(_ args: [String]) throws {
    if args.first == "write-confirmed" { return try Drive.writeConfirmed(Array(args.dropFirst())) }
    if args.contains("--help") || args.contains("-h") { print(usage); return }
    guard geteuid() != 0 else { throw SetupError("Run as your regular user. The disk writer will request permission separately.") }
    var rest = args[...]
    let action = rest.first?.hasPrefix("--") == false ? rest.removeFirst() : "prepare"
    var options = [String:String]()
    let allowed: [String]
    switch action {
    case "releases" where rest.isEmpty: Catalog.releases.forEach { print($0.label) }; return
    case "drives" where rest.isEmpty:
        let drives = try Drive.list(protecting: [file(".")])
        if drives.isEmpty { print("No eligible drives or SD cards.") }
        drives.forEach { print($0.label) }
        return
    case "remove-installer-volumes": allowed = ["--disk"]
    case "build", "prepare":
        allowed = ["--build", "--ipsw", "--downloads", "--runtime"]
            + (action == "prepare" ? ["--account", "--ssh-key", "--hdmi-boot", "--uart-log", "--uart-console", "--fan-curve", "--disk"] : [])
    default: throw SetupError(usage)
    }
    var verify = true
    var autoLogin = false
    var ssh = false
    var intelApps = false
    while let key = rest.popFirst() {
        if action == "prepare", key == "--skip-verify", verify {
            verify = false
            continue
        }
        if action == "prepare", key == "--auto-login", !autoLogin {
            autoLogin = true
            continue
        }
        if action == "prepare", key == "--ssh", !ssh {
            ssh = true
            continue
        }
        if action != "remove-installer-volumes", key == "--intel-apps", !intelApps {
            intelApps = true
            continue
        }
        guard allowed.contains(key), options[key] == nil, let value = rest.popFirst(),
              !value.hasPrefix("--"), !value.isEmpty else { throw SetupError("Invalid option \(key).\n" + usage) }
        options[key] = value
    }
    if autoLogin && options["--account"] == nil {
        throw SetupError("--auto-login requires --account NAME.")
    }
    if options["--ssh-key"] != nil && (options["--account"] == nil || !ssh) {
        throw SetupError("--ssh-key requires --account NAME and --ssh.")
    }
    if let hdmi = options["--hdmi-boot"], !["logo", "verbose"].contains(hdmi) {
        throw SetupError("Invalid --hdmi-boot value \(hdmi). Use logo or verbose.")
    }
    if let uart = options["--uart-log"], !["brief", "verbose", "firmware", "off"].contains(uart) {
        throw SetupError("Invalid --uart-log value \(uart). Use brief, verbose, firmware, or off.")
    }
    if let port = options["--uart-console"], !["debug", "header"].contains(port) {
        throw SetupError("Invalid --uart-console value \(port). Use debug or header.")
    }
    if options["--hdmi-boot"] == "verbose" && options["--uart-log"] == "verbose" {
        throw SetupError("--hdmi-boot verbose cannot be combined with --uart-log verbose. Use firmware, brief, or off.")
    }
    if options["--uart-log"] == "off" && options["--uart-console"] == "header" {
        throw SetupError("--uart-console header requires UART logging to be enabled.")
    }
    if let curve = options["--fan-curve"], !["default", "quiet"].contains(curve) {
        throw SetupError("Invalid --fan-curve value \(curve). Use default or quiet.")
    }
    if options["--ipsw"] != nil && options["--downloads"] != nil { throw SetupError("Choose one IPSW source.") }

    func selectDrive(_ sources: [URL]) throws -> Drive {
        print("Looking for drives and SD cards…")
        let drives = try Drive.list(protecting: sources + [file(".")])
        if let name = options["--disk"] {
            guard let match = drives.first(where: { $0.name == name }) else { throw SetupError("Ineligible destination \(name).") }
            return match
        }
        return try drives[pick("Which drive or SD card do you want to use?", drives.map(\.label), defaultFirst: false)]
    }

    if action == "remove-installer-volumes" {
        let drive = try selectDrive([])
        let id = try drive.completedSetup()
        print("Remove Pectin Setup and expand the adjacent macOS container.")
        try confirm("REMOVE SETUP \(drive.name)", drive)
        try drive.removeSetup(matching: id)
        print("Setup volume removed. The IPSW was left in place.")
        return
    }

    print("Welcome to pectin")
    guard FileManager.default.isExecutableFile(atPath: "/opt/homebrew/bin/brew") else {
        throw SetupError("Install Homebrew from https://brew.sh and run this command again.")
    }
    let runtime = options["--runtime"].map(file)
    func installTools() throws {
        let tools = Requirements.missing(prebuilt: runtime != nil, intelApps: intelApps)
        if tools.isEmpty { return }
        print("Required tools: brew install " + tools.joined(separator: " "))
        guard try ask("Install these tools now? [y/N]").lowercased() == "y" else { throw SetupError("Cancelled.") }
        try Requirements.install(prebuilt: runtime != nil, intelApps: intelApps)
    }
    func chooseIntelApps() throws {
        if !intelApps && isatty(STDIN_FILENO) == 1 {
            intelApps = try pick("Do you want to run Intel apps on the Pi?", [
                "No",
                "Yes, with Apple's Rosetta 2 (about 6 GB)\n     License: \(rosettaLicense)"
            ]) == 1
        }
        try installTools()
    }
    try installTools()
    let releases = Catalog.releases
    var selected: Release?
    var local = options["--ipsw"]
    if let build = options["--build"] {
        selected = try Catalog.resolve(build)
    } else if local == nil && options["--downloads"] == nil {
        let index = try pick("Which macOS do you want to install?", releases.map(\.label) + ["An IPSW file I already have"])
        if index == releases.count { local = try ask("Where is the IPSW file?") }
        else { selected = releases[index] }
    }
    let release: Release
    let archive: URL
    if let local {
        archive = file(local)
        print("Verifying the local Apple restore image…")
        release = try Catalog.identify(archive)
        if let selected, selected.build != release.build { throw SetupError("IPSW does not match the requested build.") }
    } else {
        guard let choice = selected ?? releases.first else { throw SetupError("No supported releases.") }
        release = choice
        let path = try options["--downloads"] ?? ask("Where should the download be saved? [~/Downloads]")
        print("Downloading or verifying \(release.label)…")
        archive = try release.download(to: file(path.isEmpty ? "~/Downloads" : path))
    }
    let request = Preparation(release: release, archive: archive, runtime: runtime)
    if action == "build" {
        try chooseIntelApps()
        try request.assemble(for: nil, account: nil, intelApps: intelApps) { _ in }
        return
    }
    var sshKey = try options["--ssh-key"].map { try validatedSSHPublicKey(file($0)) }
    let sources = [archive] + [runtime, sshKey].compactMap { $0 }
    let drive = try selectDrive(sources)
    if drive.bytes >= Drive.minimumBytes(intelApps: true) { try chooseIntelApps() }
    else if intelApps { throw SetupError("--intel-apps requires a drive of at least 64 GB.") }
    var account = options["--account"]
    if account == nil && isatty(STDIN_FILENO) == 1 {
        if try pick("How do you want to create your account?", [
            "On the Pi, with Apple's Setup Assistant",
            "Now, as an administrator"
        ]) == 1 {
            account = try ask("What should the short account name be?")
            guard account?.isEmpty == false else { throw SetupError("An account name is required.") }
            autoLogin = try pick("Do you want the Pi to sign in automatically?", [
                "No, ask for the password",
                "Yes (anyone with the drive can access the account and recover its password)"
            ]) == 1
        }
        if !ssh {
            ssh = try pick("Do you want to turn on Remote Login (SSH)?", ["No", "Yes"]) == 1
        }
    }
    if let user = account, ssh, sshKey == nil && isatty(STDIN_FILENO) == 1 {
        let keys = discoveredSSHPublicKeys()
        let items = ["None, use only the password"]
            + keys.map { "~/.ssh/\($0.lastPathComponent)" }
            + ["Another key"]
        let choice = try pick("Which SSH public key do you want to add for \(user)?", items)
        if choice == items.count - 1 {
            let path = try ask("Where is the public key file (.pub)?")
            guard !path.isEmpty else { throw SetupError("A public key path is required.") }
            sshKey = try validatedSSHPublicKey(file(path))
        } else if choice > 0 {
            sshKey = try validatedSSHPublicKey(keys[choice - 1])
        }
    }
    var hdmiBoot = options["--hdmi-boot"] ?? "logo"
    if options["--hdmi-boot"] == nil && isatty(STDIN_FILENO) == 1 {
        let modes = ["logo", "verbose"]
        let choice = try pick("What should the display show while the Pi starts?", [
            "Pectin logo",
            "Verbose kernel text (-v)"
        ])
        hdmiBoot = modes[choice]
    }
    var uartLog = options["--uart-log"] ?? "brief"
    if options["--uart-log"] == nil && isatty(STDIN_FILENO) == 1 {
        if hdmiBoot == "verbose" {
            let modes = ["brief", "firmware", "off"]
            let choice = try pick("What should be logged over UART (serial port)?", [
                "Only startup errors (best choice if you're not sure)",
                "Startup errors and Pi firmware logs (for troubleshooting with a serial cable)",
                "Nothing"
            ])
            uartLog = modes[choice]
        } else {
            let modes = ["brief", "verbose", "off"]
            let choice = try pick("What should be logged over UART (serial port)?", [
                "Only startup errors (best choice if you're not sure)",
                "All kernel and firmware logs (for troubleshooting with a serial cable)",
                "Nothing"
            ])
            uartLog = modes[choice]
        }
    }
    if hdmiBoot == "verbose" && uartLog == "verbose" {
        throw SetupError("--hdmi-boot verbose cannot be combined with --uart-log verbose. Use firmware, brief, or off.")
    }
    var uartConsole = options["--uart-console"] ?? "debug"
    if (uartLog == "verbose" || uartLog == "firmware") && options["--uart-console"] == nil && isatty(STDIN_FILENO) == 1 {
        let ports = ["debug", "header"]
        let choice = try pick("Which UART connector do you want to use?", [
            "Debug connector (UART10)",
            "40-pin GPIO header, pins 6, 8 and 10 (apps can't use UART0)"
        ])
        uartConsole = ports[choice]
    }
    if uartLog == "off" && uartConsole == "header" {
        throw SetupError("--uart-console header requires UART logging to be enabled.")
    }
    var fanCurve = options["--fan-curve"] ?? "default"
    if options["--fan-curve"] == nil && isatty(STDIN_FILENO) == 1 {
        let curves = ["default", "quiet"]
        let choice = try pick("Which fan curve do you want to use?", [
            "Standard (50/60/67.5/75 °C)",
            "Quieter (55/65/72/78 °C)"
        ])
        fanCurve = curves[choice]
    }
    if autoLogin { print("Automatic login stores a recoverable password on the drive. Use a unique password.") }
    if ssh { print("Remote Login will accept SSH connections on the Pi.") }
    if let sshKey { print("SSH authorized_keys: \(sshKey.path)") }
    if hdmiBoot == "verbose" { print("HDMI startup display: verbose kernel text (-v).") }
    if uartLog == "verbose" { print("UART logging: full kernel and firmware logs.") }
    else if uartLog == "firmware" { print("UART logging: brief errors + Pi firmware logs.") }
    else if uartLog == "off" { print("UART logging: off.") }
    if uartConsole == "header" { print("UART connector: 40-pin GPIO header (GPIO14/15; UART0 disabled for apps).") }
    if fanCurve == "quiet" { print("Fan curve: quieter curve (55/65/72/78 °C).") }
    if intelApps { print("Intel apps: included, with Rosetta 2.") }
    print("Preparing \(release.label) for Raspberry Pi. The drive hasn't been changed.")
    try request.assemble(for: drive, account: account, autoLogin: autoLogin, ssh: ssh, sshKey: sshKey,
                         hdmiBoot: hdmiBoot, uartLog: uartLog, uartConsole: uartConsole, fanCurve: fanCurve,
                         intelApps: intelApps) { plan in
        guard try Drive.list(protecting: sources + [file(".")]).contains(drive) else {
            throw SetupError("The destination changed. Start over.")
        }
        if !verify { print("Drive verification is off. Write errors may go undetected.") }
        print("All data on the selected drive will be erased.")
        try confirm("ERASE", drive)
        try drive.write(plan, verify: verify)
    }
    print("Connect the drive to your Raspberry Pi and power it on.")
    print("First sign-in can pause halfway for several minutes while macOS prepares your account.")
    if let account {
        print("If the login screen appears, enter \(account) and the password you chose for the Pi.")
    }
}

do { try run(Array(CommandLine.arguments.dropFirst())) }
catch { FileHandle.standardError.write(Data("pectin-prepare: \(error.localizedDescription)\n".utf8)); exit(1) }
