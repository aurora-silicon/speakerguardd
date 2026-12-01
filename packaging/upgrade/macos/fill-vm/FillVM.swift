// SPDX-License-Identifier: MIT
// fill-vm: the smallest macOS virtual machine that runs the pinned macOS's
// own AudioDSP AudioUnit for collect-lsm2-fill (see README.md). Public
// Virtualization.framework API only. Built and ad-hoc signed on the owner's
// Mac by collect-lsm2-fill-vm; nothing here contains Apple data.
//
//   fill-vm check   IPSW|URL             can this Mac host the image? (prints host/guest versions)
//   fill-vm install IPSW VMDIR DISK_GIB  new VM in VMDIR (sparse disk), restored from IPSW
//   fill-vm run     VMDIR SHARE SECONDS [--gui] [--net]
//                                        boot it with SHARE as the macOS automount share; exits when
//                                        the guest powers off (0), or stops it after SECONDS (3).
//                                        No network unless --net (only Setup Assistant by hand may want it).
import AppKit
import Foundation
import Virtualization

func die(_ msg: String, _ code: Int32 = 1) -> Never {
    FileHandle.standardError.write("fill-vm: \(msg)\n".data(using: .utf8)!)
    exit(code)
}

func say(_ msg: String) { print("fill-vm: \(msg)"); fflush(stdout) }

func version(_ v: OperatingSystemVersion) -> String { "\(v.majorVersion).\(v.minorVersion).\(v.patchVersion)" }

func loadImage(_ path: String) -> VZMacOSRestoreImage {
    var out: Result<VZMacOSRestoreImage, Error>?
    // A local file, or Apple's https URL (load reads only the parts it needs).
    let url = path.hasPrefix("https://") ? URL(string: path)! : URL(fileURLWithPath: path)
    VZMacOSRestoreImage.load(from: url) { out = $0 }
    while out == nil { RunLoop.main.run(until: Date().addingTimeInterval(0.1)) }
    switch out! {
    case .success(let img): return img
    case .failure(let e): die("restore image unreadable: \(e.localizedDescription)")
    }
}

struct Paths {
    let dir: URL
    var disk: URL { dir.appendingPathComponent("disk.img") }
    var aux: URL { dir.appendingPathComponent("aux.img") }
    var hw: URL { dir.appendingPathComponent("hardware-model.bin") }
    var mid: URL { dir.appendingPathComponent("machine-id.bin") }
}

func configuration(_ p: Paths, hw: VZMacHardwareModel, mid: VZMacMachineIdentifier,
                   aux: VZMacAuxiliaryStorage, share: URL?, net: Bool = false) -> VZVirtualMachineConfiguration {
    let platform = VZMacPlatformConfiguration()
    platform.hardwareModel = hw
    platform.machineIdentifier = mid
    platform.auxiliaryStorage = aux
    let c = VZVirtualMachineConfiguration()
    c.platform = platform
    c.bootLoader = VZMacOSBootLoader()
    c.cpuCount = max(VZVirtualMachineConfiguration.minimumAllowedCPUCount,
                     min(4, ProcessInfo.processInfo.processorCount - 1))
    c.memorySize = max(VZVirtualMachineConfiguration.minimumAllowedMemorySize, UInt64(4) << 30)
    let gfx = VZMacGraphicsDeviceConfiguration()
    gfx.displays = [VZMacGraphicsDisplayConfiguration(widthInPixels: 1440, heightInPixels: 900, pixelsPerInch: 80)]
    c.graphicsDevices = [gfx]
    do {
        let att = try VZDiskImageStorageDeviceAttachment(url: p.disk, readOnly: false)
        c.storageDevices = [VZVirtioBlockDeviceConfiguration(attachment: att)]
    } catch { die("disk image: \(error.localizedDescription)") }
    // No network by default: the guest reads local files only, and an
    // offline guest cannot send anything anywhere.
    if net {
        let nic = VZVirtioNetworkDeviceConfiguration()
        nic.attachment = VZNATNetworkDeviceAttachment()
        c.networkDevices = [nic]
    }
    c.keyboards = [VZUSBKeyboardConfiguration()]
    c.pointingDevices = [VZUSBScreenCoordinatePointingDeviceConfiguration()]
    c.entropyDevices = [VZVirtioEntropyDeviceConfiguration()]
    if let share = share {
        let fs = VZVirtioFileSystemDeviceConfiguration(tag: VZVirtioFileSystemDeviceConfiguration.macOSGuestAutomountTag)
        fs.share = VZSingleDirectoryShare(directory: VZSharedDirectory(url: share, readOnly: false))
        c.directorySharingDevices = [fs]
    }
    do { try c.validate() } catch { die("VM configuration refused: \(error.localizedDescription)") }
    return c
}

func check(_ ipsw: String) -> VZMacOSConfigurationRequirements {
    let img = loadImage(ipsw)
    say("guest build \(img.buildVersion) (\(version(img.operatingSystemVersion))); host \(version(ProcessInfo.processInfo.operatingSystemVersion))")
    guard let req = img.mostFeaturefulSupportedConfiguration, req.hardwareModel.isSupported else {
        die("this Mac's macOS cannot host build \(img.buildVersion) in a VM", 4)
    }
    say("host supported; guest needs >= \(req.minimumSupportedCPUCount) CPUs, \(req.minimumSupportedMemorySize >> 20) MiB")
    return req
}

func install(_ ipsw: String, _ dir: String, _ gib: UInt64) {
    let req = check(ipsw)
    let p = Paths(dir: URL(fileURLWithPath: dir))
    let fm = FileManager.default
    if fm.fileExists(atPath: dir) { die("\(dir) exists") }
    do { try fm.createDirectory(at: p.dir, withIntermediateDirectories: false, attributes: [.posixPermissions: 0o700]) }
    catch { die("\(error.localizedDescription)") }
    // A sparse file: APFS allocates only what the guest writes.
    guard fm.createFile(atPath: p.disk.path, contents: nil), let fh = try? FileHandle(forWritingTo: p.disk) else {
        die("cannot create \(p.disk.path)")
    }
    do { try fh.truncate(atOffset: gib << 30); try fh.close() } catch { die("disk image: \(error.localizedDescription)") }
    let mid = VZMacMachineIdentifier()
    let aux: VZMacAuxiliaryStorage
    do {
        aux = try VZMacAuxiliaryStorage(creatingStorageAt: p.aux, hardwareModel: req.hardwareModel, options: [])
        try req.hardwareModel.dataRepresentation.write(to: p.hw)
        try mid.dataRepresentation.write(to: p.mid)
    } catch { die("VM files: \(error.localizedDescription)") }
    let vm = VZVirtualMachine(configuration: configuration(p, hw: req.hardwareModel, mid: mid, aux: aux, share: nil))
    let inst = VZMacOSInstaller(virtualMachine: vm, restoringFromImageAt: URL(fileURLWithPath: ipsw))
    var last = -1
    let obs = inst.progress.observe(\.fractionCompleted, options: [.new]) { prog, _ in
        let pct = Int(prog.fractionCompleted * 100)
        if pct / 5 != last / 5 { last = pct; say("install \(pct)%") }
    }
    var done: Result<Void, Error>?
    inst.install { done = $0 }
    while done == nil { RunLoop.main.run(until: Date().addingTimeInterval(0.5)) }
    obs.invalidate()
    if case .failure(let e) = done! { die("install failed: \(e.localizedDescription)", 5) }
    say("installed in \(dir)")
}

final class Runner: NSObject, VZVirtualMachineDelegate {
    var finished: Int32?
    func guestDidStop(_ vm: VZVirtualMachine) { say("guest powered off"); finished = 0 }
    func virtualMachine(_ vm: VZVirtualMachine, didStopWithError error: Error) {
        say("VM stopped: \(error.localizedDescription)"); finished = 6
    }
}

func run(_ dir: String, _ share: String, _ seconds: Double, gui: Bool, net: Bool) {
    let p = Paths(dir: URL(fileURLWithPath: dir))
    guard let hwData = try? Data(contentsOf: p.hw), let hw = VZMacHardwareModel(dataRepresentation: hwData),
          let midData = try? Data(contentsOf: p.mid), let mid = VZMacMachineIdentifier(dataRepresentation: midData)
    else { die("\(dir) is not a fill-vm VM") }
    let aux = VZMacAuxiliaryStorage(url: p.aux)
    let vm = VZVirtualMachine(configuration: configuration(p, hw: hw, mid: mid, aux: aux,
                                                           share: URL(fileURLWithPath: share), net: net))
    let runner = Runner()
    vm.delegate = runner
    var window: NSWindow?
    if gui {
        NSApplication.shared.setActivationPolicy(.regular)
        let view = VZVirtualMachineView()
        view.virtualMachine = vm
        view.capturesSystemKeys = true
        let w = NSWindow(contentRect: NSRect(x: 0, y: 0, width: 1440, height: 900),
                         styleMask: [.titled, .resizable, .miniaturizable], backing: .buffered, defer: false)
        w.title = "fill-vm (pinned macOS for the speaker readback)"
        w.contentView = view
        w.center()
        w.makeKeyAndOrderFront(nil)
        NSApplication.shared.activate(ignoringOtherApps: true)
        window = w
    }
    var started: Result<Void, Error>?
    vm.start { started = $0 }
    let deadline = Date().addingTimeInterval(seconds)
    while started == nil { pump(gui) }
    if case .failure(let e) = started! { die("VM did not start: \(e.localizedDescription)", 6) }
    say("VM running (\(gui ? "window" : "headless")), up to \(Int(seconds)) s")
    while runner.finished == nil && Date() < deadline { pump(gui) }
    if runner.finished == nil {
        say("time limit reached: stopping the VM")
        var stopped = false
        vm.stop { _ in stopped = true }
        while !stopped { pump(gui) }
        _ = window
        exit(3)
    }
    exit(runner.finished!)
}

func pump(_ gui: Bool) {
    if gui, let ev = NSApplication.shared.nextEvent(matching: .any, until: Date().addingTimeInterval(0.2),
                                                       inMode: .default, dequeue: true) {
        NSApplication.shared.sendEvent(ev)
    } else {
        RunLoop.main.run(until: Date().addingTimeInterval(0.2))
    }
}

let args = CommandLine.arguments
switch (args.count > 1 ? args[1] : "", args.count) {
case ("check", 3): _ = check(args[2])
case ("install", 5):
    guard let gib = UInt64(args[4]), gib >= 24 else { die("DISK_GIB: a number >= 24", 2) }
    install(args[2], args[3], gib)
case ("run", 5...7):
    let flags = Set(args.dropFirst(5))
    if !flags.isSubset(of: ["--gui", "--net"]) { die("run: unknown flag", 2) }
    guard let secs = Double(args[4]), secs > 0 else { die("SECONDS: a positive number", 2) }
    run(args[2], args[3], secs, gui: flags.contains("--gui"), net: flags.contains("--net"))
default: die("usage: fill-vm check IPSW | install IPSW VMDIR DISK_GIB | run VMDIR SHARE SECONDS [--gui] [--net]", 2)
}
