// swift-tools-version: 6.2
import PackageDescription

// same floating point contract as the firmware and the host checks
let dsp: [CSetting] = [.unsafeFlags(["-O3", "-ffp-contract=off"])]

let package = Package(
    name: "SP1",
    platforms: [.macOS(.v15)],
    products: [.executable(name: "SP1", targets: ["SP1"])],
    targets: [
        .target(
            name: "SP1DSP",
            path: "dsp",
            exclude: ["m4f"],
            sources: ["ahead.c", "atmos.c", "chain.c", "loudness.c", "peq.c", "spatial.c"],
            publicHeadersPath: ".",
            cSettings: dsp
        ),
        .target(name: "SP1Host", dependencies: ["SP1DSP"], path: "mac/host", cSettings: dsp),
        .target(name: "SP1Kit", dependencies: ["SP1DSP", "SP1Host"], path: "mac/kit"),
        .executableTarget(name: "SP1", dependencies: ["SP1Kit"], path: "mac/app", exclude: ["Info.plist"]),
        .testTarget(name: "SP1Tests", dependencies: ["SP1DSP", "SP1Host", "SP1Kit"], path: "mac/tests"),
    ]
)
