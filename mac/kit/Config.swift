import Foundation

/// The parts of an evaluated `sp.fnl` that mean something on a Mac, as `spcli eval --json` prints them.
struct Config: Decodable {
    struct Loud: Decodable {
        var mode: Loudness
        var reference: Double
        var adaptive: Bool

        enum CodingKeys: String, CodingKey {
            case mode, reference = "ref-spl", adaptive
        }
    }

    struct Out: Decodable {
        var slot: Int
        var bypass: Bool
        var reference: Double

        enum CodingKeys: String, CodingKey {
            case slot, bypass, reference = "ref-spl"
        }
    }

    var slot: Int
    var bypass: Bool
    var spatial: Spatial
    var loudness: Loud
    var routes: [String: Out?]
    var slots: [String: Profile]

    /// An output the file does not name uses the slot and bypass at the top level. Faders are not part of a config.
    func apply(to settings: inout ChainSettings) {
        settings.slots = (0..<ChainSettings.slotCount).map { slots[String($0)] ?? Profile() }
        settings.spatial = spatial
        settings.loudness = loudness.mode
        settings.adaptive = loudness.adaptive
        for route in Route.allCases {
            let out = routes[route.rawValue].flatMap(\.self) ?? Out(slot: slot, bypass: bypass, reference: loudness.reference)
            settings[route] = RouteSettings(slot: min(max(out.slot, 0), ChainSettings.slotCount - 1),
                                            bypass: out.bypass, referenceLevel: out.reference)
        }
    }
}

public enum ConfigError: LocalizedError {
    case noEvaluator
    case rejected(String)

    public var errorDescription: String? {
        switch self {
        case .noEvaluator: "Opening a .fnl file needs spcli."
        case .rejected(let reason): reason
        }
    }

    public var recoverySuggestion: String? {
        switch self {
        case .noEvaluator: "Install it with “cargo install --path cli”, or open the output of “spcli eval sp.fnl --json”."
        case .rejected: nil
        }
    }
}

public enum ConfigFile {
    /// Fennel goes through `spcli`, so a file means the same here as on the device. JSON is its output.
    public static func load(_ url: URL, into settings: ChainSettings) async throws -> ChainSettings {
        let json = url.pathExtension == "json" ? try Data(contentsOf: url) : try await evaluate(url)
        var settings = settings
        try JSONDecoder().decode(Config.self, from: json).apply(to: &settings)
        return settings
    }

    static var evaluator: URL? {
        let home = FileManager.default.homeDirectoryForCurrentUser
        let installed = [home.appending(path: ".cargo/bin"), URL(filePath: "/opt/homebrew/bin"), URL(filePath: "/usr/local/bin")]
        return ([Bundle.main.url(forAuxiliaryExecutable: "spcli")] + installed.map { $0.appending(path: "spcli") })
            .compactMap(\.self)
            .first { FileManager.default.isExecutableFile(atPath: $0.path) }
    }

    @concurrent
    private static func evaluate(_ url: URL) async throws -> Data {
        guard let evaluator else { throw ConfigError.noEvaluator }
        let process = Process(), output = Pipe()
        // a file of its own, a full pipe nobody reads would stall it
        let log = FileManager.default.temporaryDirectory.appending(path: "sp1-\(UUID().uuidString).log")
        FileManager.default.createFile(atPath: log.path, contents: nil)
        defer { try? FileManager.default.removeItem(at: log) }
        process.executableURL = evaluator
        process.arguments = ["eval", url.path, "--json"]
        process.standardOutput = output
        process.standardError = try FileHandle(forWritingTo: log)
        try process.run()
        let json = try output.fileHandleForReading.readToEnd() ?? Data()
        process.waitUntilExit()
        guard process.terminationStatus == 0 else {
            let reason = (try? String(contentsOf: log, encoding: .utf8)) ?? ""
            throw ConfigError.rejected(reason.trimmingCharacters(in: .whitespacesAndNewlines))
        }
        return json
    }
}
