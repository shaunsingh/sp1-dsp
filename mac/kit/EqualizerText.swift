import Foundation

public enum EqualizerTextError: LocalizedError, Equatable {
    case noFilters
    case graphic
    case unsupported(String)
    case tooMany(Int)

    public var errorDescription: String? {
        switch self {
        case .noFilters: "There are no parametric EQ filters in this file."
        case .graphic: "This is a graphic EQ. SP1 needs the parametric one."
        case .unsupported(let line): "SP1 cannot read this filter: \(line)"
        case .tooMany(let count): "This file has \(count) filters, SP1 has \(Profile.bandCount)."
        }
    }

    public var recoverySuggestion: String? {
        self == .graphic ? "AutoEq has a file ending in “ParametricEQ.txt” for the same headphones." : nil
    }
}

extension Profile {
    /// Reads the text AutoEq, squig.link and Equalizer APO share:
    ///
    ///     Preamp: -4.1 dB
    ///     Filter 1: ON PK Fc 160 Hz Gain -2.5 dB Q 0.63
    public init(text: String) throws {
        self.init()
        var isGraphic = false
        for line in text.split(whereSeparator: \.isNewline).map({ $0.trimmingCharacters(in: .whitespaces) }) {
            if let match = line.firstMatch(of: /^(?i)preamp:\s*([-+]?[\d.]+)/), let gain = Double(match.1) {
                preamp = gain
            } else if line.firstMatch(of: /^(?i)filter\s*\d*:\s*on\s+(?!none)/) != nil {
                bands.append(try Band(line: line))
            } else if line.lowercased().hasPrefix("graphiceq:") {
                isGraphic = true
            }
        }
        guard !bands.isEmpty else { throw isGraphic ? EqualizerTextError.graphic : .noFilters }
        guard bands.count <= Self.bandCount else { throw EqualizerTextError.tooMany(bands.count) }
    }
}

extension Band {
    fileprivate init(line: String) throws {
        let number = { (name: String) in
            line.firstMatch(of: try! Regex("(?i)\\b\(name)\\s+([-+]?[\\d.]+)", as: (Substring, Substring).self)).flatMap { Double($0.1) }
        }
        let kinds: [String: Kind] = [
            "PK": .peak, "PEQ": .peak, "LS": .lowShelf, "LSC": .lowShelf, "LSQ": .lowShelf,
            "HS": .highShelf, "HSC": .highShelf, "HSQ": .highShelf, "LP": .lowPass, "LPQ": .lowPass, "HP": .highPass, "HPQ": .highPass,
        ]
        guard let name = line.firstMatch(of: /(?i):\s*on\s+(\w+)/)?.1, let kind = kinds[name.uppercased()],
              let frequency = number("Fc"), frequency > 0 else { throw EqualizerTextError.unsupported(line) }
        let width = number("Oct").map { 1 / (2 * sinh(log(2) / 2 * $0)) }
        let q = number("Q") ?? width ?? (kind == .peak ? nil : 0.5.squareRoot())
        guard let q, q > 0 else { throw EqualizerTextError.unsupported(line) }
        self.init(kind: kind, frequency: frequency, gain: number("Gain") ?? 0, q: q)
        guard !hasGain || number("Gain") != nil else { throw EqualizerTextError.unsupported(line) }
    }
}

extension Preset {
    /// Named after the file, without what AutoEq adds to it.
    public init(contentsOf url: URL) throws {
        let name = url.deletingPathExtension().lastPathComponent.replacing(/\s*(ParametricEQ|FixedBandEQ)$/, with: "")
        self.init(name: name, profile: try Profile(text: String(contentsOf: url, encoding: .utf8)))
    }
}
