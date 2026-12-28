import Foundation
import SP1DSP

public struct Preset: Codable, Hashable, Identifiable, Sendable {
    public var name: String
    public var profile: Profile

    public var id: String { name }

    public init(name: String, profile: Profile) {
        self.name = name
        self.profile = profile
    }
}

extension Band {
    public static let gains = -12.0...12.0
    public static let frequencies = 20.0...20000.0
    public static let qs = 0.1...10.0

    public var hasGain: Bool { [.lowShelf, .peak, .highShelf].contains(kind) }

    /// The very filter the chain runs.
    var biquad: sp1_biquad_f32_t? {
        var out = sp1_biquad_f32_t()
        let designed = withUnsafePointer(to: cfg) { sp1_peq_design_biquad($0, Float(SP1_SAMPLE_RATE_HZ), &out) }
        return kind != .bypass && designed ? out : nil
    }
}

extension Profile {
    public static let bandCount = Int(SP1_PEQ_MAX_BANDS)
    public static let flat = Profile()

    /// The same sound with every band there to adjust: idle ones go to the octaves the others leave open.
    public var filled: Profile {
        guard bands.count < Self.bandCount else { return self }
        var out = self
        var open = (0..<Self.bandCount).map { 31.25 * pow(2, Double($0)) }
        while out.bands.count < Self.bandCount {
            let distance = { (frequency: Double) in
                out.bands.map { abs(log2($0.frequency / frequency)) }.min() ?? .infinity
            }
            let next = open.indices.max { distance(open[$0]) < distance(open[$1]) }!
            out.bands.append(Band(kind: .peak, frequency: open.remove(at: next).rounded(), gain: 0, q: 1.41))
        }
        out.bands.sort { $0.frequency < $1.frequency }
        return out
    }

    /// What the bands do together, in dB, without the preamp.
    public func response(at frequencies: [Double]) -> [Double] {
        let filters = bands.prefix(Self.bandCount).compactMap(\.biquad)
        return frequencies.map { frequency in
            let w = 2 * .pi * frequency / Double(SP1_SAMPLE_RATE_HZ)
            func power(_ c0: Double, _ c1: Double, _ c2: Double) -> Double {
                max(c0 * c0 + c1 * c1 + c2 * c2 + 2 * (c0 * c1 + c1 * c2) * cos(w) + 2 * c0 * c2 * cos(2 * w), 1e-12)
            }
            return filters.map { filter in
                10 * log10(power(Double(filter.b0), Double(filter.b1), Double(filter.b2))
                    / power(1, -Double(filter.a1_neg), -Double(filter.a2_neg)))
            }.reduce(0, +)
        }
    }
}
