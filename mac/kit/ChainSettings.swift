import Foundation
import SP1DSP

/// What the listener hears through. The SP1 has the same three, each with its own EQ slot and loudness reference.
public enum Route: String, Codable, CaseIterable, Sendable {
    case headphones = "hp", speakers = "spk", bluetooth = "bt"

    var output: sp1_output_mode_t {
        switch self {
        case .headphones: SP1_OUT_HP
        case .speakers: SP1_OUT_SPK
        case .bluetooth: SP1_OUT_BT_TX
        }
    }
}

public enum Spatial: String, Codable, CaseIterable, Sendable {
    case off, crossfeed, apple, dolby

    var mode: sp1_spatial_mode_t {
        switch self {
        case .off: SP1_SPATIAL_OFF
        case .crossfeed: SP1_SPATIAL_CROSSFEED
        case .apple: SP1_SPATIAL_APPLE
        case .dolby: SP1_SPATIAL_DOLBY
        }
    }
}

public enum Loudness: String, Codable, CaseIterable, Sendable {
    case off, apple, full

    var mode: sp1_loudness_mode_t {
        switch self {
        case .off: SP1_LOUDNESS_OFF
        case .apple: SP1_LOUDNESS_APPLE
        case .full: SP1_LOUDNESS_FULL
        }
    }
}

public struct Band: Codable, Hashable, Sendable {
    public enum Kind: String, Codable, Sendable {
        case lowShelf = "lsq", peak = "pk", highShelf = "hsq", lowPass = "lp", highPass = "hp", bypass
    }

    public var kind: Kind
    public var frequency: Double
    public var gain: Double
    public var q: Double

    enum CodingKeys: String, CodingKey {
        case kind, frequency = "freq-hz", gain = "gain-db", q
    }

    var cfg: sp1_peq_band_cfg_t {
        let type = switch kind {
        case .lowShelf: SP1_PEQ_LOW_SHELF
        case .peak: SP1_PEQ_PEAKING
        case .highShelf: SP1_PEQ_HIGH_SHELF
        case .lowPass: SP1_PEQ_LOW_PASS
        case .highPass: SP1_PEQ_HIGH_PASS
        case .bypass: SP1_PEQ_BYPASS
        }
        return sp1_peq_band_cfg_t(type: type, freq_hz: Float(frequency), gain_db: Float(gain), q: Float(q), enabled: kind != .bypass)
    }
}

public struct Profile: Codable, Hashable, Sendable {
    public var preamp = 0.0
    public var bands: [Band] = []

    public init(preamp: Double = 0, bands: [Band] = []) {
        self.preamp = preamp
        self.bands = bands
    }

    enum CodingKeys: String, CodingKey {
        case preamp = "preamp-db", bands
    }

    func cfg(bypassed: Bool) -> sp1_peq_profile_t {
        var out = sp1_peq_profile_t()
        out.preamp_db = Float(preamp)
        out.global_bypass = bypassed
        withUnsafeMutableBytes(of: &out.bands) { raw in
            for (slot, band) in zip(raw.bindMemory(to: sp1_peq_band_cfg_t.self).indices, bands) {
                raw.bindMemory(to: sp1_peq_band_cfg_t.self)[slot] = band.cfg
            }
        }
        return out
    }
}

public struct RouteSettings: Codable, Hashable, Sendable {
    public var slot = 0
    public var bypass = false
    public var referenceLevel = 80.0
}

public struct ChainSettings: Codable, Hashable, Sendable {
    public static let slotCount = Int(SP1_NUM_DEFAULT_PRESETS)

    public var slots = Array(repeating: Profile(), count: slotCount)
    public var headphones = RouteSettings()
    public var speakers = RouteSettings()
    public var bluetooth = RouteSettings()
    public var spatial = Spatial.off
    /// 1 is the tuned amount, 0 mixes the effect out and 2 doubles it.
    public var strength = 1.0
    public var low = 0.0
    public var mid = 0.0
    public var high = 0.0
    public var loudness = Loudness.off
    public var adaptive = false

    public init() {}

    public subscript(route: Route) -> RouteSettings {
        get {
            switch route {
            case .headphones: headphones
            case .speakers: speakers
            case .bluetooth: bluetooth
            }
        }
        set {
            switch route {
            case .headphones: headphones = newValue
            case .speakers: speakers = newValue
            case .bluetooth: bluetooth = newValue
            }
        }
    }

    var tone: [Double] { [low, mid, high] }

    /// The preamp all slots share stays in bypass too, so switching the EQ off does not change the level.
    var matchFloor: Float {
        let profiles = slots.map { $0.cfg(bypassed: false) }
        return sp1_match_floor_for(profiles, UInt32(profiles.count))
    }
}
