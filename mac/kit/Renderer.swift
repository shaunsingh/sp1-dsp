import SP1DSP
import SP1Host

/// Owns the C engine and keeps it in step with the settings. The audio thread only ever sees the finished coefficients.
@MainActor
public final class Renderer {
    let host: OpaquePointer
    private let panel: UnsafeMutablePointer<sp1_panel_t>
    private var applied: (settings: ChainSettings, route: Route)?

    public init?(sampleRate: Double) {
        guard let host = sp1_host_create(sampleRate) else { return nil }
        self.host = host
        panel = sp1_host_panel(host)
    }

    isolated deinit { sp1_host_destroy(host) }

    /// Only touches what changed: every new profile starts a crossfade.
    public func apply(_ settings: ChainSettings, route: Route, volume: Double) {
        let old = applied?.settings, wasRoute = applied?.route
        let output = settings[route], profile = settings.slots[output.slot].cfg(bypassed: output.bypass)

        if old?.slots != settings.slots { _ = sp1_panel_set_match_floor(panel, settings.matchFloor, nil) }
        if let old, let wasRoute, old.slots == settings.slots, old[wasRoute].slot == output.slot {
            if old[wasRoute].bypass != output.bypass { sp1_panel_set_bypass(panel, output.bypass) }
        } else {
            withUnsafePointer(to: profile) { sp1_panel_set_peq_profile(panel, $0) }
        }
        if old?.spatial != settings.spatial { sp1_panel_set_spatial_mode(panel, settings.spatial.mode) }
        if old?.strength != settings.strength { sp1_panel_set_strength(panel, Float(settings.strength), false) }
        for (band, gain) in settings.tone.enumerated() where old?.tone[band] != gain {
            sp1_panel_set_tone_db(panel, UInt8(band), Float(gain))
        }
        if old.map({ $0[wasRoute ?? route].referenceLevel }) != output.referenceLevel {
            sp1_panel_set_loudness_ref_spl(panel, Float(output.referenceLevel))
        }
        if old?.loudness != settings.loudness { sp1_panel_set_loudness_mode(panel, settings.loudness.mode) }
        if old?.adaptive != settings.adaptive { sp1_panel_set_adaptive(panel, settings.adaptive) }
        // last, the trim gives back whatever headroom the rest just took
        sp1_host_set_volume(host, Float(volume), route.output)
        applied = (settings, route)
    }

    /// Interleaved stereo, offline. While a device plays only its audio thread may render.
    public func render(_ samples: [Float]) -> [Float] {
        [Float](unsafeUninitializedCapacity: samples.count) { out, count in
            samples.withUnsafeBufferPointer { sp1_host_render(host, $0.baseAddress!, out.baseAddress!, UInt32(samples.count / 2)) }
            count = samples.count
        }
    }

    public var stats: sp1_host_stats_t { sp1_host_take_stats(host) }
}
