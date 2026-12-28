import Observation
import ServiceManagement

@MainActor
@Observable
final class LoginItem {
    private(set) var isEnabled = SMAppService.mainApp.status == .enabled

    func set(_ wanted: Bool) throws {
        defer { isEnabled = SMAppService.mainApp.status == .enabled }
        if wanted { try SMAppService.mainApp.register() } else { try SMAppService.mainApp.unregister() }
    }
}
