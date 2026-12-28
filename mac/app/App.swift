import SP1Kit
import SwiftUI

@main
struct SP1App: App {
    @NSApplicationDelegateAdaptor private var delegate: AppDelegate

    var body: some Scene {
        MenuBarExtra {
            Panel(player: delegate.player, loginItem: delegate.loginItem, editor: delegate.editor)
        } label: {
            MenuBarIcon(player: delegate.player)
        }
        .menuBarExtraStyle(.window)
    }
}

@MainActor
final class AppDelegate: NSObject, NSApplicationDelegate {
    let player = Player()
    let loginItem = LoginItem()
    let editor = EditorState()

    func applicationWillTerminate(_ notification: Notification) { player.shutDown() }
}

private struct MenuBarIcon: View {
    let player: Player

    var body: some View {
        switch player.state {
        case .off: Image(systemName: "waveform.slash").accessibilityLabel("SP1, off")
        case .failed, .unheard: Image(systemName: "exclamationmark.triangle").accessibilityLabel("SP1, needs attention")
        default: Image(systemName: "waveform").accessibilityLabel("SP1, on")
        }
    }
}
