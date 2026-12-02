#include <doctest/doctest.h>

#include <QApplication>
#include <QTest>

#include "common/app_services.h"
#include "common/multiplayer_service.h"
#include "gui_support.h"
#include "shell/main_window.h"
#include "shell/multiplayer_panel.h"
#include "shell/page_factory.h"
#include "test_support.h"
#ifdef WPIEMU_HAS_CLIENT_UI
#include "client/client_window.h"
#endif

using namespace wpiemu;
using namespace wpiemu::app;
using namespace wpiemu::app::testing;

TEST_CASE("Multiplayer UI is hidden behind the Experimental setting by default and reveals when enabled") {
    GuiEnvironment env;
    CHECK_FALSE(env.services->settings().data().experimentalMultiplayer);

    ShellController controller(*env.services);
    MainWindow win(*env.services, controller, env.ui, createShellPages(*env.services, env.ui, &controller));
    CHECK_FALSE(win.multiplayerAction()->isVisible());

    AppSettingsData next = env.services->settings().data();
    next.experimentalMultiplayer = true;
    env.services->settings().update(next);
    CHECK(win.multiplayerAction()->isVisible());
}

TEST_CASE("MultiplayerPanelModel hosts a direct match and simplified ClientWindow joins over UDP loopback") {
    GuiEnvironment env;

    sdk::RobotConfig cfg;
    cfg.name = "HostBot";
    cfg.chassis.massKg = 52.f;
    cfg.chassis.sizeM = {0.75f, 0.75f, 0.22f};
    cfg.chassis.comHeightM = 0.18f;

    MultiplayerPanelModel hostModel(*env.services);
    REQUIRE(hostModel.startHosting(QStringLiteral("Host"), false, QString(), 0, true, QString(), cfg,
                                   QStringLiteral("127.0.0.1"))
                .ok());
    CHECK(hostModel.hosting());
    const QString invite = hostModel.inviteLink();
    CHECK(invite.startsWith(QStringLiteral("wpiemu://direct/127.0.0.1:")));

#ifdef WPIEMU_HAS_CLIENT_UI
    host::HostMatchRegistries regs{&env.services->plugins(), &env.services->mechanisms(),
                                   &env.services->drivetrains(), &env.services->tireModels(), nullptr, nullptr};
    client::ClientWindow clientWin(regs, QStringLiteral(WPIEMU_APP_VERSION));
    clientWin.inviteEdit()->setText(invite);
    clientWin.joinButton()->click();
    CHECK(clientWin.pages()->currentIndex() == 1);

    const bool joined = waitFor([&]() {
        return clientWin.runtimeHost().sessionState() == host::ClientSessionState::Joined;
    }, 3000);
    REQUIRE(joined);
    CHECK(hostModel.roster().size() == 2);

    clientWin.readyButton()->click();
    const bool ready = waitFor([&]() { return hostModel.allPlayersReady(); }, 2000);
    REQUIRE(ready);
    CHECK(hostModel.startMatch());
    CHECK(hostModel.matchPhase() != core::match::MatchPhase::Lobby);

    clientWin.runtimeHost().disconnectMatch();
#endif
    hostModel.stopHosting();
}
