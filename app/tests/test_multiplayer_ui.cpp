#include <doctest/doctest.h>

#include <QApplication>
#include <QSettings>
#include <QTemporaryDir>
#include <QTest>

#include "common/app_services.h"
#include "common/multiplayer_service.h"
#include "gui_support.h"
#ifdef WPIEMU_APP_HAS_RUNVIEW
#include "runview/run_page.h"
#endif
#include "shell/main_window.h"
#include "shell/multiplayer_panel.h"
#include "shell/page_factory.h"
#include "shell/settings_dialog.h"
#include "test_support.h"
#include "ui/relay_presets.h"
#ifdef WPIEMU_HAS_CLIENT_UI
#include "client/client_window.h"
#endif

using namespace wpiemu;
using namespace wpiemu::app;
using namespace wpiemu::app::testing;

TEST_CASE("Remote match UI is enabled by default on the production relay server without an Experimental toggle") {
    GuiEnvironment env;
    CHECK(env.services->settings().data().relayPreset == static_cast<int>(ui::RelayPreset::Production));
    CHECK(env.services->multiplayer().configuredRelayPreset() == static_cast<int>(ui::RelayPreset::Production));

    ShellController controller(*env.services);
    MainWindow win(*env.services, controller, env.ui, createShellPages(*env.services, env.ui, &controller));
    CHECK(win.multiplayerAction()->isVisible());

    SettingsDialog settingsDlg(env.services->settings(), env.services->probe(), env.ui);
    for (const QCheckBox* cb : settingsDlg.findChildren<QCheckBox*>()) {
        CHECK_FALSE(cb->text().contains(QStringLiteral("experimental"), Qt::CaseInsensitive));
    }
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
    QTemporaryDir tmpSettings;
    host::HostMatchRegistries regs{&env.services->plugins(), &env.services->mechanisms(),
                                   &env.services->drivetrains(), &env.services->tireModels(), nullptr, nullptr};
    client::ClientWindow clientWin(regs, QStringLiteral(WPIEMU_APP_VERSION), nullptr,
                                   tmpSettings.filePath(QStringLiteral("loopback.ini")));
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

TEST_CASE("Multiplayer UI hides raw relay endpoints unless Custom server is selected and uses clean room codes") {
    GuiEnvironment env;

    // Settings dialog: preset labels must not expose internal Azure hostnames, and custom host stays hidden by default.
    SettingsDialog settingsDlg(env.services->settings(), env.services->probe(), env.ui);
    for (int i = 0; i < settingsDlg.relayPresetCombo()->count(); ++i) {
        CHECK_FALSE(settingsDlg.relayPresetCombo()->itemText(i).contains(QStringLiteral("azurecontainer.io")));
    }
    CHECK(settingsDlg.customRelayHostEdit()->isHidden());
    settingsDlg.relayPresetCombo()->setCurrentIndex(settingsDlg.relayPresetCombo()->findData(2));
    CHECK_FALSE(settingsDlg.customRelayHostEdit()->isHidden());

    // MultiplayerDialog: custom server widget hidden by default; hosting with built-in relay exposes clean room code only.
    MultiplayerDialog mpDlg(*env.services);
    for (int i = 0; i < mpDlg.hostConnectionCombo()->count(); ++i) {
        CHECK_FALSE(mpDlg.hostConnectionCombo()->itemText(i).contains(QStringLiteral("azurecontainer.io")));
    }
    CHECK(mpDlg.hostCustomServerWidget()->isHidden());
    mpDlg.hostConnectionCombo()->setCurrentIndex(mpDlg.hostConnectionCombo()->findData(1));
    CHECK_FALSE(mpDlg.hostCustomServerWidget()->isHidden());

    sdk::RobotConfig cfg;
    cfg.name = "RoomCodeBot";
    cfg.chassis.massKg = 52.f;
    cfg.chassis.sizeM = {0.75f, 0.75f, 0.22f};
    cfg.chassis.comHeightM = 0.18f;
    REQUIRE(mpDlg.model()
                .startHosting(QStringLiteral("Host"), true, QStringLiteral("127.0.0.1"), 7777, true, QString(), cfg,
                              QString(), /*customRelay=*/false)
                .ok());
    CHECK(mpDlg.model().hostingWithBuiltInRelay());
    const QString shared = mpDlg.model().shareCode();
    CHECK_FALSE(shared.isEmpty());
    CHECK_FALSE(shared.contains(QStringLiteral("wpiemu://")));
    CHECK_FALSE(shared.contains(QStringLiteral("azurecontainer.io")));
    CHECK(shared == mpDlg.model().roomCode());
    CHECK(shared.size() <= 5);
    mpDlg.model().stopHosting();

#ifdef WPIEMU_HAS_CLIENT_UI
    QTemporaryDir tmpSettings;
    host::HostMatchRegistries regs{&env.services->plugins(), &env.services->mechanisms(),
                                   &env.services->drivetrains(), &env.services->tireModels(), nullptr, nullptr};
    client::ClientWindow clientWin(regs, QStringLiteral(WPIEMU_APP_VERSION), nullptr,
                                   tmpSettings.filePath(QStringLiteral("endpoints.ini")));
    for (int i = 0; i < clientWin.relayPresetCombo()->count(); ++i) {
        CHECK_FALSE(clientWin.relayPresetCombo()->itemText(i).contains(QStringLiteral("azurecontainer.io")));
    }
    clientWin.relayPresetCombo()->setCurrentIndex(clientWin.relayPresetCombo()->findData(0));
    CHECK(clientWin.customServerWidget()->isHidden());
    clientWin.relayPresetCombo()->setCurrentIndex(clientWin.relayPresetCombo()->findData(2));
    CHECK_FALSE(clientWin.customServerWidget()->isHidden());
#endif
}

TEST_CASE("Development relay option is shown only on dev builds; prod builds default to Production automatically") {
    CHECK(ui::isDevBuild("0.0.0"));
    CHECK(ui::isDevBuild("0.1.0-dev"));
    CHECK_FALSE(ui::isDevBuild("1.0.0"));
    CHECK_FALSE(ui::isDevBuild("0.9.4-rc1"));
    CHECK(ui::effectiveRelayPreset(1, "0.0.0") == ui::RelayPreset::Development);
    CHECK(ui::effectiveRelayPreset(1, "1.0.0") == ui::RelayPreset::Production);
    CHECK(ui::effectiveRelayPreset(2, "1.0.0") == ui::RelayPreset::Custom);

    // Dev build: SettingsDialog & ClientWindow show Development preset
    GuiEnvironment devEnv;
    SettingsDialog devSettings(devEnv.services->settings(), devEnv.services->probe(), devEnv.ui, nullptr, nullptr,
                               QStringLiteral("0.0.0"));
    CHECK(devSettings.relayPresetCombo()->findData(static_cast<int>(ui::RelayPreset::Development)) >= 0);

    // Prod build: SettingsDialog hides Development and coerces any persisted Development setting to Official (Production)
    AppSettingsData staleDev = devEnv.services->settings().data();
    staleDev.relayPreset = static_cast<int>(ui::RelayPreset::Development);
    devEnv.services->settings().update(staleDev);

    SettingsDialog prodSettings(devEnv.services->settings(), devEnv.services->probe(), devEnv.ui, nullptr, nullptr,
                                QStringLiteral("1.2.3"));
    CHECK(prodSettings.relayPresetCombo()->findData(static_cast<int>(ui::RelayPreset::Development)) == -1);
    CHECK(prodSettings.relayPresetCombo()->currentData().toInt() == static_cast<int>(ui::RelayPreset::Production));

    AppServicesOptions prodOpts;
    prodOpts.store = std::make_unique<MemoryKeyValueStore>();
    prodOpts.appVersion = QStringLiteral("1.2.3");
    prodOpts.demo = true;
    AppServices prodServices(std::move(prodOpts));
    AppSettingsData prodData = prodServices.settings().data();
    prodData.relayPreset = static_cast<int>(ui::RelayPreset::Development);
    prodServices.settings().update(prodData);
    CHECK_FALSE(prodServices.multiplayer().isDevBuild());
    CHECK(prodServices.multiplayer().configuredRelayPreset() == static_cast<int>(ui::RelayPreset::Production));
    CHECK(prodServices.multiplayer().configuredRelayHost() == QString::fromStdString(ui::productionRelayHost()));

#ifdef WPIEMU_HAS_CLIENT_UI
    QTemporaryDir tmpSettings;
    const QString iniPath = tmpSettings.filePath(QStringLiteral("prod_client.ini"));
    {
        QSettings seed(iniPath, QSettings::IniFormat);
        seed.setValue(QStringLiteral("client/relayPreset"), static_cast<int>(ui::RelayPreset::Development));
        seed.sync();
    }
    host::HostMatchRegistries regs{&devEnv.services->plugins(), &devEnv.services->mechanisms(),
                                   &devEnv.services->drivetrains(), &devEnv.services->tireModels(), nullptr, nullptr};
    client::ClientWindow devClient(regs, QStringLiteral("0.0.0"), nullptr,
                                   tmpSettings.filePath(QStringLiteral("dev_client.ini")));
    CHECK(devClient.relayPresetCombo()->findData(static_cast<int>(ui::RelayPreset::Development)) >= 0);

    client::ClientWindow prodClient(regs, QStringLiteral("1.2.3"), nullptr, iniPath);
    CHECK(prodClient.relayPresetCombo()->findData(static_cast<int>(ui::RelayPreset::Development)) == -1);
    CHECK(prodClient.relayPresetCombo()->currentData().toInt() == static_cast<int>(ui::RelayPreset::Production));
#endif
}

TEST_CASE("MainWindow reuses the single RunPage for multiplayer, starts matches from DS, and shows server-controlled DS for clients") {
    GuiEnvironment hostEnv;
    ShellController hostController(*hostEnv.services);
    MainWindow hostWin(*hostEnv.services, hostController, hostEnv.ui,
                       createShellPages(*hostEnv.services, hostEnv.ui, &hostController));
    CHECK(hostWin.currentPage() == MainWindow::PageId::Welcome);

#ifdef WPIEMU_APP_HAS_RUNVIEW
    const auto runPages = hostWin.findChildren<runview::RunPage*>();
    REQUIRE(runPages.size() == 1);
    auto* hostRun = runPages.front();
    CHECK(hostRun->multiplayerPresentation() == runview::DriverStationPresentation::Solo);
#endif

    hostWin.showMultiplayerDialog();
    REQUIRE(hostWin.multiplayerDialog() != nullptr);
    for (const QCheckBox* cb : hostWin.multiplayerDialog()->findChildren<QCheckBox*>()) {
        CHECK_FALSE(cb->text().contains(QStringLiteral("Run robot code"), Qt::CaseInsensitive));
    }
    // Pre-match setup dialog has no lobby roster, start position, or alliance selectors; Join tab exposes Direct IP (LAN/VPN).
    CHECK(hostWin.multiplayerDialog()->findChildren<QListWidget*>().isEmpty());
    for (const QLabel* lbl : hostWin.multiplayerDialog()->findChildren<QLabel*>()) {
        CHECK_FALSE(lbl->text().contains(QStringLiteral("Start position"), Qt::CaseInsensitive));
        CHECK_FALSE(lbl->text().contains(QStringLiteral("Alliance"), Qt::CaseInsensitive));
    }
    REQUIRE(hostWin.multiplayerDialog()->joinConnectionCombo() != nullptr);
    REQUIRE(hostWin.multiplayerDialog()->joinDirectIpWidget() != nullptr);
    CHECK(hostWin.multiplayerDialog()->joinDirectIpWidget()->isHidden());
    hostWin.multiplayerDialog()->joinConnectionCombo()->setCurrentIndex(
        hostWin.multiplayerDialog()->joinConnectionCombo()->findData(2));
    CHECK_FALSE(hostWin.multiplayerDialog()->joinDirectIpWidget()->isHidden());

    sdk::RobotConfig cfg = hostEnv.services->multiplayer().activeRobotConfig();
    REQUIRE(hostEnv.services->multiplayer()
                .startHosting(QStringLiteral("Host"), false, QString(), 0, true, QString(), cfg,
                              QStringLiteral("127.0.0.1"))
                .ok());
    CHECK(hostWin.currentPage() == MainWindow::PageId::Run);
    CHECK(hostWin.multiplayerDialog()->isHidden());
    CHECK(hostEnv.services->multiplayer().runtimeHost().latestSnapshot() != nullptr);

    // Once inside the match, Lobby & Roster opens a separate MatchLobbyDialog with room code & live roster.
    hostWin.showMatchLobbyDialog();
    REQUIRE(hostWin.matchLobbyDialog() != nullptr);
    CHECK_FALSE(hostWin.matchLobbyDialog()->shareCodeEdit()->text().isEmpty());
    CHECK(hostWin.matchLobbyDialog()->rosterList()->count() == 1);
    hostWin.matchLobbyDialog()->hide();

#ifdef WPIEMU_APP_HAS_RUNVIEW
    CHECK(hostRun->multiplayerPresentation() == runview::DriverStationPresentation::MultiplayerHost);
    CHECK(hostRun->driverStationPanel()->enableButton()->isEnabled());
    // Copy room code button appears in the top app bar when hosting, and Match dropdown is an overlay on the 3D view.
    REQUIRE(hostWin.copyRoomCodeButton() != nullptr);
    CHECK(hostWin.copyRoomCodeButton()->isVisibleTo(&hostWin));
    REQUIRE(hostRun->matchButton() != nullptr);
    CHECK(hostRun->matchButton()->isVisibleTo(hostRun->viewport()));
#endif

    // Connect a second wpiemu_app instance (emulator client) via Direct IP (room code + target IP:port)!
    GuiEnvironment clientEnv;
    ShellController clientController(*clientEnv.services);
    MainWindow clientWin(*clientEnv.services, clientController, clientEnv.ui,
                         createShellPages(*clientEnv.services, clientEnv.ui, &clientController));
    const auto parsedDirect = net::InviteLink::parse(hostEnv.services->multiplayer().inviteLink().toStdString());
    REQUIRE(parsedDirect.ok());
    REQUIRE(clientEnv.services->multiplayer()
                .joinAsEmulator(hostEnv.services->multiplayer().roomCode(), QStringLiteral("EmuClient"),
                                sdk::Alliance::Blue, cfg, QStringLiteral("127.0.0.1"), parsedDirect.value().port,
                                std::nullopt, QString(), /*directIp=*/true)
                .ok());
    CHECK(clientWin.currentPage() == MainWindow::PageId::Run);

#ifdef WPIEMU_APP_HAS_RUNVIEW
    const auto clientRuns = clientWin.findChildren<runview::RunPage*>();
    REQUIRE(clientRuns.size() == 1);
    auto* clientRun = clientRuns.front();
    CHECK(clientRun->multiplayerPresentation() == runview::DriverStationPresentation::MultiplayerEmulator);
    CHECK_FALSE(clientRun->driverStationPanel()->enableButton()->isEnabled());
    CHECK_FALSE(clientRun->driverStationPanel()->eStopButton()->isEnabled());
    CHECK(clientRun->driverStationPanel()->remoteBannerLabel()->text().contains(QStringLiteral("controlled by match host")));

    const bool joined = waitFor([&]() { return hostEnv.services->multiplayer().roster().size() == 2; }, 3000);
    REQUIRE(joined);

    // Host can select untimed Teleop or Auto right from the Run view DS without waiting for Ready!
    CHECK(hostRun->driverStationPanel()->modeButton(runview::DsMode::Teleop)->isEnabled());
    CHECK(hostRun->driverStationPanel()->modeButton(runview::DsMode::Auto)->isEnabled());
    hostRun->driverStationPanel()->modeButton(runview::DsMode::Teleop)->click();
    QCoreApplication::processEvents();
    CHECK(hostRun->driverStationPanel()->enableButton()->isEnabled());
    hostRun->driverStationPanel()->enableButton()->click();
    CHECK(hostEnv.services->multiplayer().matchPhase() == core::match::MatchPhase::FreeTeleop);
    const bool clientInTeleop =
        waitFor([&]() { return clientEnv.services->multiplayer().matchPhase() == core::match::MatchPhase::FreeTeleop; }, 2000);
    CHECK(clientInTeleop);

    // Clicking Disable returns both host and client cleanly to Lobby, then Auto mode enables FreeAuto!
    hostRun->driverStationPanel()->enableButton()->click();
    CHECK(hostEnv.services->multiplayer().matchPhase() == core::match::MatchPhase::Lobby);
    hostRun->driverStationPanel()->modeButton(runview::DsMode::Auto)->click();
    QCoreApplication::processEvents();
    hostRun->driverStationPanel()->enableButton()->click();
    CHECK(hostEnv.services->multiplayer().matchPhase() == core::match::MatchPhase::FreeAuto);
    hostRun->driverStationPanel()->enableButton()->click();
    CHECK(hostEnv.services->multiplayer().matchPhase() == core::match::MatchPhase::Lobby);

    // Switch back to Practice: wait for client to return to Lobby before clicking Ready, then host clicks Start Match!
    hostRun->driverStationPanel()->modeButton(runview::DsMode::Practice)->click();
    QCoreApplication::processEvents();
    const bool clientBackInLobby = waitFor([&]() {
        return clientEnv.services->multiplayer().matchPhase() == core::match::MatchPhase::Lobby &&
               clientRun->driverStationPanel()->readyButton()->isEnabled();
    }, 2000);
    REQUIRE(clientBackInLobby);
    clientRun->driverStationPanel()->readyButton()->click();
    const bool ready = waitFor([&]() {
        return hostEnv.services->multiplayer().allPlayersReady() &&
               hostRun->driverStationPanel()->enableButton()->isEnabled();
    }, 2000);
    REQUIRE(ready);

    hostRun->driverStationPanel()->enableButton()->click();
    CHECK(hostEnv.services->multiplayer().matchPhase() != core::match::MatchPhase::Lobby);
#endif

#ifdef WPIEMU_HAS_CLIENT_UI
    // Simplified standalone client uses the SimplifiedClient DS presentation (hides full mode & debug stats rows).
    QTemporaryDir tmpSettings;
    host::HostMatchRegistries regs{&hostEnv.services->plugins(), &hostEnv.services->mechanisms(),
                                   &hostEnv.services->drivetrains(), &hostEnv.services->tireModels(), nullptr, nullptr};
    client::ClientWindow simpleWin(regs, QStringLiteral(WPIEMU_APP_VERSION), nullptr,
                                   tmpSettings.filePath(QStringLiteral("simple_ds.ini")));
    REQUIRE(simpleWin.runPage() != nullptr);
    for (const QLabel* lbl : simpleWin.pages()->widget(0)->findChildren<QLabel*>()) {
        CHECK_FALSE(lbl->text().contains(QStringLiteral("alliance"), Qt::CaseInsensitive));
    }
    CHECK(simpleWin.runPage()->multiplayerPresentation() == runview::DriverStationPresentation::SimplifiedClient);
    auto* simpleDs = simpleWin.runPage()->driverStationPanel();
    CHECK_FALSE(simpleDs->enableButton()->isVisibleTo(simpleDs));
    CHECK_FALSE(simpleDs->modeButton(runview::DsMode::Auto)->isVisibleTo(simpleDs));
    CHECK(simpleDs->readyButton()->isVisibleTo(simpleDs));
#endif

    clientEnv.services->multiplayer().leaveMatch();
    hostEnv.services->multiplayer().stopHosting();
    CHECK_FALSE(hostEnv.services->multiplayer().active());
    CHECK(hostWin.currentPage() == MainWindow::PageId::Welcome);
#ifdef WPIEMU_APP_HAS_RUNVIEW
    CHECK(hostRun->multiplayerPresentation() == runview::DriverStationPresentation::Solo);
#endif
}

#ifdef WPIEMU_APP_HAS_RUNVIEW
TEST_CASE("DriverStationPanel single-row bar keeps constant height and non-overlapping children across presentations") {
    GuiEnvironment env;
    ShellController controller(*env.services);
    MainWindow win(*env.services, controller, env.ui, createShellPages(*env.services, env.ui, &controller));
    const auto runPages = win.findChildren<runview::RunPage*>();
    REQUIRE(runPages.size() == 1);
    auto* runPage = runPages.front();
    auto* ds = runPage->driverStationPanel();
    auto* stats = runPage->findChild<QWidget*>(QStringLiteral("runview.dsStats"));
    REQUIRE(stats != nullptr);
    // Shell multiplayer bar is folded into RunPage; no separate shell.multiplayerBar widget exists.
    CHECK(win.findChild<QWidget*>(QStringLiteral("shell.multiplayerBar")) == nullptr);

    if (auto* sw = win.findChild<QStackedWidget*>()) {
        sw->setCurrentIndex(static_cast<int>(MainWindow::PageId::Run));
    }
    win.resize(1280, 720);
    win.show();
    QCoreApplication::processEvents();
    REQUIRE(runPage->isVisible());
    const int expectedBarHeight = runview::metricsFor(runPage->effectiveDensity()).barHeight;

    auto checkBarInvariants = [&](runview::DriverStationPresentation mode, std::string label) {
        CAPTURE(label);
        runPage->setMultiplayerPresentation(mode);
        runview::RemoteDriverStationState rs;
        rs.stationText = QStringLiteral("Blue 1");
        rs.phaseName = QStringLiteral("Lobby");
        rs.allPlayersReady = true;
        runPage->setRemoteDriverStationState(rs);
        QCoreApplication::processEvents();

        CHECK(ds->height() == expectedBarHeight);
        const QRect dsRect = ds->rect();
        if (mode != runview::DriverStationPresentation::SimplifiedClient) {
            auto* enableBtn = ds->enableButton();
            auto* eStopBtn = ds->eStopButton();
            const QRect enableInDs(enableBtn->mapTo(ds, QPoint(0, 0)), enableBtn->size());
            const QRect eStopInDs(eStopBtn->mapTo(ds, QPoint(0, 0)), eStopBtn->size());
            CHECK(dsRect.contains(enableInDs));
            CHECK(dsRect.contains(eStopInDs));
            CHECK_FALSE(enableInDs.intersects(eStopInDs));
        }
        if (mode != runview::DriverStationPresentation::Solo) {
            auto* banner = ds->remoteBannerLabel();
            const QRect bannerInDs(banner->mapTo(ds, QPoint(0, 0)), banner->size());
            CHECK(dsRect.contains(bannerInDs));
        }
        if (mode == runview::DriverStationPresentation::MultiplayerEmulator ||
            mode == runview::DriverStationPresentation::SimplifiedClient) {
            auto* readyBtn = ds->readyButton();
            const QRect readyInDs(readyBtn->mapTo(ds, QPoint(0, 0)), readyBtn->size());
            CHECK(dsRect.contains(readyInDs));
        }
    };

    checkBarInvariants(runview::DriverStationPresentation::Solo, "Solo");
    checkBarInvariants(runview::DriverStationPresentation::MultiplayerHost, "MultiplayerHost");
    checkBarInvariants(runview::DriverStationPresentation::MultiplayerEmulator, "MultiplayerEmulator");
    checkBarInvariants(runview::DriverStationPresentation::SimplifiedClient, "SimplifiedClient");
}

TEST_CASE("RunPage exposes Alliance and legal Start Position controls in multiplayer lobby and locks them during match") {
    GuiEnvironment hostEnv;
    ShellController hostController(*hostEnv.services);
    MainWindow hostWin(*hostEnv.services, hostController, hostEnv.ui,
                       createShellPages(*hostEnv.services, hostEnv.ui, &hostController));
    const auto runPages = hostWin.findChildren<runview::RunPage*>();
    REQUIRE(runPages.size() == 1);
    auto* hostRun = runPages.front();

    sdk::RobotConfig cfg = hostEnv.services->multiplayer().activeRobotConfig();
    // Add one legal Blue preset and one illegal Neutral-Zone start position to robot.json
    const auto presets = hostEnv.services->multiplayer().legalStartPresetsForGame(QStringLiteral("game_2026"), cfg.chassis);
    REQUIRE(!presets.empty());
    cfg.startPositions.push_back({"custom_legal", "My Legal Blue", sdk::Alliance::Blue, presets.front().pose});
    cfg.startPositions.push_back({"custom_illegal", "Illegal Midfield", sdk::Alliance::Blue, {8.2f, 4.0f, 0.f}});

    REQUIRE(hostEnv.services->multiplayer()
                .startHosting(QStringLiteral("Host"), false, QString(), 0, true, QStringLiteral("game_2026"), cfg,
                              QStringLiteral("127.0.0.1"), false, sdk::Alliance::Blue)
                .ok());
    QCoreApplication::processEvents();

    REQUIRE(hostRun->allianceButton() != nullptr);
    REQUIRE(hostRun->startPositionButton() != nullptr);
    CHECK(hostRun->allianceButton()->isVisibleTo(hostRun));
    CHECK(hostRun->allianceButton()->isEnabled());
    CHECK(hostRun->allianceButton()->text() == QStringLiteral("BLUE"));
    CHECK(hostRun->startPositionButton()->isVisibleTo(hostRun));
    CHECK(hostRun->startPositionButton()->isEnabled());

    // Verify start position menu lists legal game presets & disables the illegal midfield custom position
    bool sawLegalPreset = false;
    bool sawDisabledIllegal = false;
    for (QAction* a : hostRun->startPositionMenu()->actions()) {
        if (a->text().contains(QStringLiteral("Center (Hub)"))) sawLegalPreset = a->isEnabled();
        if (a->text().contains(QStringLiteral("Illegal Midfield"))) sawDisabledIllegal = !a->isEnabled();
    }
    CHECK(sawLegalPreset);
    CHECK(sawDisabledIllegal);

    // Click Alliance button in Lobby -> switches host to Red!
    hostRun->allianceButton()->click();
    QCoreApplication::processEvents();
    CHECK(sdk::proto::allianceOf(hostEnv.services->multiplayer().localStation()) == sdk::Alliance::Red);
    CHECK(hostRun->allianceButton()->text() == QStringLiteral("RED"));

    // Start match -> Alliance and Start Position controls lock during live match
    REQUIRE(hostEnv.services->multiplayer().startMatch());
    QCoreApplication::processEvents();
    CHECK_FALSE(hostRun->allianceButton()->isEnabled());
    CHECK_FALSE(hostRun->startPositionButton()->isEnabled());

    hostEnv.services->multiplayer().stopHosting();
}
#endif
