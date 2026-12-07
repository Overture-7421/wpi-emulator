#include <QApplication>
#include <QCommandLineParser>
#include <QDir>
#include <QFile>
#include <QSurfaceFormat>
#include <QTextStream>
#include <QTimer>

#include <cstring>
#include <iostream>

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <timeapi.h>
#endif

#include "common/app_services.h"
#include "common/multiplayer_service.h"
#include "common/project_session.h"
#include "common/theme.h"
#include "common/ui_resources.h"
#include "shell/main_window.h"
#include "shell/page_factory.h"
#include "shell/shell_controller.h"
#include "wpiemu/ipc/protocol.h"
#include "wpiemu/sdk/game/builtin_plugins.h"
#include "wpiemu/sdk/game/plugin_registry.h"
#include "wpiemu/sdk/version.h"

#ifndef WPIEMU_APP_VERSION
#define WPIEMU_APP_VERSION "0.0.0"
#endif

namespace {

struct HighResTimerGuard {
    HighResTimerGuard() {
#if defined(_WIN32)
        active = (timeBeginPeriod(1) == TIMERR_NOERROR);
#endif
    }
    ~HighResTimerGuard() {
#if defined(_WIN32)
        if (active) timeEndPeriod(1);
#endif
    }
    bool active = false;
};

int printVersion() {
    wpiemu::sdk::GamePluginRegistry plugins;
    if (const auto status = wpiemu::sdk::registerBuiltinGamePlugins(plugins); !status.ok()) {
        std::cerr << "plugin registration failed: " << status.error().message << '\n';
        return 1;
    }
    std::cout << "wpiemu_app (sdk " << wpiemu::sdk::kSdkVersionMajor << '.' << wpiemu::sdk::kSdkVersionMinor
              << ", ipc protocol " << wpiemu::ipc::protocolVersion() << ", wpiemu_core, "
              << plugins.size() << " game plugin(s))\n";
    return 0;
}

}  // namespace

int main(int argc, char* argv[]) {
    // Headless smoke path used by CTest; avoids creating any window.
    for (int i = 1; i < argc; ++i)
        if (std::strcmp(argv[i], "--version") == 0) return printVersion();

    // 1 ms Windows timer resolution so the 144 Hz QTimer (7 ms) is not quantized to 15.6 ms (~64 Hz).
    HighResTimerGuard timerGuard;

    // No vsync: the run view paces itself (RunPage poll timer, ~144 Hz cap).
    QSurfaceFormat format = QSurfaceFormat::defaultFormat();
    format.setSwapInterval(0);
    QSurfaceFormat::setDefaultFormat(format);

    QApplication app(argc, argv);
    QApplication::setOrganizationName(QStringLiteral("WPI Emulator"));
    QApplication::setApplicationName(QStringLiteral("WPI Emulator"));
    QApplication::setApplicationVersion(QStringLiteral(WPIEMU_APP_VERSION));

    QCommandLineParser parser;
    parser.setApplicationDescription(QObject::tr("Run unmodified WPILib robot projects in a simulator."));
    parser.addHelpOption();
    parser.addVersionOption();
    QCommandLineOption demoOption(QStringLiteral("demo"), QObject::tr("Use simulated devices and motion instead of launching the robot."));
    QCommandLineOption projectOption(QStringLiteral("project"), QObject::tr("Open the WPILib project in <folder>."), QStringLiteral("folder"));
    QCommandLineOption autoHostOption(QStringLiteral("auto-host"), QObject::tr("Host a Direct-IP match on <port> after opening the project."), QStringLiteral("port"));
    QCommandLineOption inviteFileOption(QStringLiteral("invite-file"), QObject::tr("Write the host invite link to <file>."), QStringLiteral("file"));
    QCommandLineOption autoJoinOption(QStringLiteral("auto-join"), QObject::tr("Join a Direct-IP match using <invite-uri-or-file>."), QStringLiteral("target"));
    QCommandLineOption allianceOption(QStringLiteral("alliance"), QObject::tr("Alliance for auto-host/auto-join (red or blue)."), QStringLiteral("color"));
    QCommandLineOption nameOption(QStringLiteral("name"), QObject::tr("Display name for auto-host/auto-join."), QStringLiteral("name"));
    QCommandLineOption autoReadyOption(QStringLiteral("auto-ready"), QObject::tr("Mark the joining client ready automatically."));
    QCommandLineOption autoStartOption(QStringLiteral("auto-start"), QObject::tr("Start the Practice match once expected players are ready."));
    QCommandLineOption expectPlayersOption(QStringLiteral("expect-players"), QObject::tr("Number of players to wait for before --auto-start (default 2)."), QStringLiteral("count"), QStringLiteral("2"));
    parser.addOption(demoOption);
    parser.addOption(projectOption);
    parser.addOption(autoHostOption);
    parser.addOption(inviteFileOption);
    parser.addOption(autoJoinOption);
    parser.addOption(allianceOption);
    parser.addOption(nameOption);
    parser.addOption(autoReadyOption);
    parser.addOption(autoStartOption);
    parser.addOption(expectPlayersOption);
    parser.process(app);

    wpiemu::app::AppServicesOptions options;
    options.demo = parser.isSet(demoOption);
    wpiemu::app::AppServices services(std::move(options));
    wpiemu::app::ThemeManager theme(app, services.settings());
    wpiemu::app::UiResources ui(theme);
    wpiemu::app::ShellController controller(services);
    wpiemu::app::ShellPages pages = wpiemu::app::createShellPages(services, ui, &controller);
    wpiemu::app::MainWindow window(services, controller, ui, std::move(pages));
    window.show();

    const bool doAutoHost = parser.isSet(autoHostOption);
    const bool doAutoJoin = parser.isSet(autoJoinOption);
    const std::uint16_t hostPort = static_cast<std::uint16_t>(parser.value(autoHostOption).toUInt());
    const QString inviteFile = parser.value(inviteFileOption);
    const QString joinTarget = parser.value(autoJoinOption);
    const QString allianceStr = parser.value(allianceOption).trimmed().toLower();
    const QString displayName = parser.value(nameOption).trimmed();
    const bool doAutoReady = parser.isSet(autoReadyOption);
    const bool doAutoStart = parser.isSet(autoStartOption);
    const int expectPlayers = std::max(1, parser.value(expectPlayersOption).toInt());

    // Start-up (after the window is visible so dialogs have a parent): explicit project, else resume the last one.
    QTimer::singleShot(0, &window, [&] {
        if (!services.startupProblems().isEmpty())
            window.showMessage(services.startupProblems().join(QStringLiteral("\n")));
        // One quiet look at GitHub per start: it only shows the Update button when a newer release exists.
        if (!services.demo() && services.settings().data().checkForUpdates) services.updates().check(false);
        if (parser.isSet(projectOption)) window.openProjectPath(parser.value(projectOption));
        else controller.restoreLastProject();

        if (!doAutoHost && !doAutoJoin) return;

        auto* poll = new QTimer(&window);
        poll->setInterval(250);
        auto started = std::make_shared<bool>(false);
        auto matchStarted = std::make_shared<bool>(false);
        auto readySent = std::make_shared<bool>(false);

        QObject::connect(poll, &QTimer::timeout, &window, [&, poll, started, matchStarted, readySent]() {
            auto& mp = services.multiplayer();
            if (doAutoHost) {
                if (!*started) {
                    if (!mp.hasOpenProject()) return;
                    const auto cfg = mp.activeRobotConfig();
                    QString gameId = QString::fromStdString(cfg.gamePluginId);
                    if (gameId.isEmpty()) {
                        if (const auto* g = services.session().gameModule()) gameId = QString::fromStdString(g->metadata().id);
                    }
                    const auto alliance = (allianceStr == QStringLiteral("blue")) ? wpiemu::sdk::Alliance::Blue
                                                                                  : wpiemu::sdk::Alliance::Red;
                    const QString name = displayName.isEmpty() ? mp.openProjectName() : displayName;
                    const auto st = mp.startHosting(name, false, QString(), hostPort == 0 ? 7788 : hostPort, true,
                                                    gameId, cfg, QStringLiteral("127.0.0.1"), false, alliance);
                    if (!st.ok()) {
                        window.showMessage(QString::fromStdString(st.error().message));
                        poll->stop();
                        return;
                    }
                    *started = true;
                    if (!inviteFile.isEmpty()) {
                        QFile f(inviteFile);
                        if (f.open(QIODevice::WriteOnly | QIODevice::Truncate | QIODevice::Text)) {
                            QTextStream ts(&f);
                            ts << mp.inviteLink();
                        }
                    }
                } else if (doAutoStart && !*matchStarted) {
                    if (mp.localRobotReady() && static_cast<int>(mp.roster().size()) >= expectPlayers &&
                        mp.allPlayersReady()) {
                        *matchStarted = mp.startMatch();
                        if (*matchStarted) poll->stop();
                    }
                }
            } else if (doAutoJoin) {
                if (!*started) {
                    if (!mp.hasOpenProject()) return;
                    QString invite = joinTarget;
                    if (!invite.startsWith(QStringLiteral("wpiemu://"))) {
                        QFile f(joinTarget);
                        if (!f.exists() || !f.open(QIODevice::ReadOnly | QIODevice::Text)) return;
                        invite = QString::fromUtf8(f.readAll()).trimmed();
                        if (!invite.startsWith(QStringLiteral("wpiemu://"))) return;
                    }
                    const auto cfg = mp.activeRobotConfig();
                    const auto alliance = (allianceStr == QStringLiteral("red")) ? wpiemu::sdk::Alliance::Red
                                                                                 : wpiemu::sdk::Alliance::Blue;
                    const QString name = displayName.isEmpty() ? mp.openProjectName() : displayName;
                    const auto st = mp.joinAsEmulator(invite, name, alliance, cfg, QStringLiteral("127.0.0.1"), 0,
                                                      std::nullopt, QString(), true);
                    if (!st.ok()) {
                        window.showMessage(QString::fromStdString(st.error().message));
                        poll->stop();
                        return;
                    }
                    *started = true;
                } else if (doAutoReady && !*readySent && mp.joinedAsClient()) {
                    if (mp.localRobotReady() && !mp.roster().empty()) {
                        mp.setClientReady(true);
                        *readySent = true;
                        poll->stop();
                    }
                }
            }
        });
        poll->start();
    });
    return app.exec();
}
