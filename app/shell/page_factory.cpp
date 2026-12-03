#include "shell/page_factory.h"

#include <QApplication>
#include <QClipboard>
#include <QFontDatabase>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPointer>
#include <QPushButton>
#include <QSignalBlocker>
#include <QTimer>
#include <QVBoxLayout>

#include "common/multiplayer_service.h"
#include "common/ui_helpers.h"
#include "ui/widget_support.h"

#ifdef WPIEMU_APP_HAS_EDITOR
#include "editor/editor_page.h"
#include "editor/viewmodel/editor_controller.h"
#include "shell/editor_backend_adapter.h"
#endif
#ifdef WPIEMU_APP_HAS_RUNVIEW
#include "runview/run_page.h"
#endif

namespace wpiemu::app {

namespace {

[[maybe_unused]] QWidget* placeholder(const QString& title, const QString& message) {
    auto* w = new QWidget;
    auto* l = new QVBoxLayout(w);
    l->addStretch(1);
    auto* t = makeLabel(title, "title");
    t->setAlignment(Qt::AlignCenter);
    auto* m = makeLabel(message, "subtitle", nullptr, true);
    m->setAlignment(Qt::AlignCenter);
    l->addWidget(t);
    l->addWidget(m);
    l->addStretch(2);
    return w;
}

}  // namespace

#ifdef WPIEMU_APP_HAS_RUNVIEW
namespace {

// Bridges the single RunPage to either the solo IRuntimeHost or the active MultiplayerRuntimeHost,
// so wpiemu_app reuses one 3D viewport, console, HUD, and Driver Station for solo and 3v3 matches.
class RunViewHostBridge final : public IRuntimeHost {
public:
    RunViewHostBridge(IRuntimeHost& solo, MultiplayerPanelModel& mp, QObject* parent = nullptr)
        : IRuntimeHost(parent), solo_(solo), mp_(mp), mpHost_(mp.runtimeHost()) {
        auto wire = [this](IRuntimeHost& src, bool isMp) {
            connect(&src, &IRuntimeHost::statusChanged, this, [this, isMp] {
                if (mp_.active() == isMp) emit statusChanged();
            });
            connect(&src, &IRuntimeHost::sceneChanged, this, [this, isMp] {
                if (mp_.active() == isMp) emit sceneChanged();
            });
            connect(&src, &IRuntimeHost::startPositionChanged, this, [this, isMp] {
                if (mp_.active() == isMp) emit startPositionChanged();
            });
            connect(&src, &IRuntimeHost::snapshotPublished, this, [this, isMp] {
                if (mp_.active() == isMp) emit snapshotPublished();
            });
            connect(&src, &IRuntimeHost::logLine, this, [this, isMp](const HostLogLine& l) {
                if (mp_.active() == isMp) emit logLine(l);
            });
            connect(&src, &IRuntimeHost::soundCue, this, [this, isMp](const QString& cue) {
                if (mp_.active() == isMp) emit soundCue(cue);
            });
        };
        wire(solo_, false);
        wire(mpHost_, true);
        connect(&mp_, &MultiplayerPanelModel::activeChanged, this, [this](bool) {
            emit sceneChanged();
            emit statusChanged();
            emit startPositionChanged();
            emit snapshotPublished();
        });
    }

    HostStatus status() const override { return activeHost().status(); }
    HostScene scene() const override { return activeHost().scene(); }
    std::shared_ptr<const sdk::ISimSnapshot> latestSnapshot() const override { return activeHost().latestSnapshot(); }
    QString startPosition() const override { return activeHost().startPosition(); }

    void launch() override { activeHost().launch(); }
    void startSimulation() override { activeHost().startSimulation(); }
    void stopSimulation() override { activeHost().stopSimulation(); }
    void stop() override { activeHost().stop(); }
    void restart() override { activeHost().restart(); }
    void resetSimulation() override { activeHost().resetSimulation(); }
    void setStartPosition(const QString& id) override { activeHost().setStartPosition(id); }
    void setPaused(bool paused) override { activeHost().setPaused(paused); }
    void stepTicks(int ticks) override { activeHost().stepTicks(ticks); }
    void setTimeScale(double scale) override { activeHost().setTimeScale(scale); }
    void setDriverStation(const sdk::proto::DsState& state) override { activeHost().setDriverStation(state); }

private:
    IRuntimeHost& activeHost() { return mp_.active() ? mpHost_ : solo_; }
    const IRuntimeHost& activeHost() const { return mp_.active() ? mpHost_ : solo_; }

    IRuntimeHost& solo_;
    MultiplayerPanelModel& mp_;
    IRuntimeHost& mpHost_;
};

QString formatStationText(sdk::proto::AllianceStation station) {
    const bool red = sdk::proto::allianceOf(station) == sdk::Alliance::Red;
    return QObject::tr("%1 %2").arg(red ? QObject::tr("Red") : QObject::tr("Blue"))
        .arg(sdk::proto::stationNumberOf(station));
}

}  // namespace
#endif

ShellPages createShellPages([[maybe_unused]] AppServices& services, [[maybe_unused]] const UiResources& ui,
                            [[maybe_unused]] QObject* backendParent) {
    ShellPages pages;
#ifdef WPIEMU_APP_HAS_EDITOR
    {
        auto* backend = new EditorBackendAdapter(services, backendParent);
        auto* page = new editor::EditorPage(*backend);
        page->saveAction()->setShortcut(QKeySequence());   // the shell owns Ctrl+S in the composed window
        pages.editor = page;
        pages.editorIsReal = true;
        const QPointer<editor::EditorPage> editorPage(page);
        pages.saveEditor = [editorPage] {
            if (editorPage) (void)editorPage->controller().flushSave();
        };
        services.session().setPendingSaveHandler([editorPage] {
            if (!editorPage || !editorPage->hasUnsavedChanges()) return sdk::okStatus();
            auto result = editorPage->controller().flushSave();
            if (!result)
                return sdk::Status(sdk::makeError(result.error().code,
                    QObject::tr("Could not save pending robot edits: %1. Check that the project folder is writable and the disk has space, "
                                "then retry Save before closing or replacing the project.")
                        .arg(QString::fromStdString(result.error().message)).toStdString()));
            return result;
        });
        services.session().setUnsavedChangesQuery([editorPage] { return editorPage && editorPage->hasUnsavedChanges(); });
    }
#else
    pages.editor = placeholder(QObject::tr("Robot editor"), QObject::tr("The 3D robot editor is not part of this build."));
#endif
#ifdef WPIEMU_APP_HAS_RUNVIEW
    {
        MultiplayerPanelModel& mp = services.multiplayer();
        auto* hostBridge = new RunViewHostBridge(services.runtime(), mp, backendParent);

        auto* runContainer = new QWidget;
        auto* runLayout = new QVBoxLayout(runContainer);
        runLayout->setContentsMargins(0, 0, 0, 0);
        runLayout->setSpacing(0);

        // Compact multiplayer header bar — completely hidden during solo runs, shown only when hosting/joined.
        auto* mpBar = new QWidget(runContainer);
        mpBar->setObjectName(QStringLiteral("shell.multiplayerBar"));
        auto* barLayout = new QHBoxLayout(mpBar);
        barLayout->setContentsMargins(10, 5, 10, 5);
        barLayout->setSpacing(8);

        auto* roleScoreLabel = new QLabel(mpBar);
        QFont boldFont = roleScoreLabel->font();
        boldFont.setBold(true);
        roleScoreLabel->setFont(boldFont);
        auto* codeEdit = new QLineEdit(mpBar);
        codeEdit->setReadOnly(true);
        codeEdit->setMaximumWidth(270);
        QFont mono = QFontDatabase::systemFont(QFontDatabase::FixedFont);
        mono.setBold(true);
        codeEdit->setFont(mono);
        auto* copyBtn = new QPushButton(QObject::tr("Copy Code"), mpBar);
        auto* statusLabel = ui::mutedLabel(QString(), mpBar);
        auto* lobbyBtn = new QPushButton(QObject::tr("Lobby & Roster…"), mpBar);
        auto* leaveBtn = new QPushButton(QObject::tr("Leave Match"), mpBar);

        barLayout->addWidget(roleScoreLabel);
        barLayout->addWidget(codeEdit);
        barLayout->addWidget(copyBtn);
        barLayout->addWidget(statusLabel, 1);
        barLayout->addWidget(lobbyBtn);
        barLayout->addWidget(leaveBtn);
        mpBar->hide();
        runLayout->addWidget(mpBar);

        auto* runPage = new runview::RunPage(*hostBridge, runContainer);
        // Sound preferences live in File > Settings; the run view only receives them.
        const auto applySound = [runPage, &settings = services.settings()] {
            runPage->setSoundEffects(settings.data().soundEffects, settings.data().soundVolumePercent);
        };
        applySound();
        QObject::connect(&services.settings(), &AppSettings::changed, runPage, applySound);
        runLayout->addWidget(runPage, 1);

        // Wire the single RunPage's Driver Station to MultiplayerPanelModel so the host starts/E-Stops
        // directly from the Run view and connected clients see server-controlled DS feedback + Ready.
        auto* dsPanel = runPage->driverStationPanel();
        QObject::connect(dsPanel, &runview::DriverStationPanel::hostStartMatchRequested, &mp,
                         &MultiplayerPanelModel::startMatch);
        QObject::connect(dsPanel, &runview::DriverStationPanel::hostStartFreeModeRequested, &mp,
                         &MultiplayerPanelModel::startFreeMode);
        QObject::connect(dsPanel, &runview::DriverStationPanel::hostDisableFreeModeRequested, &mp,
                         &MultiplayerPanelModel::disableFreeMode);
        QObject::connect(dsPanel, &runview::DriverStationPanel::hostEStopMatchRequested, &mp,
                         &MultiplayerPanelModel::abortMatch);
        QObject::connect(dsPanel, &runview::DriverStationPanel::hostReturnToLobbyRequested, &mp,
                         &MultiplayerPanelModel::returnToLobby);
        QObject::connect(dsPanel, &runview::DriverStationPanel::clientReadyToggled, &mp,
                         &MultiplayerPanelModel::setClientReady);
        QObject::connect(runPage, &runview::RunPage::multiplayerAllianceRequested, &mp,
                         [&mp, runPage](sdk::Alliance alliance) {
                             if (auto st = mp.setLocalAlliance(alliance); !st) {
                                 QMessageBox::warning(runPage, QObject::tr("Alliance"),
                                                      QString::fromStdString(st.error().message));
                             }
                         });
        QObject::connect(runPage, &runview::RunPage::multiplayerStartPoseRequested, &mp,
                         [&mp, runPage](bool useDefault, sdk::RobotStartPose pose, QString optionId) {
                             if (auto st = mp.setLocalStartPose(useDefault, pose, optionId); !st) {
                                 QMessageBox::warning(runPage, QObject::tr("Starting Position"),
                                                      QString::fromStdString(st.error().message));
                             }
                         });

        const auto syncMultiplayerRunUi = [&mp, mpBar, roleScoreLabel, codeEdit, copyBtn, statusLabel, leaveBtn,
                                           runPage]() {
            const bool active = mp.active();
            mpBar->setVisible(active);
            if (!active) {
                if (runPage->multiplayerPresentation() != runview::DriverStationPresentation::Solo) {
                    runPage->setMultiplayerPresentation(runview::DriverStationPresentation::Solo);
                }
                return;
            }
            const bool isHost = mp.hosting();
            const auto targetPres = isHost ? runview::DriverStationPresentation::MultiplayerHost
                                           : runview::DriverStationPresentation::MultiplayerEmulator;
            if (runPage->multiplayerPresentation() != targetPres) {
                runPage->setMultiplayerPresentation(targetPres);
            }

            const auto phase = mp.matchPhase();
            const bool matchActive =
                phase != core::match::MatchPhase::Lobby && phase != core::match::MatchPhase::Ended;
            const bool enabled = core::match::isEnabledPhase(phase);

            runview::RemoteDriverStationState rs;
            rs.phaseName = QString::fromLatin1(core::match::matchPhaseName(phase));
            rs.phaseRemainingS = mp.phaseRemainingS();
            rs.matchActive = matchActive;
            rs.robotEnabled = enabled;
            rs.isAuto = (phase == core::match::MatchPhase::Auto || phase == core::match::MatchPhase::FreeAuto);
            rs.isTest = (phase == core::match::MatchPhase::FreeTest);
            rs.isFreePlay = core::match::isFreePlayPhase(phase);
            rs.allPlayersReady = mp.allPlayersReady();
            rs.localReady = mp.clientReady();
            rs.isSpectator = false;
            rs.stationText = formatStationText(mp.localStation());
            runPage->setRemoteDriverStationState(rs);

            runview::MultiplayerLobbySetupState setup;
            setup.visible = true;
            setup.editable = (phase == core::match::MatchPhase::Lobby);
            setup.alliance = sdk::proto::allianceOf(mp.localStation());
            setup.currentPose = mp.localStartPose();
            setup.selectedOptionId = mp.selectedStartOptionId();
            setup.notice = mp.setupNotice();
            setup.validatePose = [&mp](sdk::Alliance a, const sdk::RobotStartPose& p) {
                return mp.validateActiveStartPose(a, p);
            };
            // Only query presets & validate poses while in the editable Lobby so live matches never touch sim locks.
            if (setup.editable) {
                for (const sdk::StartPosition& sp : mp.activeLegalStartPresets()) {
                    setup.options.push_back({QString::fromStdString(sp.id),
                                             QString::fromStdString(sp.label.empty() ? sp.id : sp.label), sp.alliance,
                                             sp.pose, true, true, {}});
                }
                const sdk::RobotConfig cfg = mp.activeRobotConfig();
                for (const sdk::StartPosition& sp : cfg.startPositions) {
                    const auto check = mp.validateActiveStartPose(sp.alliance, sp.pose);
                    setup.options.push_back({QString::fromStdString(sp.id),
                                             QString::fromStdString(sp.label.empty() ? sp.id : sp.label), sp.alliance,
                                             sp.pose, false, check.ok(),
                                             check.ok() ? QString() : QString::fromStdString(check.error().message)});
                }
            }
            runPage->setMultiplayerLobbySetup(setup);

            const auto entries = mp.roster();
            int players = 0;
            int readyPlayers = 0;
            for (const auto& m : entries) {
                if (m.role != sdk::net::ClientRole::Spectator) {
                    ++players;
                    if (m.ready && m.connected) ++readyPlayers;
                }
            }

            roleScoreLabel->setText(
                QStringLiteral("%1 • Red %2 - %3 Blue")
                    .arg(isHost ? QObject::tr("HOST") : QObject::tr("REMOTE MATCH"))
                    .arg(mp.redScore())
                    .arg(mp.blueScore()));
            codeEdit->setVisible(isHost);
            copyBtn->setVisible(isHost);
            if (isHost) {
                const QString share = mp.shareCode();
                if (codeEdit->text() != share) codeEdit->setText(share);
                if (copyBtn->text() != QObject::tr("Copied!")) {
                    copyBtn->setText(mp.hostingWithBuiltInRelay() ? QObject::tr("Copy Code")
                                                                  : QObject::tr("Copy Invite"));
                }
            }
            QString statusText =
                isHost ? QObject::tr("Players: %1/6 (%2 ready) • %3")
                             .arg(players)
                             .arg(readyPlayers)
                             .arg(mp.localRobotStatusText())
                       : QObject::tr("%1 • %2").arg(mp.clientStatusText(), mp.localRobotStatusText());
            if (!setup.notice.isEmpty()) statusText += QStringLiteral(" • %1").arg(setup.notice);
            statusLabel->setText(statusText);
            leaveBtn->setText(isHost ? QObject::tr("Close Room") : QObject::tr("Leave Match"));
        };
        syncMultiplayerRunUi();
        QObject::connect(&mp, &MultiplayerPanelModel::changed, runContainer, syncMultiplayerRunUi);
        QObject::connect(&mp, &MultiplayerPanelModel::activeChanged, runContainer,
                         [syncMultiplayerRunUi](bool) { syncMultiplayerRunUi(); });
        QObject::connect(copyBtn, &QPushButton::clicked, mpBar, [codeEdit, copyBtn, &mp]() {
            if (QClipboard* cb = QApplication::clipboard()) cb->setText(codeEdit->text());
            copyBtn->setText(QObject::tr("Copied!"));
            QTimer::singleShot(1500, copyBtn, [copyBtn, &mp]() {
                copyBtn->setText(mp.hostingWithBuiltInRelay() ? QObject::tr("Copy Code") : QObject::tr("Copy Invite"));
            });
        });
        QObject::connect(leaveBtn, &QPushButton::clicked, &mp, &MultiplayerPanelModel::stopAll);

        pages.run = runContainer;
        pages.runViewActions = runPage->viewActions();
        pages.onProblemAction = [runPage](QObject* receiver, std::function<void(int)> handler) {
            QObject::connect(runPage, &runview::RunPage::problemActionRequested, receiver, std::move(handler));
        };
        pages.onOpenMultiplayerLobby = [lobbyBtn](QObject* receiver, std::function<void()> handler) {
            QObject::connect(lobbyBtn, &QPushButton::clicked, receiver, std::move(handler));
        };
        pages.runIsReal = true;
    }
#else
    pages.run = placeholder(QObject::tr("Run view"), QObject::tr("The run view is not part of this build."));
#endif
    return pages;
}

}  // namespace wpiemu::app
