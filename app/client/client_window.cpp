#include "client/client_window.h"

#include <QFileDialog>
#include <QFontDatabase>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QMessageBox>
#include <QSplitter>
#include <QVBoxLayout>

#include "client/input_map_dialog.h"
#include "ui/relay_presets.h"
#include "ui/widget_support.h"
#include "wpiemu/core/config/config_store.h"
#include "wpiemu/core/config/json_codec.h"
#include "wpiemu/core/config/robot_config_codec.h"
#include "wpiemu/net/crypto.h"
#include "wpiemu/net/match_link.h"
#include "wpiemu/sdk/config/remote_spec_limits.h"

namespace wpiemu::app::client {

sdk::RobotConfig ClientWindow::makeDefaultRobot() {
    sdk::RobotConfig cfg;
    cfg.name = "Standard Swerve";
    cfg.chassis.massKg = 52.f;
    cfg.chassis.sizeM = {0.75f, 0.75f, 0.22f};
    cfg.chassis.groundClearanceM = 0.04f;
    cfg.chassis.comHeightM = 0.18f;
    cfg.drivetrain.spec.kind = sdk::drivetrain_kind::kSwerve;
    cfg.drivetrain.spec.tireModel = "brush";
    const sdk::Vec3 pos[4] = {{0.28f, 0.28f, 0.05f}, {0.28f, -0.28f, 0.05f},
                              {-0.28f, 0.28f, 0.05f}, {-0.28f, -0.28f, 0.05f}};
    const char* names[4] = {"fl", "fr", "bl", "br"};
    for (int i = 0; i < 4; ++i) {
        sdk::WheelSpec w;
        w.name = names[i];
        w.kind = sdk::WheelKind::Swerve;
        w.positionM = pos[i];
        w.radiusM = 0.0508f;
        w.steered = true;
        w.driveGearRatio = 6.75f;
        cfg.drivetrain.spec.wheels.push_back(w);
    }
    return cfg;
}

ClientWindow::ClientWindow(host::HostMatchRegistries registries, QString appVersion, QWidget* parent,
                           const QString& settingsFile)
    : QMainWindow(parent),
      settings_(settingsFile.isEmpty()
                    ? std::make_unique<QSettings>(QStringLiteral("Overture7421"), QStringLiteral("WpiEmulatorClient"))
                    : std::make_unique<QSettings>(settingsFile, QSettings::IniFormat)),
      appVersion_(appVersion),
      host_(registries, std::move(appVersion), this),
      robotConfig_(makeDefaultRobot()),
      inputMap_(core::match::ManualInputMap::defaultFor(robotConfig_)) {
    setWindowTitle(tr("WPI Emulator Client (3v3 Multiplayer)"));
    resize(1180, 760);

    pages_ = new QStackedWidget(this);
    setCentralWidget(pages_);
    buildJoinPage();
    buildMatchPage();
    loadSettings();

    connect(&host_, &RemoteRuntimeHost::matchStateChanged, this, &ClientWindow::refreshMatchUi);
}

ClientWindow::~ClientWindow() {
    saveSettings();
    host_.disconnectMatch();
}

void ClientWindow::buildJoinPage() {
    auto* page = new QWidget(this);
    auto* centerWrap = new QHBoxLayout(page);
    centerWrap->setContentsMargins(24, 24, 24, 24);
    auto* container = new QWidget(page);
    container->setMaximumWidth(640);
    auto* outer = new QVBoxLayout(container);
    outer->setContentsMargins(0, 0, 0, 0);
    outer->setSpacing(14);
    centerWrap->addStretch(1);
    centerWrap->addWidget(container, 4);
    centerWrap->addStretch(1);

    auto* title = new QLabel(tr("Join a 3v3 Practice Match"), container);
    QFont f = title->font();
    f.setPointSize(16);
    f.setBold(true);
    title->setFont(f);
    outer->addWidget(title);

    auto* subtitle = ui::mutedLabel(
        tr("Enter a room code from the host to drive a robot or spectate — no robot code required."), container);
    outer->addWidget(subtitle);

    auto* playerGroup = new QGroupBox(tr("Room & Player"), container);
    auto* form = new QFormLayout(playerGroup);
    form->setVerticalSpacing(10);

    inviteEdit_ = new QLineEdit(playerGroup);
    QFont codeFont = QFontDatabase::systemFont(QFontDatabase::FixedFont);
    codeFont.setPointSize(11);
    codeFont.setBold(true);
    inviteEdit_->setFont(codeFont);
    inviteEdit_->setPlaceholderText(tr("Enter room code (e.g. XXXX-XXXX-XXXX-...)"));
    inviteEdit_->setToolTip(tr("Paste the room code from the host, or a full invite link for direct LAN / custom servers."));
    form->addRow(tr("Room code:"), inviteEdit_);

    displayNameEdit_ = new QLineEdit(tr("Driver"), playerGroup);
    displayNameEdit_->setMaxLength(40);
    form->addRow(tr("Display name:"), displayNameEdit_);

    roleCombo_ = ui::quietWheel(new QComboBox(playerGroup));
    roleCombo_->addItem(tr("Drive a robot (simplified client)"), static_cast<int>(sdk::net::ClientRole::SimplifiedPlayer));
    roleCombo_->addItem(tr("Spectate (watch-only)"), static_cast<int>(sdk::net::ClientRole::Spectator));
    form->addRow(tr("Role:"), roleCombo_);

    allianceCombo_ = ui::quietWheel(new QComboBox(playerGroup));
    allianceCombo_->addItem(tr("Blue Alliance"), static_cast<int>(sdk::Alliance::Blue));
    allianceCombo_->addItem(tr("Red Alliance"), static_cast<int>(sdk::Alliance::Red));
    form->addRow(tr("Preferred alliance:"), allianceCombo_);

    startPosCombo_ = ui::quietWheel(new QComboBox(playerGroup));
    startPosCombo_->setToolTip(
        tr("Choose a starting position from your robot.json, or pick any game-legal position once in the lobby."));
    form->addRow(tr("Start position:"), startPosCombo_);

    outer->addWidget(playerGroup);

    auto* robotGroup = new QGroupBox(tr("Robot & Controls"), container);
    auto* robotRow = new QHBoxLayout(robotGroup);
    robotFileLabel_ = new QLabel(tr("Built-in Standard Swerve"), robotGroup);
    pickRobotBtn_ = new QPushButton(tr("Load robot.json…"), robotGroup);
    controlsBtn_ = new QPushButton(tr("Configure Controls…"), robotGroup);
    robotRow->addWidget(robotFileLabel_, 1);
    robotRow->addWidget(pickRobotBtn_);
    robotRow->addWidget(controlsBtn_);
    outer->addWidget(robotGroup);

    auto* relayGroup = new QGroupBox(tr("Server"), container);
    serverForm_ = new QFormLayout(relayGroup);
    serverForm_->setVerticalSpacing(8);

    auto* presetRow = new QWidget(relayGroup);
    auto* presetH = new QHBoxLayout(presetRow);
    presetH->setContentsMargins(0, 0, 0, 0);
    relayPresetCombo_ = ui::quietWheel(new QComboBox(presetRow));
    const bool devBuild = ui::isDevBuild(appVersion_.toStdString());
    relayPresetCombo_->addItem(devBuild ? tr("Official Relay") : tr("Official Relay (Automatic)"),
                               static_cast<int>(ui::RelayPreset::Production));
    if (devBuild) {
        relayPresetCombo_->addItem(tr("Development Relay"), static_cast<int>(ui::RelayPreset::Development));
    }
    relayPresetCombo_->addItem(tr("Custom Server"), static_cast<int>(ui::RelayPreset::Custom));
    auto* probeBtn = new QPushButton(tr("Check Connection"), presetRow);
    presetH->addWidget(relayPresetCombo_, 1);
    presetH->addWidget(probeBtn);
    serverForm_->addRow(tr("Server:"), presetRow);

    customServerRow_ = new QWidget(relayGroup);
    auto* customH = new QHBoxLayout(customServerRow_);
    customH->setContentsMargins(0, 0, 0, 0);
    relayHostEdit_ = new QLineEdit(customServerRow_);
    relayHostEdit_->setPlaceholderText(tr("relay.example.com"));
    relayPortSpin_ = new QSpinBox(customServerRow_);
    relayPortSpin_->setRange(1, 65535);
    relayPortSpin_->setValue(ui::kDefaultRelayPort);
    relayPortSpin_->setPrefix(QStringLiteral(":"));
    customH->addWidget(relayHostEdit_, 1);
    customH->addWidget(relayPortSpin_);
    serverForm_->addRow(tr("Server address:"), customServerRow_);

    relayProbeLabel_ = ui::mutedLabel(QString(), relayGroup);
    serverForm_->addRow(QString(), relayProbeLabel_);
    outer->addWidget(relayGroup);

    joinErrorLabel_ = new QLabel(container);
    joinErrorLabel_->setStyleSheet(QStringLiteral("color: #e5484d;"));
    joinErrorLabel_->setWordWrap(true);
    outer->addWidget(joinErrorLabel_);

    auto* btnRow = new QHBoxLayout();
    btnRow->addStretch();
    joinBtn_ = new QPushButton(tr("Join Match"), container);
    joinBtn_->setMinimumHeight(38);
    joinBtn_->setMinimumWidth(140);
    btnRow->addWidget(joinBtn_);
    outer->addLayout(btnRow);
    outer->addStretch();

    connect(roleCombo_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this](int) {
        const bool isSpec = roleCombo_->currentData().toInt() == static_cast<int>(sdk::net::ClientRole::Spectator);
        allianceCombo_->setEnabled(!isSpec);
        startPosCombo_->setEnabled(!isSpec);
        pickRobotBtn_->setEnabled(!isSpec);
        controlsBtn_->setEnabled(!isSpec);
    });
    connect(allianceCombo_, qOverload<int>(&QComboBox::currentIndexChanged), this,
            [this](int) { refreshJoinStartPositions(); });
    connect(relayPresetCombo_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this](int) {
        relayProbeLabel_->clear();
        updateServerFields();
    });
    connect(pickRobotBtn_, &QPushButton::clicked, this, &ClientWindow::pickRobotFile);
    connect(controlsBtn_, &QPushButton::clicked, this, &ClientWindow::editControls);
    connect(probeBtn, &QPushButton::clicked, this, &ClientWindow::testRelayReachability);
    connect(joinBtn_, &QPushButton::clicked, this, &ClientWindow::joinMatch);

    pages_->addWidget(page);
    refreshJoinStartPositions();
    updateServerFields();
}

void ClientWindow::buildMatchPage() {
    auto* page = new QWidget(this);
    auto* root = new QVBoxLayout(page);
    root->setContentsMargins(6, 6, 6, 6);
    root->setSpacing(6);

    auto* topBar = new QHBoxLayout();
    matchPhaseLabel_ = new QLabel(tr("Lobby"), page);
    QFont barBold = matchPhaseLabel_->font();
    barBold.setBold(true);
    matchPhaseLabel_->setFont(barBold);
    matchScoreLabel_ = new QLabel(tr("Red 0 - 0 Blue"), page);
    matchScoreLabel_->setFont(barBold);
    connectionLabel_ = ui::mutedLabel(tr("Connecting..."), page);
    rejoinBtn_ = new QPushButton(tr("Rejoin"), page);
    rejoinBtn_->setVisible(false);
    auto* leaveBtn = new QPushButton(tr("Leave Match"), page);

    topBar->addWidget(matchPhaseLabel_);
    topBar->addSpacing(12);
    topBar->addWidget(matchScoreLabel_);
    topBar->addSpacing(12);
    topBar->addWidget(connectionLabel_, 1);
    topBar->addWidget(rejoinBtn_);
    topBar->addWidget(leaveBtn);
    root->addLayout(topBar);

    auto* split = new QSplitter(Qt::Horizontal, page);
    runview::RunPageOptions rpOpts;
    rpOpts.settings = settings_.get();
    runPage_ = new runview::RunPage(host_, rpOpts, split);
    runPage_->setMultiplayerPresentation(runview::DriverStationPresentation::SimplifiedClient);
    split->addWidget(runPage_);

    auto* side = new QWidget(split);
    auto* sideLayout = new QVBoxLayout(side);
    sideLayout->setContentsMargins(4, 4, 4, 4);
    sideLayout->addWidget(ui::headingLabel(tr("Match Roster"), side));
    rosterList_ = new QListWidget(side);
    sideLayout->addWidget(rosterList_, 1);
    split->addWidget(side);
    split->setStretchFactor(0, 4);
    split->setStretchFactor(1, 1);

    root->addWidget(split, 1);

    connect(runPage_->driverStationPanel(), &runview::DriverStationPanel::clientReadyToggled, this,
            [this](bool on) { host_.setReady(on); });
    connect(runPage_->driverStationPanel(), &runview::DriverStationPanel::configureControlsRequested, this,
            &ClientWindow::editControls);
    connect(runPage_, &runview::RunPage::multiplayerAllianceRequested, this, [this](sdk::Alliance alliance) {
        if (auto st = host_.requestLobbySetup(alliance, std::nullopt, false); !st) {
            QMessageBox::warning(this, tr("Alliance"), QString::fromStdString(st.error().message));
        } else {
            selectedStartOptionId_.clear();
        }
    });
    connect(runPage_, &runview::RunPage::multiplayerStartPoseRequested, this,
            [this](bool useDefault, sdk::RobotStartPose pose, QString optionId) {
                if (auto st = host_.requestLobbySetup(
                        std::nullopt, useDefault ? std::nullopt : std::optional(pose), useDefault);
                    !st) {
                    QMessageBox::warning(this, tr("Starting Position"), QString::fromStdString(st.error().message));
                } else {
                    selectedStartOptionId_ = useDefault ? QString() : optionId;
                }
            });
    connect(rejoinBtn_, &QPushButton::clicked, this, [this]() { (void)host_.rejoinLastMatch(); });
    connect(leaveBtn, &QPushButton::clicked, this, &ClientWindow::leaveMatch);

    pages_->addWidget(page);
}

void ClientWindow::loadSettings() {
    displayNameEdit_->setText(settings_->value(QStringLiteral("client/displayName"), tr("Driver")).toString());
    inviteEdit_->setText(settings_->value(QStringLiteral("client/lastInvite")).toString());
    const int savedPreset = settings_->value(QStringLiteral("client/relayPreset"), 0).toInt();
    const auto eff = ui::effectiveRelayPreset(savedPreset, appVersion_.toStdString());
    const int idx = relayPresetCombo_->findData(static_cast<int>(eff));
    if (idx >= 0) relayPresetCombo_->setCurrentIndex(idx);
    relayHostEdit_->setText(settings_->value(QStringLiteral("client/customRelayHost")).toString());
    relayPortSpin_->setValue(settings_->value(QStringLiteral("client/customRelayPort"), ui::kDefaultRelayPort).toInt());
    updateServerFields();

    const QString savedMapJson = settings_->value(QStringLiteral("client/inputMap")).toString();
    if (!savedMapJson.isEmpty()) {
        core::config::JsonValueCodec json;
        if (auto pv = json.parse(savedMapJson.toStdString()); pv) {
            inputMap_ = core::match::ManualInputMap::fromValue(pv.value(), robotConfig_);
        }
    }
}

void ClientWindow::saveSettings() const {
    settings_->setValue(QStringLiteral("client/displayName"), displayNameEdit_->text().trimmed());
    settings_->setValue(QStringLiteral("client/lastInvite"), inviteEdit_->text().trimmed());
    settings_->setValue(QStringLiteral("client/relayPreset"), relayPresetCombo_->currentData().toInt());
    settings_->setValue(QStringLiteral("client/customRelayHost"), relayHostEdit_->text().trimmed());
    settings_->setValue(QStringLiteral("client/customRelayPort"), relayPortSpin_->value());
    core::config::JsonValueCodec json;
    settings_->setValue(QStringLiteral("client/inputMap"),
                        QString::fromStdString(json.dump(inputMap_.toValue(), false)));
    settings_->sync();
}

void ClientWindow::updateServerFields() {
    if (!serverForm_ || !customServerRow_) return;
    const auto preset = ui::effectiveRelayPreset(relayPresetCombo_->currentData().toInt(), appVersion_.toStdString());
    serverForm_->setRowVisible(customServerRow_, preset == ui::RelayPreset::Custom);
}

void ClientWindow::refreshJoinStartPositions() {
    if (!startPosCombo_ || !allianceCombo_) return;
    startPosCombo_->clear();
    joinStartOptions_.clear();
    startPosCombo_->addItem(tr("Auto (Game Legal Default — changeable in lobby)"), -1);

    const auto alliance = static_cast<sdk::Alliance>(allianceCombo_->currentData().toInt());
    for (const sdk::StartPosition& sp : robotConfig_.startPositions) {
        if (sp.alliance != alliance) continue;
        const int idx = static_cast<int>(joinStartOptions_.size());
        joinStartOptions_.push_back(sp);
        startPosCombo_->addItem(QString::fromStdString(sp.label.empty() ? sp.id : sp.label), idx);
    }
}

QString ClientWindow::activeRelayHost() const {
    const auto preset = ui::effectiveRelayPreset(relayPresetCombo_->currentData().toInt(), appVersion_.toStdString());
    if (preset == ui::RelayPreset::Development) return QString::fromStdString(ui::developmentRelayHost());
    if (preset == ui::RelayPreset::Custom) return relayHostEdit_->text().trimmed();
    return QString::fromStdString(ui::productionRelayHost());
}

std::uint16_t ClientWindow::activeRelayPort() const {
    const auto preset = ui::effectiveRelayPreset(relayPresetCombo_->currentData().toInt(), appVersion_.toStdString());
    return preset == ui::RelayPreset::Custom ? static_cast<std::uint16_t>(relayPortSpin_->value())
                                             : ui::kDefaultRelayPort;
}

void ClientWindow::pickRobotFile() {
    const QString path = QFileDialog::getOpenFileName(this, tr("Select robot.json"), QString(),
                                                      tr("Robot configuration (*.json)"));
    if (path.isEmpty()) return;

    auto txt = core::config::readTextFile(path.toStdString());
    if (!txt) {
        QMessageBox::warning(this, tr("Load robot.json"), QString::fromStdString(txt.error().message));
        return;
    }
    core::config::JsonValueCodec json;
    auto parsed = json.parse(txt.value());
    if (!parsed) {
        QMessageBox::warning(this, tr("Invalid JSON"), QString::fromStdString(parsed.error().message));
        return;
    }
    core::config::RobotConfigCodec codec;
    auto decoded = codec.fromValue(parsed.value());
    if (!decoded) {
        QMessageBox::warning(this, tr("Invalid robot config"), QString::fromStdString(decoded.error().message));
        return;
    }
    sdk::RobotConfig cfg = std::move(decoded).value();
    const auto issues = sdk::validateRemoteRobotSpec(cfg);
    if (!issues.empty()) {
        sdk::clampRemoteRobotSpec(cfg);
    }
    robotConfig_ = std::move(cfg);
    robotFilePath_ = path;
    inputMap_ = core::match::ManualInputMap::defaultFor(robotConfig_);
    robotFileLabel_->setText(QStringLiteral("%1 (%2)").arg(QString::fromStdString(robotConfig_.name), path));
    refreshJoinStartPositions();
}

void ClientWindow::editControls() {
    InputMapDialog dlg(inputMap_, this);
    if (dlg.exec() == QDialog::Accepted) {
        inputMap_ = dlg.inputMap();
        host_.setInputMap(inputMap_);
        saveSettings();
    }
}

void ClientWindow::testRelayReachability() {
    const QString host = activeRelayHost();
    const std::uint16_t port = activeRelayPort();
    if (host.isEmpty()) {
        relayProbeLabel_->setText(tr("Enter a custom server address first."));
        return;
    }
    relayProbeLabel_->setText(tr("Checking connection…"));
    const auto res = net::probeRelay(host.toStdString(), port, std::chrono::milliseconds{2500});
    if (res.reachable) {
        relayProbeLabel_->setText(tr("Online — %1 ms RTT (%2 active rooms, %3 peers)")
                                      .arg(res.rttMs, 0, 'f', 1)
                                      .arg(res.activeRooms)
                                      .arg(res.activePeers));
    } else {
        relayProbeLabel_->setText(tr("Unreachable: %1").arg(QString::fromStdString(res.error)));
    }
}

void ClientWindow::joinMatch() {
    joinErrorLabel_->clear();
    const QString host = activeRelayHost();
    const std::uint16_t port = activeRelayPort();
    const auto link = net::InviteLink::parseCodeOrUri(inviteEdit_->text().trimmed().toStdString(),
                                                      host.toStdString(), port);
    if (!link) {
        joinErrorLabel_->setText(tr("Invalid room code: %1").arg(QString::fromStdString(link.error().message)));
        return;
    }
    const QString name = displayNameEdit_->text().trimmed().isEmpty() ? tr("Driver") : displayNameEdit_->text().trimmed();
    const auto role = static_cast<sdk::net::ClientRole>(roleCombo_->currentData().toInt());
    const auto alliance = static_cast<sdk::Alliance>(allianceCombo_->currentData().toInt());
    std::optional<sdk::RobotStartPose> preferredStart;
    selectedStartOptionId_.clear();
    if (role != sdk::net::ClientRole::Spectator && startPosCombo_ != nullptr) {
        const int spIdx = startPosCombo_->currentData().toInt();
        if (spIdx >= 0 && static_cast<std::size_t>(spIdx) < joinStartOptions_.size()) {
            const auto& sp = joinStartOptions_[static_cast<std::size_t>(spIdx)];
            preferredStart = sp.pose;
            selectedStartOptionId_ = QString::fromStdString(sp.id);
        }
    }

    const auto st =
        host_.connectMatch(link.value(), name, role, alliance, robotConfig_, inputMap_, std::nullopt, preferredStart);
    if (!st) {
        joinErrorLabel_->setText(QString::fromStdString(st.error().message));
        return;
    }
    rejoinBtn_->setVisible(false);
    lastRosterLines_.clear();
    pages_->setCurrentIndex(1);
    refreshMatchUi();
    saveSettings();
}

void ClientWindow::leaveMatch() {
    host_.disconnectMatch();
    lastRosterLines_.clear();
    pages_->setCurrentIndex(0);
}

void ClientWindow::refreshMatchUi() {
    const auto st = host_.sessionState();
    const auto phase = host_.matchPhase();
    const QString phaseText = QString::fromLatin1(core::match::matchPhaseName(phase));
    matchPhaseLabel_->setText(phaseText);

    double phaseRemainingS = 0.0;
    if (const auto snap = host_.latestSnapshot()) {
        const auto& mi = snap->matchInfo();
        phaseRemainingS = mi.phaseRemainingS;
        matchScoreLabel_->setText(tr("Red %1 - %2 Blue").arg(mi.redScore).arg(mi.blueScore));
    }

    const QString setupNotice = host_.lastSetupNotice();
    if (st == host::ClientSessionState::Joined) {
        QString connText = tr("Connected (%1 ms RTT)").arg(host_.rttMs(), 0, 'f', 0);
        if (!setupNotice.isEmpty()) connText += QStringLiteral(" • %1").arg(setupNotice);
        connectionLabel_->setText(connText);
        rejoinBtn_->setVisible(false);
    } else if (st == host::ClientSessionState::Connecting) {
        connectionLabel_->setText(host_.statusDetail());
        rejoinBtn_->setVisible(false);
    } else {
        connectionLabel_->setText(host_.statusDetail());
        rejoinBtn_->setVisible(host_.canRejoin());
    }

    if (runPage_ != nullptr) {
        runview::RemoteDriverStationState rs;
        rs.phaseName = phaseText;
        rs.phaseRemainingS = phaseRemainingS;
        rs.matchActive = (phase != core::match::MatchPhase::Lobby && phase != core::match::MatchPhase::Ended);
        rs.robotEnabled = (phase == core::match::MatchPhase::Auto || phase == core::match::MatchPhase::Teleop);
        rs.isAuto = (phase == core::match::MatchPhase::Auto);
        rs.localReady = host_.isReady();
        rs.isSpectator = (host_.role() == sdk::net::ClientRole::Spectator);
        const auto station = host_.assignedStation();
        rs.stationText = rs.isSpectator
                             ? tr("Spectator")
                             : tr("%1 %2")
                                   .arg(sdk::proto::allianceOf(station) == sdk::Alliance::Red ? tr("Red") : tr("Blue"))
                                   .arg(sdk::proto::stationNumberOf(station));
        runPage_->setRemoteDriverStationState(rs);

        runview::MultiplayerLobbySetupState setup;
        setup.visible = !rs.isSpectator;
        setup.editable = (st == host::ClientSessionState::Joined && phase == core::match::MatchPhase::Lobby);
        setup.alliance = sdk::proto::allianceOf(station);
        setup.currentPose = host_.currentStartPose();
        setup.selectedOptionId = selectedStartOptionId_;
        setup.notice = setupNotice;
        setup.validatePose = [this](sdk::Alliance a, const sdk::RobotStartPose& p) {
            return host_.validateStartPose(a, p);
        };
        if (setup.visible) {
            for (const sdk::StartPosition& sp : host_.legalStartPresets()) {
                setup.options.push_back({QString::fromStdString(sp.id),
                                         QString::fromStdString(sp.label.empty() ? sp.id : sp.label), sp.alliance,
                                         sp.pose, true, true, {}});
            }
            for (const sdk::StartPosition& sp : robotConfig_.startPositions) {
                const auto check = host_.validateStartPose(sp.alliance, sp.pose);
                setup.options.push_back({QString::fromStdString(sp.id),
                                         QString::fromStdString(sp.label.empty() ? sp.id : sp.label), sp.alliance,
                                         sp.pose, false, check.ok(),
                                         check.ok() ? QString() : QString::fromStdString(check.error().message)});
            }
        }
        runPage_->setMultiplayerLobbySetup(setup);
    }

    QStringList lines;
    for (const auto& m : host_.roster()) {
        const QString roleTag =
            m.role == sdk::net::ClientRole::Spectator
                ? tr("Spec")
                : QStringLiteral("%1%2")
                      .arg(sdk::proto::allianceOf(m.station) == sdk::Alliance::Red ? QStringLiteral("R") : QStringLiteral("B"))
                      .arg(sdk::proto::stationNumberOf(m.station));
        const QString stateTag = !m.connected ? tr("Offline") : (m.ready ? tr("Ready") : tr("Not Ready"));
        lines.push_back(QStringLiteral("[%1] %2 — %3").arg(roleTag, QString::fromStdString(m.displayName), stateTag));
    }
    if (lines != lastRosterLines_) {
        lastRosterLines_ = lines;
        rosterList_->clear();
        rosterList_->addItems(lines);
    }
}

}  // namespace wpiemu::app::client
