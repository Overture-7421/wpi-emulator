#include "client/client_window.h"

#include <QFileDialog>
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

ClientWindow::ClientWindow(host::HostMatchRegistries registries, QString appVersion, QWidget* parent)
    : QMainWindow(parent),
      settings_(QStringLiteral("Overture7421"), QStringLiteral("WpiEmulatorClient")),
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
    auto* outer = new QVBoxLayout(page);
    outer->setContentsMargins(32, 24, 32, 24);
    outer->setSpacing(14);

    auto* title = new QLabel(tr("Join a 3v3 Practice Match"), page);
    QFont f = title->font();
    f.setPointSize(16);
    f.setBold(true);
    title->setFont(f);
    outer->addWidget(title);

    auto* subtitle = ui::mutedLabel(
        tr("Connect to a hosted match as a driver (no robot code required) or as a watch-only spectator."), page);
    outer->addWidget(subtitle);

    auto* playerGroup = new QGroupBox(tr("Player & Match"), page);
    auto* form = new QFormLayout(playerGroup);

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

    inviteEdit_ = new QLineEdit(playerGroup);
    inviteEdit_->setPlaceholderText(QStringLiteral("wpiemu://relay/... or wpiemu://direct/host:port/secret"));
    form->addRow(tr("Invite link:"), inviteEdit_);

    outer->addWidget(playerGroup);

    auto* robotGroup = new QGroupBox(tr("Robot & Controls"), page);
    auto* robotRow = new QHBoxLayout(robotGroup);
    robotFileLabel_ = new QLabel(tr("Built-in Standard Swerve"), robotGroup);
    pickRobotBtn_ = new QPushButton(tr("Load robot.json..."), robotGroup);
    controlsBtn_ = new QPushButton(tr("Configure Controls..."), robotGroup);
    robotRow->addWidget(robotFileLabel_, 1);
    robotRow->addWidget(pickRobotBtn_);
    robotRow->addWidget(controlsBtn_);
    outer->addWidget(robotGroup);

    auto* relayGroup = new QGroupBox(tr("Relay Diagnostics"), page);
    auto* relayForm = new QFormLayout(relayGroup);
    relayPresetCombo_ = ui::quietWheel(new QComboBox(relayGroup));
    relayPresetCombo_->addItem(tr("Production (Azure South Central US)"), static_cast<int>(ui::RelayPreset::Production));
    relayPresetCombo_->addItem(tr("Development (Azure South Central US)"), static_cast<int>(ui::RelayPreset::Development));
    relayPresetCombo_->addItem(tr("Custom"), static_cast<int>(ui::RelayPreset::Custom));
    relayForm->addRow(tr("Relay preset:"), relayPresetCombo_);

    auto* probeRow = new QWidget(relayGroup);
    auto* ph = new QHBoxLayout(probeRow);
    ph->setContentsMargins(0, 0, 0, 0);
    relayHostEdit_ = new QLineEdit(QString::fromStdString(ui::productionRelayHost()), probeRow);
    auto* probeBtn = new QPushButton(tr("Test UDP Reachability"), probeRow);
    relayProbeLabel_ = ui::mutedLabel(QString(), probeRow);
    ph->addWidget(relayHostEdit_, 1);
    ph->addWidget(probeBtn);
    relayForm->addRow(tr("Relay host:"), probeRow);
    relayForm->addRow(QString(), relayProbeLabel_);
    outer->addWidget(relayGroup);

    joinErrorLabel_ = new QLabel(page);
    joinErrorLabel_->setStyleSheet(QStringLiteral("color: #e5484d;"));
    joinErrorLabel_->setWordWrap(true);
    outer->addWidget(joinErrorLabel_);

    auto* btnRow = new QHBoxLayout();
    btnRow->addStretch();
    joinBtn_ = new QPushButton(tr("Join Match"), page);
    joinBtn_->setMinimumHeight(36);
    btnRow->addWidget(joinBtn_);
    outer->addLayout(btnRow);
    outer->addStretch();

    connect(roleCombo_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this](int) {
        const bool isSpec = roleCombo_->currentData().toInt() == static_cast<int>(sdk::net::ClientRole::Spectator);
        allianceCombo_->setEnabled(!isSpec);
        pickRobotBtn_->setEnabled(!isSpec);
        controlsBtn_->setEnabled(!isSpec);
    });
    connect(relayPresetCombo_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this](int) {
        const auto preset = static_cast<ui::RelayPreset>(relayPresetCombo_->currentData().toInt());
        if (preset == ui::RelayPreset::Production) {
            relayHostEdit_->setText(QString::fromStdString(ui::productionRelayHost()));
        } else if (preset == ui::RelayPreset::Development) {
            relayHostEdit_->setText(QString::fromStdString(ui::developmentRelayHost()));
        }
    });
    connect(pickRobotBtn_, &QPushButton::clicked, this, &ClientWindow::pickRobotFile);
    connect(controlsBtn_, &QPushButton::clicked, this, &ClientWindow::editControls);
    connect(probeBtn, &QPushButton::clicked, this, &ClientWindow::testRelayReachability);
    connect(joinBtn_, &QPushButton::clicked, this, &ClientWindow::joinMatch);

    pages_->addWidget(page);
}

void ClientWindow::buildMatchPage() {
    auto* page = new QWidget(this);
    auto* root = new QVBoxLayout(page);
    root->setContentsMargins(6, 6, 6, 6);
    root->setSpacing(6);

    auto* topBar = new QHBoxLayout();
    matchPhaseLabel_ = new QLabel(tr("Lobby"), page);
    matchScoreLabel_ = new QLabel(tr("Red 0 - 0 Blue"), page);
    connectionLabel_ = ui::mutedLabel(tr("Connecting..."), page);
    readyBtn_ = new QPushButton(tr("Ready"), page);
    readyBtn_->setCheckable(true);
    rejoinBtn_ = new QPushButton(tr("Rejoin"), page);
    rejoinBtn_->setVisible(false);
    auto* leaveBtn = new QPushButton(tr("Leave Match"), page);

    topBar->addWidget(matchPhaseLabel_);
    topBar->addSpacing(12);
    topBar->addWidget(matchScoreLabel_);
    topBar->addSpacing(12);
    topBar->addWidget(connectionLabel_, 1);
    topBar->addWidget(readyBtn_);
    topBar->addWidget(rejoinBtn_);
    topBar->addWidget(leaveBtn);
    root->addLayout(topBar);

    auto* split = new QSplitter(Qt::Horizontal, page);
    runview::RunPageOptions rpOpts;
    rpOpts.settings = &settings_;
    runPage_ = new runview::RunPage(host_, rpOpts, split);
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

    connect(readyBtn_, &QPushButton::toggled, this, [this](bool on) {
        host_.setReady(on);
        readyBtn_->setText(on ? tr("Ready (cancel)") : tr("Ready"));
    });
    connect(rejoinBtn_, &QPushButton::clicked, this, [this]() { (void)host_.rejoinLastMatch(); });
    connect(leaveBtn, &QPushButton::clicked, this, &ClientWindow::leaveMatch);

    pages_->addWidget(page);
}

void ClientWindow::loadSettings() {
    displayNameEdit_->setText(settings_.value(QStringLiteral("client/displayName"), tr("Driver")).toString());
    inviteEdit_->setText(settings_.value(QStringLiteral("client/lastInvite")).toString());
    const QString savedMapJson = settings_.value(QStringLiteral("client/inputMap")).toString();
    if (!savedMapJson.isEmpty()) {
        core::config::JsonValueCodec json;
        if (auto pv = json.parse(savedMapJson.toStdString()); pv) {
            inputMap_ = core::match::ManualInputMap::fromValue(pv.value(), robotConfig_);
        }
    }
}

void ClientWindow::saveSettings() const {
    auto& mutableSettings = const_cast<QSettings&>(settings_);
    mutableSettings.setValue(QStringLiteral("client/displayName"), displayNameEdit_->text().trimmed());
    mutableSettings.setValue(QStringLiteral("client/lastInvite"), inviteEdit_->text().trimmed());
    core::config::JsonValueCodec json;
    mutableSettings.setValue(QStringLiteral("client/inputMap"),
                             QString::fromStdString(json.dump(inputMap_.toValue(), false)));
    mutableSettings.sync();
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
    const QString host = relayHostEdit_->text().trimmed();
    if (host.isEmpty()) return;
    relayProbeLabel_->setText(tr("Probing %1:%2 (UDP)...").arg(host).arg(ui::kDefaultRelayPort));
    const auto res = net::probeRelay(host.toStdString(), ui::kDefaultRelayPort, std::chrono::milliseconds{2500});
    if (res.reachable) {
        relayProbeLabel_->setText(tr("Reachable: %1 ms RTT (%2 rooms, %3 peers)")
                                      .arg(res.rttMs, 0, 'f', 1)
                                      .arg(res.activeRooms)
                                      .arg(res.activePeers));
    } else {
        relayProbeLabel_->setText(tr("Unreachable: %1").arg(QString::fromStdString(res.error)));
    }
}

void ClientWindow::joinMatch() {
    joinErrorLabel_->clear();
    const auto link = net::InviteLink::parse(inviteEdit_->text().trimmed().toStdString());
    if (!link) {
        joinErrorLabel_->setText(tr("Invalid invite link: %1").arg(QString::fromStdString(link.error().message)));
        return;
    }
    const QString name = displayNameEdit_->text().trimmed().isEmpty() ? tr("Driver") : displayNameEdit_->text().trimmed();
    const auto role = static_cast<sdk::net::ClientRole>(roleCombo_->currentData().toInt());
    const auto alliance = static_cast<sdk::Alliance>(allianceCombo_->currentData().toInt());

    const auto st = host_.connectMatch(link.value(), name, role, alliance, robotConfig_, inputMap_);
    if (!st) {
        joinErrorLabel_->setText(QString::fromStdString(st.error().message));
        return;
    }
    readyBtn_->setChecked(false);
    readyBtn_->setVisible(role != sdk::net::ClientRole::Spectator);
    rejoinBtn_->setVisible(false);
    pages_->setCurrentIndex(1);
    saveSettings();
}

void ClientWindow::leaveMatch() {
    host_.disconnectMatch();
    pages_->setCurrentIndex(0);
}

void ClientWindow::refreshMatchUi() {
    const auto st = host_.sessionState();
    const auto phase = host_.matchPhase();
    matchPhaseLabel_->setText(QString::fromLatin1(core::match::matchPhaseName(phase)));

    if (const auto snap = host_.latestSnapshot()) {
        const auto& mi = snap->matchInfo();
        matchScoreLabel_->setText(tr("Red %1 - %2 Blue").arg(mi.redScore).arg(mi.blueScore));
    }

    if (st == host::ClientSessionState::Joined) {
        connectionLabel_->setText(tr("Connected (%1 ms RTT)").arg(host_.rttMs(), 0, 'f', 0));
        rejoinBtn_->setVisible(false);
    } else if (st == host::ClientSessionState::Connecting) {
        connectionLabel_->setText(host_.statusDetail());
        rejoinBtn_->setVisible(false);
    } else {
        connectionLabel_->setText(host_.statusDetail());
        rejoinBtn_->setVisible(host_.canRejoin());
    }

    rosterList_->clear();
    for (const auto& m : host_.roster()) {
        const QString roleTag =
            m.role == sdk::net::ClientRole::Spectator
                ? tr("Spec")
                : QStringLiteral("%1%2")
                      .arg(sdk::proto::allianceOf(m.station) == sdk::Alliance::Red ? QStringLiteral("R") : QStringLiteral("B"))
                      .arg(sdk::proto::stationNumberOf(m.station));
        const QString stateTag = !m.connected ? tr("Offline") : (m.ready ? tr("Ready") : tr("Not Ready"));
        rosterList_->addItem(
            QStringLiteral("[%1] %2 — %3").arg(roleTag, QString::fromStdString(m.displayName), stateTag));
    }
}

}  // namespace wpiemu::app::client
