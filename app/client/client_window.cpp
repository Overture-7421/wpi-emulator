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
#include "match_ui/match_view_projection.h"
#include "ui/relay_presets.h"
#include "ui/widget_support.h"
#include "wpiemu/core/config/config_store.h"
#include "wpiemu/core/config/json_codec.h"
#include "wpiemu/core/config/robot_config_codec.h"
#include "wpiemu/net/crypto.h"
#include "wpiemu/net/match_link.h"
#include "wpiemu/sdk/config/remote_spec_limits.h"

namespace wpiemu::app::client {

ClientWindow::ClientWindow(host::HostMatchRegistries registries, QString appVersion, QWidget* parent,
                           const QString& settingsFile)
    : QMainWindow(parent),
      settings_(settingsFile.isEmpty()
                    ? std::make_unique<QSettings>(QStringLiteral("Overture7421"), QStringLiteral("WpiEmulatorClient"))
                    : std::make_unique<QSettings>(settingsFile, QSettings::IniFormat)),
      appVersion_(appVersion),
      host_(registries, std::move(appVersion), this),
      robotConfig_(match_ui::makeDefaultSwerveRobot()),
      inputMap_(core::match::ManualInputMap::defaultFor(robotConfig_)) {
    setWindowTitle(tr("WPI Emulator Client (Remote Match)"));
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

    auto* title = new QLabel(tr("Join a Remote Practice Match"), container);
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
        pickRobotBtn_->setEnabled(!isSpec);
        controlsBtn_->setEnabled(!isSpec);
    });
    connect(relayPresetCombo_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this](int) {
        relayProbeLabel_->clear();
        updateServerFields();
    });
    connect(pickRobotBtn_, &QPushButton::clicked, this, &ClientWindow::pickRobotFile);
    connect(controlsBtn_, &QPushButton::clicked, this, &ClientWindow::editControls);
    connect(probeBtn, &QPushButton::clicked, this, &ClientWindow::testRelayReachability);
    connect(joinBtn_, &QPushButton::clicked, this, &ClientWindow::joinMatch);

    pages_->addWidget(page);
    updateServerFields();
}

void ClientWindow::buildMatchPage() {
    auto* page = new QWidget(this);
    auto* root = new QVBoxLayout(page);
    root->setContentsMargins(0, 0, 0, 0);
    root->setSpacing(0);

    runview::RunPageOptions rpOpts;
    rpOpts.settings = settings_.get();
    runPage_ = new runview::RunPage(host_.runtimeHost(), rpOpts, page);
    runPage_->setMultiplayerPresentation(runview::DriverStationPresentation::SimplifiedClient);
    root->addWidget(runPage_, 1);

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
    connect(runPage_, &runview::RunPage::matchRejoinRequested, this, [this]() { (void)host_.rejoinLastMatch(); });
    connect(runPage_, &runview::RunPage::matchLeaveRequested, this, &ClientWindow::leaveMatch);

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

QString ClientWindow::activeRelayHost() const {
    return match_ui::resolveRelayHost(relayPresetCombo_->currentData().toInt(), relayHostEdit_->text(), appVersion_,
                                      /*fallbackToProduction=*/false);
}

std::uint16_t ClientWindow::activeRelayPort() const {
    return match_ui::resolveRelayPort(relayPresetCombo_->currentData().toInt(),
                                      static_cast<std::uint16_t>(relayPortSpin_->value()), appVersion_);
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
    selectedStartOptionId_.clear();

    const auto st = host_.connectMatch(link.value(), name, role, sdk::Alliance::Blue, robotConfig_, inputMap_);
    if (!st) {
        joinErrorLabel_->setText(QString::fromStdString(st.error().message));
        return;
    }
    pages_->setCurrentIndex(1);
    refreshMatchUi();
    saveSettings();
}

void ClientWindow::leaveMatch() {
    host_.disconnectMatch();
    if (runPage_ != nullptr) runPage_->setMatchPanel(runview::MatchPanelState{});
    pages_->setCurrentIndex(0);
}

void ClientWindow::refreshMatchUi() {
    if (runPage_ == nullptr) return;
    const auto view = host_.projectRunView(pages_->currentIndex() == 1, selectedStartOptionId_);
    runPage_->setRemoteDriverStationState(view.driverStation);
    runPage_->setMultiplayerLobbySetup(view.lobbySetup);
    runPage_->setMatchPanel(view.matchPanel);
}

}  // namespace wpiemu::app::client
