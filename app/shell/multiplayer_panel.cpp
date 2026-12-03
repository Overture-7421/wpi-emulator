#include "shell/multiplayer_panel.h"

#include <QApplication>
#include <QClipboard>
#include <QFontDatabase>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QMessageBox>
#include <QTabWidget>
#include <QTimer>
#include <QVBoxLayout>

#include "ui/relay_presets.h"
#include "ui/widget_support.h"

namespace wpiemu::app {
namespace {

constexpr int kHostModeOnlineRelay = 0;
constexpr int kHostModeCustomRelay = 1;
constexpr int kHostModeDirectIp = 2;

QFont codeFont(int pointSize) {
    QFont f = QFontDatabase::systemFont(QFontDatabase::FixedFont);
    f.setPointSize(pointSize);
    f.setBold(true);
    return f;
}

}  // namespace

MultiplayerDialog::MultiplayerDialog(AppServices& services, QWidget* parent)
    : QDialog(parent, Qt::Window), services_(services), model_(services.multiplayer()) {
    setWindowTitle(tr("Multiplayer Lobby (3v3 Experimental)"));
    resize(680, 620);

    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(14, 14, 14, 14);
    auto* tabs = new QTabWidget(this);

    auto* hostTab = new QWidget(tabs);
    buildHostTab(hostTab);
    tabs->addTab(hostTab, tr("Host Match"));

    auto* joinTab = new QWidget(tabs);
    buildJoinTab(joinTab);
    tabs->addTab(joinTab, tr("Join Match"));

    root->addWidget(tabs);

    connect(&model_, &MultiplayerPanelModel::changed, this, &MultiplayerDialog::refreshUi);
    connect(&services_.session(), &ProjectSession::projectChanged, this, &MultiplayerDialog::refreshProjectControls);
    connect(&services_.session(), &ProjectSession::configChanged, this, &MultiplayerDialog::refreshProjectControls);
    connect(&services_.settings(), &AppSettings::changed, this, [this](const AppSettingsData&) {
        if (modeCombo_ && modeCombo_->count() > 0) {
            modeCombo_->setItemText(0, tr("Online Relay (%1)").arg(model_.configuredRelayLabel()));
        }
        if (joinServerCombo_ && joinServerCombo_->count() > 0) {
            joinServerCombo_->setItemText(0, tr("Default (%1)").arg(model_.configuredRelayLabel()));
        }
    });
    updateHostConnectionFields();
    updateJoinServerFields();
    refreshProjectControls();
    refreshUi();
}

MultiplayerDialog::~MultiplayerDialog() = default;

void MultiplayerDialog::buildHostTab(QWidget* tab) {
    auto* root = new QVBoxLayout(tab);
    root->setContentsMargins(12, 12, 12, 12);
    root->setSpacing(10);

    auto* setupGroup = new QGroupBox(tr("Match Settings"), tab);
    hostForm_ = new QFormLayout(setupGroup);
    hostForm_->setVerticalSpacing(8);

    hostNameEdit_ = new QLineEdit(tr("Host"), setupGroup);
    hostNameEdit_->setMaxLength(40);
    hostForm_->addRow(tr("Display name:"), hostNameEdit_);

    gameCombo_ = ui::quietWheel(new QComboBox(setupGroup));
    gameCombo_->addItem(tr("Plain default FRC field (no game)"), QString());
    for (const sdk::IGameModule* mod : services_.plugins().list()) {
        const sdk::GameMetadata meta = mod->metadata();
        gameCombo_->addItem(QString::fromStdString(meta.displayName), QString::fromStdString(meta.id));
    }
    if (gameCombo_->count() > 1) gameCombo_->setCurrentIndex(1);
    hostForm_->addRow(tr("Game:"), gameCombo_);

    hostAllianceCombo_ = ui::quietWheel(new QComboBox(setupGroup));
    hostAllianceCombo_->addItem(tr("Blue Alliance"), static_cast<int>(sdk::Alliance::Blue));
    hostAllianceCombo_->addItem(tr("Red Alliance"), static_cast<int>(sdk::Alliance::Red));
    hostForm_->addRow(tr("Alliance:"), hostAllianceCombo_);

    hostStartPosCombo_ = ui::quietWheel(new QComboBox(setupGroup));
    hostForm_->addRow(tr("Start position:"), hostStartPosCombo_);

    modeCombo_ = ui::quietWheel(new QComboBox(setupGroup));
    modeCombo_->addItem(tr("Online Relay (%1)").arg(model_.configuredRelayLabel()), kHostModeOnlineRelay);
    modeCombo_->addItem(tr("Direct IP (LAN / Localhost)"), kHostModeDirectIp);
    modeCombo_->addItem(tr("Custom Relay Server"), kHostModeCustomRelay);
    hostForm_->addRow(tr("Connection:"), modeCombo_);

    customRelayRow_ = new QWidget(setupGroup);
    auto* customLayout = new QHBoxLayout(customRelayRow_);
    customLayout->setContentsMargins(0, 0, 0, 0);
    relayHostEdit_ = new QLineEdit(services_.settings().data().customRelayHost, customRelayRow_);
    relayHostEdit_->setPlaceholderText(tr("relay.example.com"));
    relayPortSpin_ = new QSpinBox(customRelayRow_);
    relayPortSpin_->setRange(1, 65535);
    relayPortSpin_->setValue(ui::kDefaultRelayPort);
    relayPortSpin_->setPrefix(QStringLiteral(":"));
    customLayout->addWidget(relayHostEdit_, 1);
    customLayout->addWidget(relayPortSpin_);
    hostForm_->addRow(tr("Custom server:"), customRelayRow_);

    directAdvertiseEdit_ = new QLineEdit(QStringLiteral("127.0.0.1"), setupGroup);
    directAdvertiseEdit_->setPlaceholderText(tr("LAN IP or 127.0.0.1"));
    hostForm_->addRow(tr("Advertise IP:"), directAdvertiseEdit_);

    hostProjectLabel_ = ui::mutedLabel(QString(), setupGroup);
    hostForm_->addRow(tr("Robot project:"), hostProjectLabel_);

    spectatorsCheck_ = new QCheckBox(tr("Allow watch-only spectators (max 6)"), setupGroup);
    spectatorsCheck_->setChecked(true);
    hostForm_->addRow(QString(), spectatorsCheck_);
    root->addWidget(setupGroup);

    auto* startRow = new QHBoxLayout();
    hostToggleBtn_ = new QPushButton(tr("Create Room"), tab);
    hostToggleBtn_->setMinimumHeight(32);
    hostViewFieldBtn_ = new QPushButton(tr("View Live 3D Field"), tab);
    hostViewFieldBtn_->setEnabled(false);
    hostStatusLabel_ = ui::mutedLabel(tr("Not hosting"), tab);
    startRow->addWidget(hostToggleBtn_);
    startRow->addWidget(hostViewFieldBtn_);
    startRow->addWidget(hostStatusLabel_, 1);
    root->addLayout(startRow);

    hostRobotStatusLabel_ = ui::mutedLabel(QString(), tab);
    root->addWidget(hostRobotStatusLabel_);

    auto* codeGroup = new QGroupBox(tab);
    auto* codeLayout = new QVBoxLayout(codeGroup);
    codeLayout->setSpacing(6);
    shareCodeTitle_ = new QLabel(tr("Room Code"), codeGroup);
    QFont titleFont = shareCodeTitle_->font();
    titleFont.setBold(true);
    shareCodeTitle_->setFont(titleFont);
    codeLayout->addWidget(shareCodeTitle_);

    auto* inviteRow = new QHBoxLayout();
    inviteOutEdit_ = new QLineEdit(codeGroup);
    inviteOutEdit_->setReadOnly(true);
    inviteOutEdit_->setFont(codeFont(11));
    inviteOutEdit_->setPlaceholderText(tr("Create a room to generate a room code"));
    copyInviteBtn_ = new QPushButton(tr("Copy Code"), codeGroup);
    copyInviteBtn_->setEnabled(false);
    inviteRow->addWidget(inviteOutEdit_, 1);
    inviteRow->addWidget(copyInviteBtn_);
    codeLayout->addLayout(inviteRow);

    shareCodeHint_ = ui::mutedLabel(tr("Share this room code with other players and spectators."), codeGroup);
    codeLayout->addWidget(shareCodeHint_);
    root->addWidget(codeGroup);

    auto* rosterGroup = new QGroupBox(tr("Lobby Roster"), tab);
    auto* rosterLayout = new QVBoxLayout(rosterGroup);
    hostRosterList_ = new QListWidget(rosterGroup);
    rosterLayout->addWidget(hostRosterList_, 1);

    auto* adminRow = new QHBoxLayout();
    stationAssignCombo_ = ui::quietWheel(new QComboBox(rosterGroup));
    stationAssignCombo_->addItem(tr("Red 1"), static_cast<int>(sdk::proto::AllianceStation::Red1));
    stationAssignCombo_->addItem(tr("Red 2"), static_cast<int>(sdk::proto::AllianceStation::Red2));
    stationAssignCombo_->addItem(tr("Red 3"), static_cast<int>(sdk::proto::AllianceStation::Red3));
    stationAssignCombo_->addItem(tr("Blue 1"), static_cast<int>(sdk::proto::AllianceStation::Blue1));
    stationAssignCombo_->addItem(tr("Blue 2"), static_cast<int>(sdk::proto::AllianceStation::Blue2));
    stationAssignCombo_->addItem(tr("Blue 3"), static_cast<int>(sdk::proto::AllianceStation::Blue3));
    assignStationBtn_ = new QPushButton(tr("Assign Station"), rosterGroup);
    kickBtn_ = new QPushButton(tr("Kick"), rosterGroup);
    adminRow->addWidget(stationAssignCombo_);
    adminRow->addWidget(assignStationBtn_);
    adminRow->addWidget(kickBtn_);
    adminRow->addStretch();
    rosterLayout->addLayout(adminRow);
    root->addWidget(rosterGroup, 1);

    auto* matchRow = new QHBoxLayout();
    startMatchBtn_ = new QPushButton(tr("Start Match"), tab);
    startMatchBtn_->setMinimumHeight(32);
    abortMatchBtn_ = new QPushButton(tr("E-Stop Match"), tab);
    lobbyBtn_ = new QPushButton(tr("Return to Lobby"), tab);
    matchRow->addWidget(startMatchBtn_);
    matchRow->addWidget(abortMatchBtn_);
    matchRow->addWidget(lobbyBtn_);
    matchRow->addStretch();
    root->addLayout(matchRow);

    connect(modeCombo_, qOverload<int>(&QComboBox::currentIndexChanged), this,
            [this](int) { updateHostConnectionFields(); });
    connect(gameCombo_, qOverload<int>(&QComboBox::currentIndexChanged), this,
            [this](int) { refreshHostStartPositions(); });
    connect(hostAllianceCombo_, qOverload<int>(&QComboBox::currentIndexChanged), this,
            [this](int) { refreshHostStartPositions(); });
    connect(spectatorsCheck_, &QCheckBox::toggled, &model_, &MultiplayerPanelModel::setSpectatorsEnabled);
    connect(hostToggleBtn_, &QPushButton::clicked, this, [this]() {
        if (model_.hosting()) {
            model_.stopHosting();
            return;
        }
        const int mode = modeCombo_->currentData().toInt();
        const bool useRelay = (mode != kHostModeDirectIp);
        const bool isCustom = (mode == kHostModeCustomRelay);
        const QString relayHost = isCustom ? relayHostEdit_->text().trimmed() : model_.configuredRelayHost();
        if (isCustom && relayHost.isEmpty()) {
            QMessageBox::warning(this, tr("Host Match"), tr("Enter a custom relay server address."));
            return;
        }
        const std::uint16_t port =
            isCustom ? static_cast<std::uint16_t>(relayPortSpin_->value()) : ui::kDefaultRelayPort;
        const QString advertise = (mode == kHostModeDirectIp) ? directAdvertiseEdit_->text().trimmed() : QString();
        const auto hostAlliance = static_cast<sdk::Alliance>(hostAllianceCombo_->currentData().toInt());
        std::optional<sdk::RobotStartPose> hostStartPose;
        QString startOptId;
        const int spIdx = hostStartPosCombo_->currentData().toInt();
        if (spIdx >= 0 && static_cast<std::size_t>(spIdx) < hostStartOptions_.size()) {
            const auto& sp = hostStartOptions_[static_cast<std::size_t>(spIdx)];
            hostStartPose = sp.pose;
            startOptId = QString::fromStdString(sp.id);
        }

        const auto st = model_.startHosting(hostNameEdit_->text(), useRelay, relayHost, port,
                                            spectatorsCheck_->isChecked(), gameCombo_->currentData().toString(),
                                            model_.activeRobotConfig(), advertise, isCustom, hostAlliance,
                                            hostStartPose, startOptId);
        if (!st) QMessageBox::warning(this, tr("Host Match"), QString::fromStdString(st.error().message));
    });
    connect(hostViewFieldBtn_, &QPushButton::clicked, this, [this]() {
        emit viewFieldRequested();
        hide();
    });
    connect(copyInviteBtn_, &QPushButton::clicked, this, [this]() {
        if (QClipboard* cb = QApplication::clipboard()) cb->setText(inviteOutEdit_->text());
        copyInviteBtn_->setText(tr("Copied!"));
        QTimer::singleShot(1500, this, [this]() {
            copyInviteBtn_->setText(model_.hostingWithBuiltInRelay() ? tr("Copy Code") : tr("Copy Invite"));
        });
    });
    connect(assignStationBtn_, &QPushButton::clicked, this, [this]() {
        const auto* item = hostRosterList_->currentItem();
        if (!item) return;
        const auto peerId = static_cast<sdk::net::PeerId>(item->data(Qt::UserRole).toUInt());
        const auto station = static_cast<sdk::proto::AllianceStation>(stationAssignCombo_->currentData().toInt());
        (void)model_.assignStation(peerId, station);
    });
    connect(kickBtn_, &QPushButton::clicked, this, [this]() {
        const auto* item = hostRosterList_->currentItem();
        if (!item) return;
        const auto peerId = static_cast<sdk::net::PeerId>(item->data(Qt::UserRole).toUInt());
        (void)model_.kickPeer(peerId);
    });
    connect(startMatchBtn_, &QPushButton::clicked, this, [this]() {
        if (model_.startMatch()) {
            emit viewFieldRequested();
            hide();
        }
    });
    connect(abortMatchBtn_, &QPushButton::clicked, &model_, &MultiplayerPanelModel::abortMatch);
    connect(lobbyBtn_, &QPushButton::clicked, &model_, &MultiplayerPanelModel::returnToLobby);
}

void MultiplayerDialog::buildJoinTab(QWidget* tab) {
    auto* root = new QVBoxLayout(tab);
    root->setContentsMargins(12, 12, 12, 12);
    root->setSpacing(10);

    auto* connGroup = new QGroupBox(tr("Join an Existing Match"), tab);
    joinForm_ = new QFormLayout(connGroup);
    joinForm_->setVerticalSpacing(8);

    joinInviteEdit_ = new QLineEdit(connGroup);
    joinInviteEdit_->setFont(codeFont(11));
    joinInviteEdit_->setPlaceholderText(tr("Enter room code (e.g. XXXX-XXXX-XXXX-...)"));
    joinInviteEdit_->setToolTip(tr("Paste a room code from the host, or a full invite link for direct LAN / custom servers."));
    joinForm_->addRow(tr("Room code:"), joinInviteEdit_);

    joinNameEdit_ = new QLineEdit(tr("Team Robot"), connGroup);
    joinNameEdit_->setMaxLength(40);
    joinForm_->addRow(tr("Display name:"), joinNameEdit_);

    joinAllianceCombo_ = ui::quietWheel(new QComboBox(connGroup));
    joinAllianceCombo_->addItem(tr("Blue Alliance"), static_cast<int>(sdk::Alliance::Blue));
    joinAllianceCombo_->addItem(tr("Red Alliance"), static_cast<int>(sdk::Alliance::Red));
    joinForm_->addRow(tr("Preferred alliance:"), joinAllianceCombo_);

    joinStartPosCombo_ = ui::quietWheel(new QComboBox(connGroup));
    joinStartPosCombo_->setToolTip(
        tr("Select a starting position from your robot config, or choose after joining in the lobby."));
    joinForm_->addRow(tr("Start position:"), joinStartPosCombo_);

    joinServerCombo_ = ui::quietWheel(new QComboBox(connGroup));
    joinServerCombo_->addItem(tr("Default (%1)").arg(model_.configuredRelayLabel()), 0);
    joinServerCombo_->addItem(tr("Custom Relay Server"), 1);
    joinForm_->addRow(tr("Server:"), joinServerCombo_);

    joinCustomServerRow_ = new QWidget(connGroup);
    auto* jCustomLayout = new QHBoxLayout(joinCustomServerRow_);
    jCustomLayout->setContentsMargins(0, 0, 0, 0);
    joinCustomHostEdit_ = new QLineEdit(services_.settings().data().customRelayHost, joinCustomServerRow_);
    joinCustomHostEdit_->setPlaceholderText(tr("relay.example.com"));
    joinCustomPortSpin_ = new QSpinBox(joinCustomServerRow_);
    joinCustomPortSpin_->setRange(1, 65535);
    joinCustomPortSpin_->setValue(ui::kDefaultRelayPort);
    joinCustomPortSpin_->setPrefix(QStringLiteral(":"));
    jCustomLayout->addWidget(joinCustomHostEdit_, 1);
    jCustomLayout->addWidget(joinCustomPortSpin_);
    joinForm_->addRow(tr("Custom server:"), joinCustomServerRow_);

    joinProjectLabel_ = ui::mutedLabel(QString(), connGroup);
    joinForm_->addRow(tr("Robot project:"), joinProjectLabel_);

    root->addWidget(connGroup);

    auto* row = new QHBoxLayout();
    joinToggleBtn_ = new QPushButton(tr("Join Match"), tab);
    joinToggleBtn_->setMinimumHeight(32);
    joinViewFieldBtn_ = new QPushButton(tr("View Live 3D Field"), tab);
    joinViewFieldBtn_->setEnabled(false);
    clientReadyBtn_ = new QPushButton(tr("Ready"), tab);
    clientReadyBtn_->setCheckable(true);
    clientReadyBtn_->setEnabled(false);
    clientStatusLabel_ = ui::mutedLabel(tr("Not connected"), tab);
    row->addWidget(joinToggleBtn_);
    row->addWidget(joinViewFieldBtn_);
    row->addWidget(clientReadyBtn_);
    row->addWidget(clientStatusLabel_, 1);
    root->addLayout(row);

    joinRobotStatusLabel_ = ui::mutedLabel(QString(), tab);
    root->addWidget(joinRobotStatusLabel_);

    clientRosterList_ = new QListWidget(tab);
    root->addWidget(clientRosterList_, 1);

    connect(joinServerCombo_, qOverload<int>(&QComboBox::currentIndexChanged), this,
            [this](int) { updateJoinServerFields(); });
    connect(joinAllianceCombo_, qOverload<int>(&QComboBox::currentIndexChanged), this,
            [this](int) { refreshJoinStartPositions(); });
    connect(joinToggleBtn_, &QPushButton::clicked, this, [this]() {
        if (model_.joinedAsClient()) {
            model_.leaveMatch();
            clientReadyBtn_->setChecked(false);
            return;
        }
        const auto alliance = static_cast<sdk::Alliance>(joinAllianceCombo_->currentData().toInt());
        const bool useCustom = joinServerCombo_->currentData().toInt() == 1;
        const QString hostOverride = useCustom ? joinCustomHostEdit_->text().trimmed() : QString();
        const std::uint16_t port =
            useCustom ? static_cast<std::uint16_t>(joinCustomPortSpin_->value()) : ui::kDefaultRelayPort;
        std::optional<sdk::RobotStartPose> preferredStart;
        QString startOptId;
        const int spIdx = joinStartPosCombo_->currentData().toInt();
        if (spIdx >= 0 && static_cast<std::size_t>(spIdx) < joinStartOptions_.size()) {
            const auto& sp = joinStartOptions_[static_cast<std::size_t>(spIdx)];
            preferredStart = sp.pose;
            startOptId = QString::fromStdString(sp.id);
        }
        const auto st = model_.joinAsEmulator(joinInviteEdit_->text(), joinNameEdit_->text(), alliance,
                                              model_.activeRobotConfig(), hostOverride, port, preferredStart,
                                              startOptId);
        if (!st) QMessageBox::warning(this, tr("Join Match"), QString::fromStdString(st.error().message));
    });
    connect(joinViewFieldBtn_, &QPushButton::clicked, this, [this]() {
        emit viewFieldRequested();
        hide();
    });
    connect(clientReadyBtn_, &QPushButton::toggled, &model_, &MultiplayerPanelModel::setClientReady);
}

void MultiplayerDialog::refreshHostStartPositions() {
    if (!hostStartPosCombo_ || !gameCombo_ || !hostAllianceCombo_) return;
    hostStartPosCombo_->clear();
    hostStartOptions_.clear();
    hostStartPosCombo_->addItem(tr("Auto (Game Legal Default)"), -1);

    const QString gameId = gameCombo_->currentData().toString();
    const auto alliance = static_cast<sdk::Alliance>(hostAllianceCombo_->currentData().toInt());
    const sdk::RobotConfig cfg = model_.activeRobotConfig();

    for (const sdk::StartPosition& sp : model_.legalStartPresetsForGame(gameId, cfg.chassis)) {
        if (sp.alliance != alliance) continue;
        const int idx = static_cast<int>(hostStartOptions_.size());
        hostStartOptions_.push_back(sp);
        hostStartPosCombo_->addItem(QString::fromStdString(sp.label.empty() ? sp.id : sp.label), idx);
    }
    for (const sdk::StartPosition& sp : cfg.startPositions) {
        if (sp.alliance != alliance) continue;
        if (!model_.validateStartPoseForGame(gameId, alliance, sp.pose, cfg.chassis).ok()) continue;
        const int idx = static_cast<int>(hostStartOptions_.size());
        hostStartOptions_.push_back(sp);
        hostStartPosCombo_->addItem(
            tr("Robot: %1").arg(QString::fromStdString(sp.label.empty() ? sp.id : sp.label)), idx);
    }
}

void MultiplayerDialog::refreshJoinStartPositions() {
    if (!joinStartPosCombo_ || !joinAllianceCombo_) return;
    joinStartPosCombo_->clear();
    joinStartOptions_.clear();
    joinStartPosCombo_->addItem(tr("Auto (Game Legal Default — changeable in lobby)"), -1);

    const auto alliance = static_cast<sdk::Alliance>(joinAllianceCombo_->currentData().toInt());
    const sdk::RobotConfig cfg = model_.activeRobotConfig();
    for (const sdk::StartPosition& sp : cfg.startPositions) {
        if (sp.alliance != alliance) continue;
        const int idx = static_cast<int>(joinStartOptions_.size());
        joinStartOptions_.push_back(sp);
        joinStartPosCombo_->addItem(QString::fromStdString(sp.label.empty() ? sp.id : sp.label), idx);
    }
}

void MultiplayerDialog::refreshProjectControls() {
    const bool hasProj = model_.hasOpenProject();
    const QString label = hasProj ? model_.openProjectName()
                                  : tr("None open (open a WPILib project to run robot code)");
    for (QLabel* lbl : {hostProjectLabel_, joinProjectLabel_}) {
        if (lbl) lbl->setText(label);
    }
    refreshHostStartPositions();
    refreshJoinStartPositions();
}

void MultiplayerDialog::updateHostConnectionFields() {
    if (!hostForm_) return;
    const int mode = modeCombo_->currentData().toInt();
    hostForm_->setRowVisible(customRelayRow_, mode == kHostModeCustomRelay);
    hostForm_->setRowVisible(directAdvertiseEdit_, mode == kHostModeDirectIp);
}

void MultiplayerDialog::updateJoinServerFields() {
    if (!joinForm_) return;
    const bool isCustom = joinServerCombo_->currentData().toInt() == 1;
    joinForm_->setRowVisible(joinCustomServerRow_, isCustom);
}

void MultiplayerDialog::refreshUi() {
    const bool isHost = model_.hosting();
    const bool builtInRelay = model_.hostingWithBuiltInRelay();
    hostToggleBtn_->setText(isHost ? tr("Close Room") : tr("Create Room"));
    hostViewFieldBtn_->setEnabled(isHost);
    hostStatusLabel_->setText(model_.hostStatusText());
    hostRobotStatusLabel_->setText(isHost ? tr("Local robot: %1").arg(model_.localRobotStatusText()) : QString());
    inviteOutEdit_->setText(model_.shareCode());
    shareCodeTitle_->setText(builtInRelay || !isHost ? tr("Room Code") : tr("Invite Link"));
    shareCodeHint_->setText(builtInRelay || !isHost
                                ? tr("Share this room code with players and spectators.")
                                : tr("Share this invite link for your custom server or LAN match."));
    if (copyInviteBtn_->text() != tr("Copied!")) {
        copyInviteBtn_->setText(builtInRelay || !isHost ? tr("Copy Code") : tr("Copy Invite"));
    }
    copyInviteBtn_->setEnabled(isHost && !inviteOutEdit_->text().isEmpty());
    startMatchBtn_->setEnabled(isHost && model_.allPlayersReady() &&
                               model_.matchPhase() == core::match::MatchPhase::Lobby);
    abortMatchBtn_->setEnabled(isHost && model_.matchPhase() != core::match::MatchPhase::Lobby &&
                               model_.matchPhase() != core::match::MatchPhase::Ended);
    lobbyBtn_->setEnabled(isHost && model_.matchPhase() == core::match::MatchPhase::Ended);

    const bool isClient = model_.joinedAsClient();
    joinToggleBtn_->setText(isClient ? tr("Leave Match") : tr("Join Match"));
    joinViewFieldBtn_->setEnabled(isClient);
    clientReadyBtn_->setEnabled(isClient);
    if (clientReadyBtn_->isChecked() != model_.clientReady()) {
        const QSignalBlocker block(clientReadyBtn_);
        clientReadyBtn_->setChecked(model_.clientReady());
    }
    clientStatusLabel_->setText(model_.clientStatusText());
    joinRobotStatusLabel_->setText(isClient ? tr("Local robot: %1").arg(model_.localRobotStatusText()) : QString());

    auto fillRoster = [](QListWidget* list, const std::vector<MultiplayerRosterRow>& entries) {
        QStringList nextLabels;
        std::vector<unsigned> nextIds;
        nextLabels.reserve(static_cast<qsizetype>(entries.size()));
        nextIds.reserve(entries.size());
        for (const auto& m : entries) {
            const QString station =
                m.role == sdk::net::ClientRole::Spectator
                    ? tr("Spec")
                    : QStringLiteral("%1%2")
                          .arg(sdk::proto::allianceOf(m.station) == sdk::Alliance::Red ? QStringLiteral("R")
                                                                                       : QStringLiteral("B"))
                          .arg(sdk::proto::stationNumberOf(m.station));
            const QString state = !m.connected ? tr("Offline") : (m.ready ? tr("Ready") : tr("Not Ready"));
            nextLabels.push_back(QStringLiteral("[%1] %2 — %3 (%4 ms)")
                                     .arg(station, m.displayName, state)
                                     .arg(m.rttMs, 0, 'f', 0));
            nextIds.push_back(static_cast<unsigned>(m.peerId));
        }
        bool same = list->count() == nextLabels.size();
        for (int i = 0; same && i < list->count(); ++i) {
            same = list->item(i)->text() == nextLabels[i] &&
                   list->item(i)->data(Qt::UserRole).toUInt() == nextIds[static_cast<std::size_t>(i)];
        }
        if (same) return;

        const auto selectedId = list->currentItem() ? list->currentItem()->data(Qt::UserRole).toUInt() : 0u;
        list->clear();
        for (int i = 0; i < nextLabels.size(); ++i) {
            auto* item = new QListWidgetItem(nextLabels[i]);
            item->setData(Qt::UserRole, nextIds[static_cast<std::size_t>(i)]);
            list->addItem(item);
            if (selectedId != 0 && nextIds[static_cast<std::size_t>(i)] == selectedId) list->setCurrentItem(item);
        }
    };
    const auto entries = model_.roster();
    fillRoster(hostRosterList_, isHost ? entries : std::vector<MultiplayerRosterRow>{});
    fillRoster(clientRosterList_, isClient ? entries : std::vector<MultiplayerRosterRow>{});
}

}  // namespace wpiemu::app
