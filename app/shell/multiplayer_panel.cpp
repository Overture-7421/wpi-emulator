#include "shell/multiplayer_panel.h"

#include <QApplication>
#include <QClipboard>
#include <QFontDatabase>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QMessageBox>
#include <QSignalBlocker>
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

// ---- MultiplayerDialog (compact pre-match Host / Join setup) --------------------------------

MultiplayerDialog::MultiplayerDialog(AppServices& services, QWidget* parent)
    : QDialog(parent, Qt::Window), services_(services), model_(services.multiplayer()) {
    setWindowTitle(tr("Remote Match"));
    resize(480, 340);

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

    connect(&services_.session(), &ProjectSession::projectChanged, this, &MultiplayerDialog::refreshProjectControls);
    connect(&services_.session(), &ProjectSession::configChanged, this, &MultiplayerDialog::refreshProjectControls);
    connect(&services_.settings(), &AppSettings::changed, this, [this](const AppSettingsData&) {
        if (modeCombo_ && modeCombo_->count() > 0) {
            modeCombo_->setItemText(0, tr("Online Relay (%1)").arg(model_.configuredRelayLabel()));
        }
        if (joinServerCombo_ && joinServerCombo_->count() > 0) {
            joinServerCombo_->setItemText(0, tr("Online Relay (%1)").arg(model_.configuredRelayLabel()));
        }
    });
    updateHostConnectionFields();
    updateJoinServerFields();
    refreshProjectControls();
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

    modeCombo_ = ui::quietWheel(new QComboBox(setupGroup));
    modeCombo_->addItem(tr("Online Relay (%1)").arg(model_.configuredRelayLabel()), kHostModeOnlineRelay);
    modeCombo_->addItem(tr("Direct IP (LAN / VPN)"), kHostModeDirectIp);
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

    directAdvertiseRow_ = new QWidget(setupGroup);
    auto* directLayout = new QHBoxLayout(directAdvertiseRow_);
    directLayout->setContentsMargins(0, 0, 0, 0);
    directAdvertiseEdit_ = new QLineEdit(QStringLiteral("127.0.0.1"), directAdvertiseRow_);
    directAdvertiseEdit_->setPlaceholderText(tr("LAN / VPN IP or 127.0.0.1"));
    directPortSpin_ = new QSpinBox(directAdvertiseRow_);
    directPortSpin_->setRange(1, 65535);
    directPortSpin_->setValue(ui::kDefaultRelayPort);
    directPortSpin_->setPrefix(QStringLiteral(":"));
    directLayout->addWidget(directAdvertiseEdit_, 1);
    directLayout->addWidget(directPortSpin_);
    hostForm_->addRow(tr("Advertise IP:"), directAdvertiseRow_);

    hostProjectLabel_ = ui::mutedLabel(QString(), setupGroup);
    hostForm_->addRow(tr("Robot project:"), hostProjectLabel_);

    spectatorsCheck_ = new QCheckBox(tr("Allow watch-only spectators (max 6)"), setupGroup);
    spectatorsCheck_->setChecked(true);
    hostForm_->addRow(QString(), spectatorsCheck_);
    root->addWidget(setupGroup);
    root->addStretch(1);

    auto* btnRow = new QHBoxLayout();
    btnRow->addStretch();
    hostCreateBtn_ = new QPushButton(tr("Create Room"), tab);
    hostCreateBtn_->setMinimumHeight(34);
    hostCreateBtn_->setMinimumWidth(140);
    btnRow->addWidget(hostCreateBtn_);
    root->addLayout(btnRow);

    connect(modeCombo_, qOverload<int>(&QComboBox::currentIndexChanged), this,
            [this](int) { updateHostConnectionFields(); });
    connect(hostCreateBtn_, &QPushButton::clicked, this, [this]() {
        const int mode = modeCombo_->currentData().toInt();
        const bool useRelay = (mode != kHostModeDirectIp);
        const bool isCustom = (mode == kHostModeCustomRelay);
        const QString relayHost = isCustom ? relayHostEdit_->text().trimmed() : model_.configuredRelayHost();
        if (isCustom && relayHost.isEmpty()) {
            QMessageBox::warning(this, tr("Host Match"), tr("Enter a custom relay server address."));
            return;
        }
        const std::uint16_t port =
            mode == kHostModeDirectIp
                ? static_cast<std::uint16_t>(directPortSpin_->value())
                : (isCustom ? static_cast<std::uint16_t>(relayPortSpin_->value()) : ui::kDefaultRelayPort);
        const QString advertise = (mode == kHostModeDirectIp) ? directAdvertiseEdit_->text().trimmed() : QString();

        const auto st = model_.startHosting(hostNameEdit_->text(), useRelay, relayHost, port,
                                            spectatorsCheck_->isChecked(), gameCombo_->currentData().toString(),
                                            model_.activeRobotConfig(), advertise, isCustom);
        if (!st) {
            QMessageBox::warning(this, tr("Host Match"), QString::fromStdString(st.error().message));
        } else {
            hide();
        }
    });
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
    joinInviteEdit_->setToolTip(
        tr("Paste a room code from the host, or a full invite link for direct LAN / custom servers."));
    joinForm_->addRow(tr("Room code:"), joinInviteEdit_);

    joinNameEdit_ = new QLineEdit(tr("Team Robot"), connGroup);
    joinNameEdit_->setMaxLength(40);
    joinForm_->addRow(tr("Display name:"), joinNameEdit_);

    joinServerCombo_ = ui::quietWheel(new QComboBox(connGroup));
    joinServerCombo_->addItem(tr("Online Relay (%1)").arg(model_.configuredRelayLabel()), kHostModeOnlineRelay);
    joinServerCombo_->addItem(tr("Direct IP (LAN / VPN)"), kHostModeDirectIp);
    joinServerCombo_->addItem(tr("Custom Relay Server"), kHostModeCustomRelay);
    joinForm_->addRow(tr("Connection:"), joinServerCombo_);

    joinDirectRow_ = new QWidget(connGroup);
    auto* jDirectLayout = new QHBoxLayout(joinDirectRow_);
    jDirectLayout->setContentsMargins(0, 0, 0, 0);
    joinDirectHostEdit_ = new QLineEdit(joinDirectRow_);
    joinDirectHostEdit_->setPlaceholderText(tr("Host LAN / VPN IP (e.g. 192.168.1.10)"));
    joinDirectPortSpin_ = new QSpinBox(joinDirectRow_);
    joinDirectPortSpin_->setRange(1, 65535);
    joinDirectPortSpin_->setValue(ui::kDefaultRelayPort);
    joinDirectPortSpin_->setPrefix(QStringLiteral(":"));
    jDirectLayout->addWidget(joinDirectHostEdit_, 1);
    jDirectLayout->addWidget(joinDirectPortSpin_);
    joinForm_->addRow(tr("Host IP:"), joinDirectRow_);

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
    root->addStretch(1);

    auto* btnRow = new QHBoxLayout();
    btnRow->addStretch();
    joinBtn_ = new QPushButton(tr("Join Match"), tab);
    joinBtn_->setMinimumHeight(34);
    joinBtn_->setMinimumWidth(140);
    btnRow->addWidget(joinBtn_);
    root->addLayout(btnRow);

    connect(joinServerCombo_, qOverload<int>(&QComboBox::currentIndexChanged), this,
            [this](int) { updateJoinServerFields(); });
    connect(joinBtn_, &QPushButton::clicked, this, [this]() {
        const int mode = joinServerCombo_->currentData().toInt();
        const bool isDirect = (mode == kHostModeDirectIp);
        const bool isCustom = (mode == kHostModeCustomRelay);
        const QString hostOverride =
            isDirect ? joinDirectHostEdit_->text().trimmed()
                     : (isCustom ? joinCustomHostEdit_->text().trimmed() : QString());
        if (isCustom && hostOverride.isEmpty()) {
            QMessageBox::warning(this, tr("Join Match"), tr("Enter a custom relay server address."));
            return;
        }
        const std::uint16_t port =
            isDirect ? static_cast<std::uint16_t>(joinDirectPortSpin_->value())
                     : (isCustom ? static_cast<std::uint16_t>(joinCustomPortSpin_->value()) : ui::kDefaultRelayPort);
        const auto st = model_.joinAsEmulator(joinInviteEdit_->text(), joinNameEdit_->text(), sdk::Alliance::Blue,
                                              model_.activeRobotConfig(), hostOverride, port, std::nullopt, QString(),
                                              isDirect);
        if (!st) {
            QMessageBox::warning(this, tr("Join Match"), QString::fromStdString(st.error().message));
        } else {
            hide();
        }
    });
}

void MultiplayerDialog::refreshProjectControls() {
    const bool hasProj = model_.hasOpenProject();
    const QString label = hasProj ? model_.openProjectName()
                                  : tr("None open (open a WPILib project to run robot code)");
    for (QLabel* lbl : {hostProjectLabel_, joinProjectLabel_}) {
        if (lbl) lbl->setText(label);
    }
}

void MultiplayerDialog::updateHostConnectionFields() {
    if (!hostForm_) return;
    const int mode = modeCombo_->currentData().toInt();
    hostForm_->setRowVisible(customRelayRow_, mode == kHostModeCustomRelay);
    hostForm_->setRowVisible(directAdvertiseRow_, mode == kHostModeDirectIp);
}

void MultiplayerDialog::updateJoinServerFields() {
    if (!joinForm_) return;
    const int mode = joinServerCombo_->currentData().toInt();
    joinForm_->setRowVisible(joinDirectRow_, mode == kHostModeDirectIp);
    joinForm_->setRowVisible(joinCustomServerRow_, mode == kHostModeCustomRelay);
}

// ---- MatchLobbyDialog (in-match Room Code, Roster & Host Admin window) ----------------------

MatchLobbyDialog::MatchLobbyDialog(MultiplayerPanelModel& model, QWidget* parent)
    : QDialog(parent, Qt::Window), model_(model) {
    setWindowTitle(tr("Match Lobby & Roster"));
    resize(540, 480);

    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(14, 14, 14, 14);
    root->setSpacing(10);

    codeGroup_ = new QGroupBox(this);
    auto* codeLayout = new QVBoxLayout(codeGroup_);
    codeLayout->setSpacing(6);
    shareCodeTitle_ = new QLabel(tr("Room Code"), codeGroup_);
    QFont titleFont = shareCodeTitle_->font();
    titleFont.setBold(true);
    shareCodeTitle_->setFont(titleFont);
    codeLayout->addWidget(shareCodeTitle_);

    auto* inviteRow = new QHBoxLayout();
    inviteOutEdit_ = new QLineEdit(codeGroup_);
    inviteOutEdit_->setReadOnly(true);
    inviteOutEdit_->setFont(codeFont(11));
    copyInviteBtn_ = new QPushButton(tr("Copy Code"), codeGroup_);
    inviteRow->addWidget(inviteOutEdit_, 1);
    inviteRow->addWidget(copyInviteBtn_);
    codeLayout->addLayout(inviteRow);

    shareCodeHint_ = ui::mutedLabel(tr("Share this room code with players and spectators."), codeGroup_);
    codeLayout->addWidget(shareCodeHint_);

    spectatorsCheck_ = new QCheckBox(tr("Allow watch-only spectators (max 6)"), codeGroup_);
    spectatorsCheck_->setChecked(true);
    codeLayout->addWidget(spectatorsCheck_);
    root->addWidget(codeGroup_);

    statusLabel_ = ui::mutedLabel(QString(), this);
    robotStatusLabel_ = ui::mutedLabel(QString(), this);
    root->addWidget(statusLabel_);
    root->addWidget(robotStatusLabel_);

    auto* rosterGroup = new QGroupBox(tr("Lobby Roster"), this);
    auto* rosterLayout = new QVBoxLayout(rosterGroup);
    rosterList_ = new QListWidget(rosterGroup);
    rosterLayout->addWidget(rosterList_, 1);

    adminRowWidget_ = new QWidget(rosterGroup);
    auto* adminRow = new QHBoxLayout(adminRowWidget_);
    adminRow->setContentsMargins(0, 0, 0, 0);
    stationAssignCombo_ = ui::quietWheel(new QComboBox(adminRowWidget_));
    stationAssignCombo_->addItem(tr("Red 1"), static_cast<int>(sdk::proto::AllianceStation::Red1));
    stationAssignCombo_->addItem(tr("Red 2"), static_cast<int>(sdk::proto::AllianceStation::Red2));
    stationAssignCombo_->addItem(tr("Red 3"), static_cast<int>(sdk::proto::AllianceStation::Red3));
    stationAssignCombo_->addItem(tr("Blue 1"), static_cast<int>(sdk::proto::AllianceStation::Blue1));
    stationAssignCombo_->addItem(tr("Blue 2"), static_cast<int>(sdk::proto::AllianceStation::Blue2));
    stationAssignCombo_->addItem(tr("Blue 3"), static_cast<int>(sdk::proto::AllianceStation::Blue3));
    assignStationBtn_ = new QPushButton(tr("Assign Station"), adminRowWidget_);
    kickBtn_ = new QPushButton(tr("Kick"), adminRowWidget_);
    adminRow->addWidget(stationAssignCombo_);
    adminRow->addWidget(assignStationBtn_);
    adminRow->addWidget(kickBtn_);
    adminRow->addStretch();
    rosterLayout->addWidget(adminRowWidget_);
    root->addWidget(rosterGroup, 1);

    auto* actionRow = new QHBoxLayout();
    readyBtn_ = new QPushButton(tr("Ready"), this);
    readyBtn_->setCheckable(true);
    lobbyBtn_ = new QPushButton(tr("Return to Lobby"), this);
    leaveBtn_ = new QPushButton(tr("Leave Match"), this);
    actionRow->addWidget(readyBtn_);
    actionRow->addWidget(lobbyBtn_);
    actionRow->addStretch();
    actionRow->addWidget(leaveBtn_);
    root->addLayout(actionRow);

    connect(copyInviteBtn_, &QPushButton::clicked, this, [this]() {
        if (QClipboard* cb = QApplication::clipboard()) cb->setText(inviteOutEdit_->text());
        copyInviteBtn_->setText(tr("Copied!"));
        QTimer::singleShot(1500, this, [this]() {
            copyInviteBtn_->setText(model_.hostingWithBuiltInRelay() ? tr("Copy Code") : tr("Copy Invite"));
        });
    });
    connect(spectatorsCheck_, &QCheckBox::toggled, &model_, &MultiplayerPanelModel::setSpectatorsEnabled);
    connect(assignStationBtn_, &QPushButton::clicked, this, [this]() {
        const auto* item = rosterList_->currentItem();
        if (!item) return;
        const auto peerId = static_cast<sdk::net::PeerId>(item->data(Qt::UserRole).toUInt());
        const auto station = static_cast<sdk::proto::AllianceStation>(stationAssignCombo_->currentData().toInt());
        (void)model_.assignStation(peerId, station);
    });
    connect(kickBtn_, &QPushButton::clicked, this, [this]() {
        const auto* item = rosterList_->currentItem();
        if (!item) return;
        const auto peerId = static_cast<sdk::net::PeerId>(item->data(Qt::UserRole).toUInt());
        (void)model_.kickPeer(peerId);
    });
    connect(readyBtn_, &QPushButton::toggled, &model_, &MultiplayerPanelModel::setClientReady);
    connect(lobbyBtn_, &QPushButton::clicked, &model_, &MultiplayerPanelModel::returnToLobby);
    connect(leaveBtn_, &QPushButton::clicked, this, [this]() {
        model_.stopAll();
        hide();
    });
    connect(&model_, &MultiplayerPanelModel::changed, this, &MatchLobbyDialog::refreshUi);
    connect(&model_, &MultiplayerPanelModel::activeChanged, this, [this](bool active) {
        if (!active) hide();
        else refreshUi();
    });
    refreshUi();
}

MatchLobbyDialog::~MatchLobbyDialog() = default;

void MatchLobbyDialog::refreshUi() {
    const bool isHost = model_.hosting();
    const bool isClient = model_.joinedAsClient();
    const bool builtInRelay = model_.hostingWithBuiltInRelay();

    codeGroup_->setVisible(isHost);
    adminRowWidget_->setVisible(isHost);
    lobbyBtn_->setVisible(isHost);
    readyBtn_->setVisible(isClient);

    if (isHost) {
        inviteOutEdit_->setText(model_.shareCode());
        shareCodeTitle_->setText(builtInRelay ? tr("Room Code") : tr("Invite Link"));
        shareCodeHint_->setText(builtInRelay
                                    ? tr("Share this room code with players and spectators.")
                                    : tr("Share this invite link for your custom server or LAN match."));
        if (copyInviteBtn_->text() != tr("Copied!")) {
            copyInviteBtn_->setText(builtInRelay ? tr("Copy Code") : tr("Copy Invite"));
        }
        copyInviteBtn_->setEnabled(!inviteOutEdit_->text().isEmpty());
        const bool inLobby = model_.matchPhase() == core::match::MatchPhase::Lobby;
        assignStationBtn_->setEnabled(inLobby);
        stationAssignCombo_->setEnabled(inLobby);
        lobbyBtn_->setEnabled(model_.matchPhase() == core::match::MatchPhase::Ended);
        statusLabel_->setText(model_.hostStatusText());
        leaveBtn_->setText(tr("Close Room"));
    } else if (isClient) {
        statusLabel_->setText(model_.clientStatusText());
        readyBtn_->setEnabled(model_.matchPhase() == core::match::MatchPhase::Lobby);
        if (readyBtn_->isChecked() != model_.clientReady()) {
            const QSignalBlocker block(readyBtn_);
            readyBtn_->setChecked(model_.clientReady());
        }
        leaveBtn_->setText(tr("Leave Match"));
    } else {
        statusLabel_->setText(tr("Not in a match"));
        leaveBtn_->setText(tr("Close"));
    }

    robotStatusLabel_->setText(
        model_.active() ? tr("Local robot: %1").arg(model_.localRobotStatusText()) : QString());

    const auto entries = model_.roster();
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
    bool same = rosterList_->count() == nextLabels.size();
    for (int i = 0; same && i < rosterList_->count(); ++i) {
        same = rosterList_->item(i)->text() == nextLabels[i] &&
               rosterList_->item(i)->data(Qt::UserRole).toUInt() == nextIds[static_cast<std::size_t>(i)];
    }
    if (same) return;

    const auto selectedId = rosterList_->currentItem() ? rosterList_->currentItem()->data(Qt::UserRole).toUInt() : 0u;
    rosterList_->clear();
    for (int i = 0; i < nextLabels.size(); ++i) {
        auto* item = new QListWidgetItem(nextLabels[i]);
        item->setData(Qt::UserRole, nextIds[static_cast<std::size_t>(i)]);
        rosterList_->addItem(item);
        if (selectedId != 0 && nextIds[static_cast<std::size_t>(i)] == selectedId) rosterList_->setCurrentItem(item);
    }
}

}  // namespace wpiemu::app
