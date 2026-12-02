#include "shell/multiplayer_panel.h"

#include <QApplication>
#include <QClipboard>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QMessageBox>
#include <QTabWidget>
#include <QVBoxLayout>

#include "ui/relay_presets.h"
#include "ui/widget_support.h"

namespace wpiemu::app {

MultiplayerDialog::MultiplayerDialog(AppServices& services, QWidget* parent)
    : QDialog(parent), services_(services), model_(services, this) {
    setWindowTitle(tr("Multiplayer Match (3v3 Experimental)"));
    resize(640, 520);

    auto* root = new QVBoxLayout(this);
    auto* tabs = new QTabWidget(this);

    auto* hostTab = new QWidget(tabs);
    buildHostTab(hostTab);
    tabs->addTab(hostTab, tr("Host 3v3 Match"));

    auto* joinTab = new QWidget(tabs);
    buildJoinTab(joinTab);
    tabs->addTab(joinTab, tr("Join as Emulator"));

    root->addWidget(tabs);

    connect(&model_, &MultiplayerPanelModel::changed, this, &MultiplayerDialog::refreshUi);
    refreshUi();
}

MultiplayerDialog::~MultiplayerDialog() = default;

sdk::RobotConfig MultiplayerDialog::activeRobotConfig() const {
    const auto scene = services_.runtime().scene();
    if (scene.config) return *scene.config;
    sdk::RobotConfig fallback;
    fallback.name = "Host Robot";
    fallback.chassis.massKg = 52.f;
    fallback.chassis.sizeM = {0.75f, 0.75f, 0.22f};
    fallback.chassis.comHeightM = 0.18f;
    return fallback;
}

void MultiplayerDialog::buildHostTab(QWidget* tab) {
    auto* root = new QVBoxLayout(tab);
    auto* form = new QFormLayout();

    hostNameEdit_ = new QLineEdit(tr("Host"), tab);
    form->addRow(tr("Display name:"), hostNameEdit_);

    modeCombo_ = ui::quietWheel(new QComboBox(tab));
    modeCombo_->addItem(tr("Azure UDP Relay (Internet)"), true);
    modeCombo_->addItem(tr("Direct IP (LAN / Localhost)"), false);
    form->addRow(tr("Connection:"), modeCombo_);

    relayHostEdit_ = new QLineEdit(model_.configuredRelayHost(), tab);
    form->addRow(tr("Relay host:"), relayHostEdit_);

    gameCombo_ = ui::quietWheel(new QComboBox(tab));
    gameCombo_->addItem(tr("Plain default FRC field (no game)"), QString());
    for (const sdk::IGameModule* mod : services_.plugins().list()) {
        const sdk::GameMetadata meta = mod->metadata();
        gameCombo_->addItem(QString::fromStdString(meta.displayName), QString::fromStdString(meta.id));
    }
    if (gameCombo_->count() > 1) gameCombo_->setCurrentIndex(1);
    form->addRow(tr("Game:"), gameCombo_);

    spectatorsCheck_ = new QCheckBox(tr("Allow watch-only spectators (max 6)"), tab);
    spectatorsCheck_->setChecked(true);
    form->addRow(spectatorsCheck_);
    root->addLayout(form);

    auto* startRow = new QHBoxLayout();
    hostToggleBtn_ = new QPushButton(tr("Start Hosting"), tab);
    hostStatusLabel_ = ui::mutedLabel(tr("Not hosting"), tab);
    startRow->addWidget(hostToggleBtn_);
    startRow->addWidget(hostStatusLabel_, 1);
    root->addLayout(startRow);

    auto* inviteRow = new QHBoxLayout();
    inviteOutEdit_ = new QLineEdit(tab);
    inviteOutEdit_->setReadOnly(true);
    inviteOutEdit_->setPlaceholderText(tr("Invite link appears here when hosting"));
    copyInviteBtn_ = new QPushButton(tr("Copy Invite"), tab);
    copyInviteBtn_->setEnabled(false);
    inviteRow->addWidget(inviteOutEdit_, 1);
    inviteRow->addWidget(copyInviteBtn_);
    root->addLayout(inviteRow);

    hostRosterList_ = new QListWidget(tab);
    root->addWidget(hostRosterList_, 1);

    auto* adminRow = new QHBoxLayout();
    stationAssignCombo_ = ui::quietWheel(new QComboBox(tab));
    stationAssignCombo_->addItem(tr("Red 1"), static_cast<int>(sdk::proto::AllianceStation::Red1));
    stationAssignCombo_->addItem(tr("Red 2"), static_cast<int>(sdk::proto::AllianceStation::Red2));
    stationAssignCombo_->addItem(tr("Red 3"), static_cast<int>(sdk::proto::AllianceStation::Red3));
    stationAssignCombo_->addItem(tr("Blue 1"), static_cast<int>(sdk::proto::AllianceStation::Blue1));
    stationAssignCombo_->addItem(tr("Blue 2"), static_cast<int>(sdk::proto::AllianceStation::Blue2));
    stationAssignCombo_->addItem(tr("Blue 3"), static_cast<int>(sdk::proto::AllianceStation::Blue3));
    assignStationBtn_ = new QPushButton(tr("Assign Station"), tab);
    kickBtn_ = new QPushButton(tr("Kick"), tab);
    adminRow->addWidget(stationAssignCombo_);
    adminRow->addWidget(assignStationBtn_);
    adminRow->addWidget(kickBtn_);
    adminRow->addStretch();
    root->addLayout(adminRow);

    auto* matchRow = new QHBoxLayout();
    startMatchBtn_ = new QPushButton(tr("Start Match"), tab);
    abortMatchBtn_ = new QPushButton(tr("E-Stop Match"), tab);
    lobbyBtn_ = new QPushButton(tr("Return to Lobby"), tab);
    matchRow->addWidget(startMatchBtn_);
    matchRow->addWidget(abortMatchBtn_);
    matchRow->addWidget(lobbyBtn_);
    matchRow->addStretch();
    root->addLayout(matchRow);

    connect(modeCombo_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this](int) {
        relayHostEdit_->setEnabled(modeCombo_->currentData().toBool());
    });
    connect(spectatorsCheck_, &QCheckBox::toggled, &model_, &MultiplayerPanelModel::setSpectatorsEnabled);
    connect(hostToggleBtn_, &QPushButton::clicked, this, [this]() {
        if (model_.hosting()) {
            model_.stopHosting();
            return;
        }
        const bool useRelay = modeCombo_->currentData().toBool();
        const auto st = model_.startHosting(hostNameEdit_->text(), useRelay, relayHostEdit_->text(),
                                            ui::kDefaultRelayPort, spectatorsCheck_->isChecked(),
                                            gameCombo_->currentData().toString(), activeRobotConfig());
        if (!st) QMessageBox::warning(this, tr("Host Match"), QString::fromStdString(st.error().message));
    });
    connect(copyInviteBtn_, &QPushButton::clicked, this, [this]() {
        if (QClipboard* cb = QApplication::clipboard()) cb->setText(inviteOutEdit_->text());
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
    connect(startMatchBtn_, &QPushButton::clicked, &model_, &MultiplayerPanelModel::startMatch);
    connect(abortMatchBtn_, &QPushButton::clicked, &model_, &MultiplayerPanelModel::abortMatch);
    connect(lobbyBtn_, &QPushButton::clicked, &model_, &MultiplayerPanelModel::returnToLobby);
}

void MultiplayerDialog::buildJoinTab(QWidget* tab) {
    auto* root = new QVBoxLayout(tab);
    auto* form = new QFormLayout();

    joinNameEdit_ = new QLineEdit(tr("Team Robot"), tab);
    form->addRow(tr("Display name:"), joinNameEdit_);

    joinInviteEdit_ = new QLineEdit(tab);
    joinInviteEdit_->setPlaceholderText(QStringLiteral("wpiemu://relay/... or wpiemu://direct/host:port/secret"));
    form->addRow(tr("Invite link:"), joinInviteEdit_);

    joinAllianceCombo_ = ui::quietWheel(new QComboBox(tab));
    joinAllianceCombo_->addItem(tr("Blue Alliance"), static_cast<int>(sdk::Alliance::Blue));
    joinAllianceCombo_->addItem(tr("Red Alliance"), static_cast<int>(sdk::Alliance::Red));
    form->addRow(tr("Preferred alliance:"), joinAllianceCombo_);
    root->addLayout(form);

    auto* row = new QHBoxLayout();
    joinToggleBtn_ = new QPushButton(tr("Join Match"), tab);
    clientReadyBtn_ = new QPushButton(tr("Ready"), tab);
    clientReadyBtn_->setCheckable(true);
    clientReadyBtn_->setEnabled(false);
    clientStatusLabel_ = ui::mutedLabel(tr("Not connected"), tab);
    row->addWidget(joinToggleBtn_);
    row->addWidget(clientReadyBtn_);
    row->addWidget(clientStatusLabel_, 1);
    root->addLayout(row);

    clientRosterList_ = new QListWidget(tab);
    root->addWidget(clientRosterList_, 1);

    connect(joinToggleBtn_, &QPushButton::clicked, this, [this]() {
        if (model_.joinedAsClient()) {
            model_.leaveMatch();
            clientReadyBtn_->setChecked(false);
            return;
        }
        const auto alliance = static_cast<sdk::Alliance>(joinAllianceCombo_->currentData().toInt());
        const auto st = model_.joinAsEmulator(joinInviteEdit_->text(), joinNameEdit_->text(), alliance,
                                              activeRobotConfig());
        if (!st) QMessageBox::warning(this, tr("Join Match"), QString::fromStdString(st.error().message));
    });
    connect(clientReadyBtn_, &QPushButton::toggled, &model_, &MultiplayerPanelModel::setClientReady);
}

void MultiplayerDialog::refreshUi() {
    const bool isHost = model_.hosting();
    hostToggleBtn_->setText(isHost ? tr("Stop Hosting") : tr("Start Hosting"));
    hostStatusLabel_->setText(model_.hostStatusText());
    inviteOutEdit_->setText(model_.inviteLink());
    copyInviteBtn_->setEnabled(isHost && !inviteOutEdit_->text().isEmpty());
    startMatchBtn_->setEnabled(isHost && model_.allPlayersReady() &&
                               model_.matchPhase() == core::match::MatchPhase::Lobby);
    abortMatchBtn_->setEnabled(isHost && model_.matchPhase() != core::match::MatchPhase::Lobby &&
                               model_.matchPhase() != core::match::MatchPhase::Ended);
    lobbyBtn_->setEnabled(isHost && model_.matchPhase() == core::match::MatchPhase::Ended);

    const bool isClient = model_.joinedAsClient();
    joinToggleBtn_->setText(isClient ? tr("Leave Match") : tr("Join Match"));
    clientReadyBtn_->setEnabled(isClient);
    clientStatusLabel_->setText(model_.clientStatusText());

    auto fillRoster = [](QListWidget* list, const std::vector<MultiplayerRosterRow>& entries) {
        const auto selectedId = list->currentItem() ? list->currentItem()->data(Qt::UserRole).toUInt() : 0u;
        list->clear();
        for (const auto& m : entries) {
            const QString station =
                m.role == sdk::net::ClientRole::Spectator
                    ? tr("Spec")
                    : QStringLiteral("%1%2")
                          .arg(sdk::proto::allianceOf(m.station) == sdk::Alliance::Red ? QStringLiteral("R")
                                                                                       : QStringLiteral("B"))
                          .arg(sdk::proto::stationNumberOf(m.station));
            const QString state = !m.connected ? tr("Offline") : (m.ready ? tr("Ready") : tr("Not Ready"));
            auto* item = new QListWidgetItem(
                QStringLiteral("[%1] %2 — %3 (%4 ms)")
                    .arg(station, m.displayName, state)
                    .arg(m.rttMs, 0, 'f', 0));
            item->setData(Qt::UserRole, static_cast<unsigned>(m.peerId));
            list->addItem(item);
            if (selectedId != 0 && m.peerId == selectedId) list->setCurrentItem(item);
        }
    };
    const auto entries = model_.roster();
    fillRoster(hostRosterList_, isHost ? entries : std::vector<MultiplayerRosterRow>{});
    fillRoster(clientRosterList_, isClient ? entries : std::vector<MultiplayerRosterRow>{});
}

}  // namespace wpiemu::app
