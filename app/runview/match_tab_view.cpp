#include "match_tab_view.h"

#include <QFontDatabase>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QPushButton>
#include <QVBoxLayout>

#include "ui/widget_support.h"

namespace wpiemu::app::runview {

MatchTabView::MatchTabView(QWidget* parent) : QWidget(parent) {
    setObjectName(QStringLiteral("runview.matchTab"));

    auto* topRow = new QHBoxLayout;
    topRow->setContentsMargins(0, 0, 0, 0);
    topRow->setSpacing(6);

    summaryLabel_ = ui::mutedLabel(QString(), this);
    codeEdit_ = new QLineEdit(this);
    codeEdit_->setObjectName(QStringLiteral("runview.matchCodeEdit"));
    codeEdit_->setReadOnly(true);
    codeEdit_->setMaximumWidth(240);
    QFont mono = QFontDatabase::systemFont(QFontDatabase::FixedFont);
    mono.setBold(true);
    codeEdit_->setFont(mono);
    codeEdit_->hide();

    copyButton_ = new QPushButton(tr("Copy Code"), this);
    copyButton_->setObjectName(QStringLiteral("runview.matchCopyButton"));
    copyButton_->hide();

    lobbyButton_ = new QPushButton(tr("Lobby & Roster…"), this);
    lobbyButton_->setObjectName(QStringLiteral("runview.matchLobbyButton"));

    rejoinButton_ = new QPushButton(tr("Rejoin"), this);
    rejoinButton_->setObjectName(QStringLiteral("runview.matchRejoinButton"));
    rejoinButton_->hide();

    leaveButton_ = new QPushButton(tr("Leave Match"), this);
    leaveButton_->setObjectName(QStringLiteral("runview.matchLeaveButton"));

    topRow->addWidget(summaryLabel_, 1);
    topRow->addWidget(codeEdit_);
    topRow->addWidget(copyButton_);
    topRow->addWidget(lobbyButton_);
    topRow->addWidget(rejoinButton_);
    topRow->addWidget(leaveButton_);

    rosterList_ = new QListWidget(this);
    rosterList_->setObjectName(QStringLiteral("runview.matchRoster"));

    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(8, 6, 8, 6);
    root->setSpacing(6);
    root->addLayout(topRow);
    root->addWidget(rosterList_, 1);

    connect(copyButton_, &QPushButton::clicked, this, &MatchTabView::copyRequested);
    connect(lobbyButton_, &QPushButton::clicked, this, &MatchTabView::lobbyRequested);
    connect(rejoinButton_, &QPushButton::clicked, this, &MatchTabView::rejoinRequested);
    connect(leaveButton_, &QPushButton::clicked, this, &MatchTabView::leaveRequested);
}

void MatchTabView::setState(const MatchPanelState& state) {
    QStringList parts;
    if (!state.roleText.isEmpty()) parts << state.roleText;
    if (!state.scoreText.isEmpty()) parts << state.scoreText;
    if (!state.statusText.isEmpty()) parts << state.statusText;
    summaryLabel_->setText(parts.join(QStringLiteral(" • ")));

    const bool showCode = state.isHost && !state.shareCode.isEmpty();
    codeEdit_->setVisible(showCode);
    copyButton_->setVisible(showCode);
    if (showCode && codeEdit_->text() != state.shareCode) codeEdit_->setText(state.shareCode);
    if (!state.copyLabel.isEmpty()) copyButton_->setText(state.copyLabel);

    lobbyButton_->setVisible(state.showLobbyButton);
    rejoinButton_->setVisible(state.canRejoin);
    leaveButton_->setText(state.leaveLabel.isEmpty() ? tr("Leave Match") : state.leaveLabel);

    QStringList lines;
    lines.reserve(static_cast<qsizetype>(state.roster.size()));
    for (const MatchRosterRow& r : state.roster) {
        QString line = QStringLiteral("[%1] %2").arg(r.station, r.name);
        if (!r.role.isEmpty()) line += QStringLiteral(" (%1)").arg(r.role);
        if (!r.connected) line += QStringLiteral(" • ") + tr("disconnected");
        else if (r.ready) line += QStringLiteral(" • ") + tr("ready");
        if (r.rttMs > 0.5) line += QStringLiteral(" • %1 ms").arg(r.rttMs, 0, 'f', 0);
        lines.push_back(std::move(line));
    }
    bool same = rosterList_->count() == lines.size();
    for (int i = 0; same && i < lines.size(); ++i) {
        if (rosterList_->item(i)->text() != lines[i]) same = false;
    }
    if (!same) {
        rosterList_->clear();
        rosterList_->addItems(lines);
    }
}

}  // namespace wpiemu::app::runview
