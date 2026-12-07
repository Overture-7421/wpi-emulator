#pragma once

#include <QString>
#include <QWidget>

#include <vector>

#include "contract/multiplayer_view_state.h"

class QLabel;
class QLineEdit;
class QListWidget;
class QPushButton;

namespace wpiemu::app::runview {

using app::MatchPanelState;
using app::MatchRosterRow;

// Drawer "Match" tab: shows the live roster, room code + Copy (host), status, and match actions.
class MatchTabView final : public QWidget {
    Q_OBJECT
public:
    explicit MatchTabView(QWidget* parent = nullptr);

    void setState(const MatchPanelState& state);
    QListWidget* rosterList() const { return rosterList_; }

signals:
    void copyRequested();
    void lobbyRequested();
    void leaveRequested();
    void rejoinRequested();

private:
    QLabel* summaryLabel_ = nullptr;
    QLineEdit* codeEdit_ = nullptr;
    QPushButton* copyButton_ = nullptr;
    QPushButton* lobbyButton_ = nullptr;
    QPushButton* rejoinButton_ = nullptr;
    QPushButton* leaveButton_ = nullptr;
    QListWidget* rosterList_ = nullptr;
};

}  // namespace wpiemu::app::runview
