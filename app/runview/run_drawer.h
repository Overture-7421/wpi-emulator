#pragma once

#include <QWidget>

#include "ui_density.h"

class QTabWidget;
class QToolButton;

namespace wpiemu::app::runview {

enum class DrawerTab { Console = 0, Stats = 1, Setup = 2, Match = 3 };

// Collapsible bottom drawer hosted below the 3D viewport and above the Driver Station bar.
// Holds Console, Stats, Setup, and (during multiplayer) Match tabs.
class RunDrawer final : public QWidget {
    Q_OBJECT
public:
    RunDrawer(QWidget* consoleTab, QWidget* statsTab, QWidget* setupTab, QWidget* matchTab, QWidget* parent = nullptr);

    void setCurrentTab(DrawerTab tab);
    DrawerTab currentTab() const;
    void setSetupEnabled(bool enabled);
    void setMatchTabVisible(bool visible);
    bool matchTabVisible() const;
    void applyDensity(const DensityMetrics& metrics);
    QTabWidget* tabWidget() const { return tabs_; }

signals:
    void closeRequested();
    void currentTabChanged(DrawerTab tab);

private:
    QTabWidget* tabs_ = nullptr;
    QToolButton* closeButton_ = nullptr;
    int matchTabIndex_ = -1;
};

}  // namespace wpiemu::app::runview
