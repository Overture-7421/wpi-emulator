#include "run_drawer.h"

#include <QTabBar>
#include <QTabWidget>
#include <QToolButton>
#include <QVBoxLayout>

namespace wpiemu::app::runview {

RunDrawer::RunDrawer(QWidget* consoleTab, QWidget* statsTab, QWidget* setupTab, QWidget* matchTab, QWidget* parent)
    : QWidget(parent) {
    setObjectName(QStringLiteral("runview.drawer"));

    tabs_ = new QTabWidget(this);
    tabs_->setObjectName(QStringLiteral("runview.drawerTabs"));
    tabs_->setDocumentMode(true);
    tabs_->addTab(consoleTab, tr("Console"));
    tabs_->addTab(statsTab, tr("Stats"));
    tabs_->addTab(setupTab, tr("Setup"));
    matchTabIndex_ = tabs_->addTab(matchTab, tr("Match"));
    tabs_->setTabVisible(matchTabIndex_, false);

    closeButton_ = new QToolButton(tabs_);
    closeButton_->setObjectName(QStringLiteral("runview.drawerCloseButton"));
    closeButton_->setText(QStringLiteral("×"));
    closeButton_->setAutoRaise(true);
    closeButton_->setCursor(Qt::PointingHandCursor);
    closeButton_->setToolTip(tr("Close drawer"));
    closeButton_->setAccessibleName(tr("Close drawer"));
    tabs_->setCornerWidget(closeButton_, Qt::TopRightCorner);

    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(0, 0, 0, 0);
    root->setSpacing(0);
    root->addWidget(tabs_, 1);

    connect(closeButton_, &QToolButton::clicked, this, &RunDrawer::closeRequested);
    connect(tabs_, &QTabWidget::currentChanged, this, [this](int index) {
        emit currentTabChanged(static_cast<DrawerTab>(index));
    });
}

void RunDrawer::setCurrentTab(DrawerTab tab) {
    const int idx = static_cast<int>(tab);
    if (idx < 0 || idx >= tabs_->count()) return;
    if (idx == matchTabIndex_ && !tabs_->isTabVisible(matchTabIndex_)) return;
    tabs_->setCurrentIndex(idx);
}

DrawerTab RunDrawer::currentTab() const {
    const int idx = tabs_->currentIndex();
    if (idx < 0 || idx >= tabs_->count()) return DrawerTab::Console;
    return static_cast<DrawerTab>(idx);
}

void RunDrawer::setSetupEnabled(bool enabled) {
    tabs_->setTabEnabled(static_cast<int>(DrawerTab::Setup), enabled);
}

void RunDrawer::setMatchTabVisible(bool visible) {
    if (matchTabIndex_ < 0) return;
    const bool wasMatch = (tabs_->currentIndex() == matchTabIndex_);
    tabs_->setTabVisible(matchTabIndex_, visible);
    if (!visible && wasMatch) tabs_->setCurrentIndex(static_cast<int>(DrawerTab::Console));
}

bool RunDrawer::matchTabVisible() const {
    return matchTabIndex_ >= 0 && tabs_->isTabVisible(matchTabIndex_);
}

void RunDrawer::applyDensity(const DensityMetrics& metrics) {
    setMinimumHeight(metrics.drawerMinHeight);
}

}  // namespace wpiemu::app::runview
