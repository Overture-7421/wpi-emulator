#include "shell/main_window.h"

#include <QApplication>
#include <QClipboard>
#include <QCloseEvent>
#include <QDragEnterEvent>
#include <QDir>
#include <QDropEvent>
#include <QFileDialog>
#include <QFileInfo>
#include <QHBoxLayout>
#include <QMenuBar>
#include <QMessageBox>
#include <QMimeData>
#include <QPushButton>
#include <QTimer>
#include <QUrl>

#include "common/ui_helpers.h"
#include "shell/about_dialog.h"
#include "shell/multiplayer_panel.h"
#include "shell/settings_dialog.h"
#include "wizard/project_drop_zone.h"
#include "wizard/wizard_dialog.h"

namespace wpiemu::app {

MainWindow::MainWindow(AppServices& services, ShellController& controller, const UiResources& ui, ShellPages pages, QWidget* parent)
    : QMainWindow(parent),
      services_(services),
      controller_(controller),
      ui_(ui),
      pages_(std::move(pages)),
      stack_(new QStackedWidget),
      welcome_(new WelcomePage(services.recentProjects(), ui)) {
    wizardRunner_ = [](WizardDialog& dialog) { return dialog.exec(); };
    folderPicker_ = [this] {
        return QFileDialog::getExistingDirectory(this, tr("Open WPILib robot project"), services_.recentProjects().lastProject());
    };
    messageRunner_ = [this](const QString& text) { QMessageBox::information(this, tr("WPI Emulator"), text); };
    questionRunner_ = [this](const QString& text) {
        QMessageBox box(QMessageBox::Question, tr("WPI Emulator"), text, QMessageBox::NoButton, this);
        QPushButton* load = box.addButton(tr("Load it from disk"), QMessageBox::AcceptRole);
        box.addButton(tr("Keep my edits"), QMessageBox::RejectRole);
        box.setDefaultButton(load);
        box.exec();
        return box.clickedButton() == load;
    };
    confirmRunner_ = [this](const QString& text) {
        return QMessageBox::question(this, tr("WPI Emulator"), text) == QMessageBox::Yes;
    };

    setObjectName(QStringLiteral("MainWindow"));
    setAcceptDrops(true);
    setWindowIcon(ui_.logo());
    resize(1360, 860);
    setMinimumSize(900, 600);

    stack_->addWidget(welcome_);
    stack_->addWidget(pages_.editor);
    stack_->addWidget(pages_.run);
    modeSwitcher_ = new ModeSwitcher(ui_);
    setCentralWidget(stack_);

    buildActions();
    buildMenus();
    // Centred in the menu bar row (a menu bar only offers left/right corners, so it is positioned by hand).
    modeSwitcher_->setParent(menuBar());
    menuBar()->installEventFilter(this);
    centerModeSwitcher();

    // Top-right menu bar corner: Copy Room Code (while hosting a remote match) + Update button.
    topRightCorner_ = new QWidget(menuBar());
    auto* cornerLayout = new QHBoxLayout(topRightCorner_);
    cornerLayout->setContentsMargins(0, 0, 4, 0);
    cornerLayout->setSpacing(6);
    copyRoomCodeButton_ = new QPushButton(topRightCorner_);
    copyRoomCodeButton_->setObjectName(QStringLiteral("shell.copyRoomCodeButton"));
    copyRoomCodeButton_->setCursor(Qt::PointingHandCursor);
    copyRoomCodeButton_->setStyleSheet(QStringLiteral(
        "QPushButton { padding: 2px 10px; font-weight: 600; border-radius: 5px; }"));
    copyRoomCodeButton_->hide();
    connect(copyRoomCodeButton_, &QPushButton::clicked, this, [this] {
        const QString share = services_.multiplayer().shareCode();
        if (share.isEmpty()) return;
        if (QClipboard* cb = QApplication::clipboard()) cb->setText(share);
        copyCodeFeedbackActive_ = true;
        copyRoomCodeButton_->setText(tr("Copied!"));
        refreshTopRightCorner();
        QTimer::singleShot(1500, this, [this] {
            copyCodeFeedbackActive_ = false;
            refreshTopRightCorner();
        });
    });
    updateButton_ = new UpdateButton(services_.updates(), topRightCorner_);
    cornerLayout->addWidget(copyRoomCodeButton_);
    cornerLayout->addWidget(updateButton_);
    menuBar()->setCornerWidget(topRightCorner_, Qt::TopRightCorner);
    connect(&services_.updates(), &UpdateService::stateChanged, this, &MainWindow::refreshUpdate);
    connect(&services_.updates(), &UpdateService::progressChanged, this, &MainWindow::refreshUpdate);
    connect(&services_.updates(), &UpdateService::checkFinished, this, &MainWindow::reportCheck);
    connect(&services_.updates(), &UpdateService::installRequested, this, &MainWindow::restartForUpdate);
    connect(&services_.updates(), &UpdateService::installFailed, this, [this](const QString& why) {
        showMessage(tr("Could not start the update: %1").arg(why));
    });

    connect(welcome_, &WelcomePage::openRequested, this, &MainWindow::browseForProject);
    if (pages_.onProblemAction) {
        // The run view's failure overlay: 1 = fix it in the setup's toolchain step, 2 = in Settings.
        pages_.onProblemAction(this, [this](int action) {
            if (action == 1) runSetupWizard(services_.session().path(), true);
            else if (action == 2) showSettings();
        });
    }
    connect(welcome_, &WelcomePage::projectChosen, this, &MainWindow::openProjectPath);
    connect(modeSwitcher_, &ModeSwitcher::modeRequested, &controller_, &ShellController::setMode);
    connect(&controller_, &ShellController::modeChanged, this, [this] { refresh(); });
    connect(&controller_, &ShellController::projectChanged, this, [this] { refresh(); });
    connect(&controller_, &ShellController::runtimeChanged, this, [this] { refresh(); });
    connect(&controller_, &ShellController::notice, this, &MainWindow::showMessage);
    connect(&controller_, &ShellController::errorOccurred, this, &MainWindow::showMessage);
    connect(&services_.session(), &ProjectSession::externalChangeIgnored, this, &MainWindow::showMessage);
    connect(&services_.session(), &ProjectSession::externalChangeConflict, this, [this] {
        ProjectSession& session = services_.session();
        const bool load = questionRunner_(
            tr("The robot setup (.wpiemu/robot.json) changed on disk, probably from a git pull, while you have unsaved edits.\n\n"
               "Load it from disk and discard your edits, or keep your edits? Keeping them writes them over the file on the "
               "next save; the version on disk stays in git."));
        if (load) (void)session.reloadFromDisk();
        else session.keepLocalChanges();
    });
    connect(&services_.recentProjects(), &RecentProjects::changed, this, &MainWindow::rebuildRecentMenu);
    connect(&services_.settings(), &AppSettings::changed, this, [this] { refresh(); });
    connect(&services_.multiplayer(), &MultiplayerPanelModel::activeChanged, this, [this](bool active) {
        copyCodeFeedbackActive_ = false;
        refresh();
        if (active) {
            if (multiplayerDialog_) multiplayerDialog_->hide();
            raise();
            activateWindow();
        } else {
            if (matchLobbyDialog_) matchLobbyDialog_->hide();
        }
    });
    connect(&services_.multiplayer(), &MultiplayerPanelModel::changed, this, &MainWindow::refreshTopRightCorner);
    if (pages_.onOpenMultiplayerLobby) {
        pages_.onOpenMultiplayerLobby(this, [this] { showMatchLobbyDialog(); });
    }
    connect(&ui_, &UiResources::themeChanged, this, &MainWindow::refreshIcons);

    if (const QByteArray geometry = services_.store().value(QStringLiteral("window/geometry")).toByteArray(); !geometry.isEmpty())
        restoreGeometry(geometry);

    rebuildRecentMenu();
    refreshIcons();
    refresh();
    refreshUpdate();
}

void MainWindow::centerModeSwitcher() {
    QMenuBar* bar = menuBar();
    modeSwitcher_->adjustSize();
    modeSwitcher_->move((bar->width() - modeSwitcher_->width()) / 2, (bar->height() - modeSwitcher_->height()) / 2);
    modeSwitcher_->show();
    modeSwitcher_->raise();
}

bool MainWindow::eventFilter(QObject* watched, QEvent* event) {
    if (watched == menuBar() && (event->type() == QEvent::Resize || event->type() == QEvent::Show || event->type() == QEvent::LayoutRequest))
        centerModeSwitcher();
    return QMainWindow::eventFilter(watched, event);
}

void MainWindow::buildActions() {
    openAction_ = new QAction(tr("&Open project…"), this);
    openAction_->setShortcut(QKeySequence::Open);
    connect(openAction_, &QAction::triggered, this, &MainWindow::browseForProject);

    setupAction_ = new QAction(tr("Set up &robot…"), this);
    setupAction_->setToolTip(tr("Run the setup wizard again for this project"));
    connect(setupAction_, &QAction::triggered, this, [this] { runSetupWizard(services_.session().path()); });

    saveAction_ = new QAction(tr("&Save"), this);
    saveAction_->setShortcut(QKeySequence::Save);
    connect(saveAction_, &QAction::triggered, this, [this] {
        if (pages_.saveEditor) pages_.saveEditor();
    });

    closeAction_ = new QAction(tr("&Close project"), this);
    closeAction_->setShortcut(QKeySequence::Close);
    connect(closeAction_, &QAction::triggered, &controller_, &ShellController::closeProject);

    settingsAction_ = new QAction(tr("&Settings…"), this);
    settingsAction_->setShortcut(QKeySequence::Preferences);
    settingsAction_->setMenuRole(QAction::PreferencesRole);
    connect(settingsAction_, &QAction::triggered, this, &MainWindow::showSettings);

    quitAction_ = new QAction(tr("&Quit"), this);
    quitAction_->setShortcut(QKeySequence::Quit);
    quitAction_->setMenuRole(QAction::QuitRole);
    connect(quitAction_, &QAction::triggered, this, &QWidget::close);

    editorAction_ = new QAction(tr("&Editor"), this);
    editorAction_->setShortcut(QKeySequence(QStringLiteral("Ctrl+1")));
    editorAction_->setCheckable(true);
    connect(editorAction_, &QAction::triggered, this, [this] { controller_.setMode(AppMode::Editor); });

    runAction_ = new QAction(tr("&Run"), this);
    runAction_->setShortcut(QKeySequence(QStringLiteral("Ctrl+2")));
    runAction_->setCheckable(true);
    connect(runAction_, &QAction::triggered, this, [this] { controller_.setMode(AppMode::Run); });

    aboutAction_ = new QAction(tr("&About WPI Emulator"), this);
    aboutAction_->setMenuRole(QAction::AboutRole);
    connect(aboutAction_, &QAction::triggered, this, &MainWindow::showAbout);
    aboutQtAction_ = new QAction(tr("About &Qt"), this);
    aboutQtAction_->setMenuRole(QAction::AboutQtRole);
    connect(aboutQtAction_, &QAction::triggered, qApp, &QApplication::aboutQt);

    checkUpdatesAction_ = new QAction(tr("Check for &updates…"), this);
    checkUpdatesAction_->setEnabled(!services_.demo());
    connect(checkUpdatesAction_, &QAction::triggered, this, [this] { services_.updates().check(true); });
    updateAction_ = new QAction(this);
    connect(updateAction_, &QAction::triggered, this, [this] { services_.updates().install(); });

    multiplayerAction_ = new QAction(tr("Start &remote match…"), this);
    connect(multiplayerAction_, &QAction::triggered, this, &MainWindow::showMultiplayerDialog);
}

void MainWindow::buildMenus() {
    QMenu* file = menuBar()->addMenu(tr("&File"));
    file->addAction(openAction_);
    recentMenu_ = file->addMenu(tr("Open &recent"));
    file->addAction(setupAction_);
    file->addSeparator();
    file->addAction(saveAction_);
    file->addAction(closeAction_);
    file->addSeparator();
    file->addAction(multiplayerAction_);
    file->addAction(settingsAction_);
    file->addAction(quitAction_);

    QMenu* view = menuBar()->addMenu(tr("&View"));
    view->addAction(editorAction_);
    view->addAction(runAction_);
    if (!pages_.runViewActions.isEmpty()) {
        view->addSeparator();
        view->addActions(pages_.runViewActions);
    }

    QMenu* help = menuBar()->addMenu(tr("&Help"));
    help->addAction(updateAction_);
    help->addAction(checkUpdatesAction_);
    help->addSeparator();
    help->addAction(aboutAction_);
    help->addAction(aboutQtAction_);
}

void MainWindow::refreshIcons() {
    openAction_->setIcon(ui_.icon(QStringLiteral("folder-open")));
    setupAction_->setIcon(ui_.icon(QStringLiteral("robot")));
    closeAction_->setIcon(ui_.icon(QStringLiteral("close-project")));
    settingsAction_->setIcon(ui_.icon(QStringLiteral("settings")));
    editorAction_->setIcon(ui_.icon(QStringLiteral("edit-3d")));
    runAction_->setIcon(ui_.icon(QStringLiteral("run")));
    aboutAction_->setIcon(ui_.icon(QStringLiteral("info")));
    refresh();
}

void MainWindow::rebuildRecentMenu() {
    recentMenu_->clear();
    for (const QString& path : services_.recentProjects().paths()) {
        QAction* a = recentMenu_->addAction(QStringLiteral("%1  —  %2").arg(QFileInfo(path).fileName(), QDir::toNativeSeparators(path)));
        connect(a, &QAction::triggered, this, [this, path] { openProjectPath(path); });
    }
    if (recentMenu_->isEmpty()) recentMenu_->addAction(tr("No recent projects"))->setEnabled(false);
    else {
        recentMenu_->addSeparator();
        connect(recentMenu_->addAction(tr("Clear list")), &QAction::triggered, &services_.recentProjects(), &RecentProjects::clear);
    }
}

void MainWindow::refresh() {
    const bool mpActive = services_.multiplayer().active();
    const bool ready = controller_.hasProject() && controller_.canRun();
    const bool inRun = mpActive || (controller_.mode() == AppMode::Run && ready);
    if (mpActive) stack_->setCurrentIndex(static_cast<int>(PageId::Run));
    else if (!ready) stack_->setCurrentIndex(static_cast<int>(PageId::Welcome));
    else stack_->setCurrentIndex(static_cast<int>(inRun ? PageId::Run : PageId::Editor));

    modeSwitcher_->setEnabled(ready && !mpActive);
    modeSwitcher_->setRunEnabled(ready && !mpActive);
    modeSwitcher_->setMode(inRun ? AppMode::Run : AppMode::Editor);
    editorAction_->setChecked(!inRun);
    runAction_->setChecked(inRun);
    editorAction_->setEnabled(ready && !mpActive);
    runAction_->setEnabled(ready && !mpActive);

    setupAction_->setEnabled(controller_.hasProject() && !mpActive);
    for (QAction* a : pages_.runViewActions) a->setEnabled(inRun);   // shared Run view works in solo & multiplayer!
    closeAction_->setEnabled(controller_.hasProject() && !mpActive);
    saveAction_->setEnabled(ready && !inRun && !mpActive && static_cast<bool>(pages_.saveEditor));

    const QString baseTitle =
        services_.demo() ? tr("%1 [Demo]").arg(controller_.windowTitle()) : controller_.windowTitle();
    setWindowTitle(mpActive ? tr("%1 [Remote Match]").arg(baseTitle) : baseTitle);
    refreshTopRightCorner();
}

void MainWindow::showMessage(const QString& text) {
    messageRunner_(text);
}

void MainWindow::refreshTopRightCorner() {
    if (topRightCorner_ == nullptr || copyRoomCodeButton_ == nullptr) return;
    const MultiplayerPanelModel& mp = services_.multiplayer();
    const bool hosting = mp.hosting();
    const QString share = hosting ? mp.shareCode() : QString();
    const bool showCopy = hosting && !share.isEmpty();
    const QString desiredText = copyCodeFeedbackActive_ ? tr("Copied!") : tr("Copy Invite Code");
    const bool visChanged = (copyRoomCodeButton_->isVisibleTo(topRightCorner_) != showCopy);
    const bool textChanged = showCopy && (copyRoomCodeButton_->text() != desiredText);

    copyRoomCodeButton_->setVisible(showCopy);
    if (showCopy) {
        if (textChanged) copyRoomCodeButton_->setText(desiredText);
        copyRoomCodeButton_->setToolTip(tr("Copy invite code to clipboard"));
    }
    if (visChanged || textChanged) {
        // Re-seat the corner widget only when text or visibility changed so the menu bar recalculates its width.
        menuBar()->setCornerWidget(topRightCorner_, Qt::TopRightCorner);
        topRightCorner_->adjustSize();
        centerModeSwitcher();
    }
}

void MainWindow::refreshUpdate() {
    const UpdateService& updates = services_.updates();
    const UpdatePresentation p = presentUpdate(updates.state(), updates.offer(), updates.percent(), updates.installInfo().kind, updates.error());
    updateAction_->setVisible(p.visible);
    updateAction_->setText(p.menuText);
    updateAction_->setEnabled(p.menuEnabled);
    updateAction_->setToolTip(p.tooltip);
    checkUpdatesAction_->setEnabled(!services_.demo() && !updates.busy());
    updateButton_->setVisible(p.visible);
    refreshTopRightCorner();
    menuBar()->setCornerWidget(topRightCorner_, Qt::TopRightCorner);
    topRightCorner_->adjustSize();
    centerModeSwitcher();
}

// Only a check the user asked for reports its outcome; the button already says "update available".
void MainWindow::reportCheck(bool manual) {
    if (!manual) return;
    const UpdateService& updates = services_.updates();
    switch (updates.state()) {
        case UpdateState::UpToDate: showMessage(tr("WPI Emulator %1 is up to date.").arg(updates.currentVersion())); break;
        case UpdateState::Unsupported: showMessage(tr("Updates are only offered for installed copies of WPI Emulator, not development builds.")); break;
        case UpdateState::Failed: showMessage(tr("Could not check for updates: %1").arg(updates.error())); break;
        default: break;
    }
}

void MainWindow::restartForUpdate() {
    if (services_.runtime().status().simulating &&
        !confirmRunner_(tr("A simulation is running. Close WPI Emulator and install the update now?"))) {
        services_.updates().abortInstall();
        return;
    }
    // closeEvent saves pending edits; if it refuses, the update waits.
    if (!close()) services_.updates().abortInstall();
}

void MainWindow::browseForProject() {
    const QString dir = folderPicker_();
    if (!dir.isEmpty()) openProjectPath(dir);
}

void MainWindow::openProjectPath(const QString& path) {
    if (busyOpening_ || path.isEmpty()) return;
    busyOpening_ = true;
    const OpenOutcome outcome = controller_.openProject(path);
    if (outcome != OpenOutcome::Opened && outcome != OpenOutcome::Blocked)
        runSetupWizard(outcome == OpenOutcome::Invalid ? path : services_.session().path());
    busyOpening_ = false;
    refresh();
}

void MainWindow::runSetupWizard(const QString& projectPath, bool toolchainStep) {
    if (auto flushed = services_.session().flushPendingChanges(); !flushed) {
        showMessage(QString::fromStdString(flushed.error().message));
        return;
    }
    WizardDialog dialog(services_, ui_, this);
    if (!projectPath.isEmpty()) dialog.setProjectPath(projectPath);
    if (toolchainStep) dialog.showToolchainStep();
    const int code = wizardRunner_(dialog);
    if (code == QDialog::Accepted) {
        if (!dialog.wizardResult().message.isEmpty()) showMessage(dialog.wizardResult().message);
        controller_.setupCompleted();
    } else if (services_.session().needsSetup()) {
        controller_.closeProject();   // cancelled before a model existed: back to the welcome page
    }
    refresh();
}

void MainWindow::showSettings() {
    SettingsDialog dialog(services_.settings(), services_.probe(), ui_, this, &services_.provisioner(),
                          services_.appVersion());
    dialog.exec();
}

void MainWindow::showAbout() {
    AboutDialog dialog(services_.plugins(), ui_, this);
    dialog.exec();
}

MultiplayerDialog* MainWindow::multiplayerDialog() const { return multiplayerDialog_.data(); }

MatchLobbyDialog* MainWindow::matchLobbyDialog() const { return matchLobbyDialog_.data(); }

void MainWindow::showMultiplayerDialog() {
    if (services_.multiplayer().active()) {
        showMatchLobbyDialog();
        return;
    }
    if (!multiplayerDialog_) {
        // Independent top-level window (no parent z-order lock) so it never stays stuck on top of Run view.
        multiplayerDialog_ = new MultiplayerDialog(services_, nullptr);
        multiplayerDialog_->setAttribute(Qt::WA_QuitOnClose, false);
        multiplayerDialog_->setModal(false);
        connect(this, &QObject::destroyed, multiplayerDialog_, &QObject::deleteLater);
    }
    multiplayerDialog_->show();
    multiplayerDialog_->raise();
    multiplayerDialog_->activateWindow();
}

void MainWindow::showMatchLobbyDialog() {
    if (!matchLobbyDialog_) {
        matchLobbyDialog_ = new MatchLobbyDialog(services_.multiplayer(), nullptr);
        matchLobbyDialog_->setAttribute(Qt::WA_QuitOnClose, false);
        matchLobbyDialog_->setModal(false);
        connect(this, &QObject::destroyed, matchLobbyDialog_, &QObject::deleteLater);
    }
    matchLobbyDialog_->show();
    matchLobbyDialog_->raise();
    matchLobbyDialog_->activateWindow();
}

void MainWindow::closeEvent(QCloseEvent* event) {
    if (auto flushed = services_.session().flushPendingChanges(); !flushed) {
        event->ignore();
        showMessage(QString::fromStdString(flushed.error().message));
        return;
    }
    services_.store().setValue(QStringLiteral("window/geometry"), saveGeometry());
    services_.store().sync();
    services_.multiplayer().stopAll();
    services_.runtime().stop();
    event->accept();
}

void MainWindow::dragEnterEvent(QDragEnterEvent* event) {
    if (!ProjectDropZone::pathFromMimeData(event->mimeData()).isEmpty()) event->acceptProposedAction();
}

void MainWindow::dropEvent(QDropEvent* event) {
    const QString path = ProjectDropZone::pathFromMimeData(event->mimeData());
    if (path.isEmpty()) return;
    event->acceptProposedAction();
    openProjectPath(path);
}

}  // namespace wpiemu::app
