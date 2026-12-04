#pragma once

#include <QAction>
#include <QLabel>
#include <QMainWindow>
#include <QMenu>
#include <QPointer>
#include <QStackedWidget>
#include <QToolBar>

#include <functional>

#include "common/app_services.h"
#include "common/ui_resources.h"
#include "shell/mode_switcher.h"
#include "shell/page_factory.h"
#include "shell/shell_controller.h"
#include "shell/update_button.h"
#include "shell/welcome_page.h"

namespace wpiemu::app {

class MatchLobbyDialog;
class MultiplayerDialog;
class WizardDialog;

// The application window: menus, mode switch and the stacked pages
// (welcome / editor / run). Behaviour lives in ShellController; this class only wires widgets.
class MainWindow : public QMainWindow {
    Q_OBJECT
public:
    MainWindow(AppServices& services, ShellController& controller, const UiResources& ui, ShellPages pages, QWidget* parent = nullptr);

    // Opens a project (folder or a file inside it) and walks through the wizard when it needs setup.
    void openProjectPath(const QString& path);
    void runSetupWizard(const QString& projectPath, bool toolchainStep = false);
    void showSettings();
    void showAbout();
    void showMultiplayerDialog();
    void showMatchLobbyDialog();

    // Replaceable dialogs: the defaults are the real modal dialogs; tests inject non-blocking ones.
    using WizardRunner = std::function<int(WizardDialog&)>;
    using FolderPicker = std::function<QString()>;
    using MessageRunner = std::function<void(const QString&)>;
    // Asks the question; true picks the first answer ("Load it from disk").
    using QuestionRunner = std::function<bool(const QString&)>;
    using ConfirmRunner = std::function<bool(const QString&)>;
    void setWizardRunner(WizardRunner runner) { wizardRunner_ = std::move(runner); }
    void setFolderPicker(FolderPicker picker) { folderPicker_ = std::move(picker); }
    void setMessageRunner(MessageRunner runner) { messageRunner_ = std::move(runner); }
    void setQuestionRunner(QuestionRunner runner) { questionRunner_ = std::move(runner); }
    void setConfirmRunner(ConfirmRunner runner) { confirmRunner_ = std::move(runner); }

    // Tells the user something once, in a modal dialog.
    void showMessage(const QString& text);

    // Introspection used by tests.
    enum class PageId { Welcome = 0, Editor = 1, Run = 2 };
    PageId currentPage() const { return static_cast<PageId>(stack_->currentIndex()); }
    MultiplayerDialog* multiplayerDialog() const;
    MatchLobbyDialog* matchLobbyDialog() const;
    WelcomePage* welcomePage() const { return welcome_; }
    ModeSwitcher* modeSwitcher() const { return modeSwitcher_; }
    QAction* openAction() const { return openAction_; }
    QAction* setupAction() const { return setupAction_; }
    QAction* saveAction() const { return saveAction_; }
    QAction* settingsAction() const { return settingsAction_; }
    QAction* closeAction() const { return closeAction_; }
    QMenu* recentMenu() const { return recentMenu_; }
    UpdateButton* updateButton() const { return updateButton_; }
    QPushButton* copyRoomCodeButton() const { return copyRoomCodeButton_; }
    QAction* checkUpdatesAction() const { return checkUpdatesAction_; }
    QAction* updateAction() const { return updateAction_; }
    QAction* multiplayerAction() const { return multiplayerAction_; }

protected:
    void closeEvent(QCloseEvent* event) override;
    void dragEnterEvent(QDragEnterEvent* event) override;
    void dropEvent(QDropEvent* event) override;

private:
    void buildActions();
    void centerModeSwitcher();
    bool eventFilter(QObject* watched, QEvent* event) override;
    void buildMenus();
    void refresh();
    void refreshIcons();
    void rebuildRecentMenu();
    void browseForProject();
    void refreshUpdate();
    void refreshTopRightCorner();
    void reportCheck(bool manual);
    void restartForUpdate();

    AppServices& services_;
    ShellController& controller_;
    const UiResources& ui_;
    ShellPages pages_;
    WizardRunner wizardRunner_;
    FolderPicker folderPicker_;
    MessageRunner messageRunner_;
    QuestionRunner questionRunner_;
    ConfirmRunner confirmRunner_;
    bool busyOpening_ = false;

    QStackedWidget* stack_;
    WelcomePage* welcome_;
    ModeSwitcher* modeSwitcher_ = nullptr;

    QAction* openAction_ = nullptr;
    QAction* setupAction_ = nullptr;
    QAction* saveAction_ = nullptr;
    QAction* closeAction_ = nullptr;
    QAction* settingsAction_ = nullptr;
    QAction* quitAction_ = nullptr;
    QAction* editorAction_ = nullptr;
    QAction* runAction_ = nullptr;
    QAction* aboutAction_ = nullptr;
    QAction* aboutQtAction_ = nullptr;
    QAction* multiplayerAction_ = nullptr;
    QAction* checkUpdatesAction_ = nullptr;
    QAction* updateAction_ = nullptr;
    QWidget* topRightCorner_ = nullptr;
    QPushButton* copyRoomCodeButton_ = nullptr;
    UpdateButton* updateButton_ = nullptr;
    bool copyCodeFeedbackActive_ = false;
    QMenu* recentMenu_ = nullptr;
    QPointer<MultiplayerDialog> multiplayerDialog_;
    QPointer<MatchLobbyDialog> matchLobbyDialog_;

};

}  // namespace wpiemu::app
