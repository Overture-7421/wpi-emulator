#include "shell/page_factory.h"

#include <QApplication>
#include <QClipboard>
#include <QFontDatabase>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QPointer>
#include <QPushButton>
#include <QSignalBlocker>
#include <QTimer>
#include <QVBoxLayout>

#include "common/multiplayer_service.h"
#include "common/ui_helpers.h"
#include "ui/widget_support.h"

#ifdef WPIEMU_APP_HAS_EDITOR
#include "editor/editor_page.h"
#include "editor/viewmodel/editor_controller.h"
#include "shell/editor_backend_adapter.h"
#endif
#ifdef WPIEMU_APP_HAS_RUNVIEW
#include "runview/run_page.h"
#endif

namespace wpiemu::app {

namespace {

[[maybe_unused]] QWidget* placeholder(const QString& title, const QString& message) {
    auto* w = new QWidget;
    auto* l = new QVBoxLayout(w);
    l->addStretch(1);
    auto* t = makeLabel(title, "title");
    t->setAlignment(Qt::AlignCenter);
    auto* m = makeLabel(message, "subtitle", nullptr, true);
    m->setAlignment(Qt::AlignCenter);
    l->addWidget(t);
    l->addWidget(m);
    l->addStretch(2);
    return w;
}

}  // namespace

ShellPages createShellPages([[maybe_unused]] AppServices& services, [[maybe_unused]] const UiResources& ui,
                            [[maybe_unused]] QObject* backendParent) {
    ShellPages pages;
#ifdef WPIEMU_APP_HAS_EDITOR
    {
        auto* backend = new EditorBackendAdapter(services, backendParent);
        auto* page = new editor::EditorPage(*backend);
        page->saveAction()->setShortcut(QKeySequence());   // the shell owns Ctrl+S in the composed window
        pages.editor = page;
        pages.editorIsReal = true;
        const QPointer<editor::EditorPage> editorPage(page);
        pages.saveEditor = [editorPage] {
            if (editorPage) (void)editorPage->controller().flushSave();
        };
        services.session().setPendingSaveHandler([editorPage] {
            if (!editorPage || !editorPage->hasUnsavedChanges()) return sdk::okStatus();
            auto result = editorPage->controller().flushSave();
            if (!result)
                return sdk::Status(sdk::makeError(result.error().code,
                    QObject::tr("Could not save pending robot edits: %1. Check that the project folder is writable and the disk has space, "
                                "then retry Save before closing or replacing the project.")
                        .arg(QString::fromStdString(result.error().message)).toStdString()));
            return result;
        });
        services.session().setUnsavedChangesQuery([editorPage] { return editorPage && editorPage->hasUnsavedChanges(); });
    }
#else
    pages.editor = placeholder(QObject::tr("Robot editor"), QObject::tr("The 3D robot editor is not part of this build."));
#endif
#ifdef WPIEMU_APP_HAS_RUNVIEW
    {
        auto* runPage = new runview::RunPage(services.runtime());
        // Sound preferences live in File > Settings; the run view only receives them.
        const auto applySound = [runPage, &settings = services.settings()] {
            runPage->setSoundEffects(settings.data().soundEffects, settings.data().soundVolumePercent);
        };
        applySound();
        QObject::connect(&services.settings(), &AppSettings::changed, runPage, applySound);
        pages.run = runPage;
        pages.runViewActions = runPage->viewActions();
        pages.onProblemAction = [runPage](QObject* receiver, std::function<void(int)> handler) {
            QObject::connect(runPage, &runview::RunPage::problemActionRequested, receiver, std::move(handler));
        };
        pages.runIsReal = true;

        // Live 3v3 multiplayer page: compact match bar above a full RunPage fed by MultiplayerPanelModel.
        auto* mpContainer = new QWidget;
        auto* mpLayout = new QVBoxLayout(mpContainer);
        mpLayout->setContentsMargins(0, 0, 0, 0);
        mpLayout->setSpacing(0);

        auto* bar = new QWidget(mpContainer);
        auto* barLayout = new QHBoxLayout(bar);
        barLayout->setContentsMargins(10, 6, 10, 6);
        barLayout->setSpacing(8);

        auto* rolePhaseLabel = new QLabel(bar);
        QFont boldFont = rolePhaseLabel->font();
        boldFont.setBold(true);
        rolePhaseLabel->setFont(boldFont);
        auto* scoreLabel = new QLabel(bar);
        scoreLabel->setFont(boldFont);
        auto* codeEdit = new QLineEdit(bar);
        codeEdit->setReadOnly(true);
        codeEdit->setMaximumWidth(280);
        QFont mono = QFontDatabase::systemFont(QFontDatabase::FixedFont);
        mono.setBold(true);
        codeEdit->setFont(mono);
        auto* copyBtn = new QPushButton(QObject::tr("Copy Code"), bar);
        auto* startBtn = new QPushButton(QObject::tr("Start Match"), bar);
        auto* estopBtn = new QPushButton(QObject::tr("E-Stop"), bar);
        auto* returnLobbyBtn = new QPushButton(QObject::tr("Return to Lobby"), bar);
        auto* readyBtn = new QPushButton(QObject::tr("Ready"), bar);
        readyBtn->setCheckable(true);
        auto* statusLabel = ui::mutedLabel(QString(), bar);
        auto* lobbyBtn = new QPushButton(QObject::tr("Lobby & Roster…"), bar);
        auto* leaveBtn = new QPushButton(QObject::tr("Leave Match"), bar);

        barLayout->addWidget(rolePhaseLabel);
        barLayout->addWidget(scoreLabel);
        barLayout->addWidget(codeEdit);
        barLayout->addWidget(copyBtn);
        barLayout->addWidget(startBtn);
        barLayout->addWidget(estopBtn);
        barLayout->addWidget(returnLobbyBtn);
        barLayout->addWidget(readyBtn);
        barLayout->addWidget(statusLabel, 1);
        barLayout->addWidget(lobbyBtn);
        barLayout->addWidget(leaveBtn);
        mpLayout->addWidget(bar);

        auto* mpRunPage = new runview::RunPage(services.multiplayer().runtimeHost(), mpContainer);
        const auto applyMpSound = [mpRunPage, &settings = services.settings()] {
            mpRunPage->setSoundEffects(settings.data().soundEffects, settings.data().soundVolumePercent);
        };
        applyMpSound();
        QObject::connect(&services.settings(), &AppSettings::changed, mpRunPage, applyMpSound);
        mpLayout->addWidget(mpRunPage, 1);

        MultiplayerPanelModel& mp = services.multiplayer();
        const auto refreshBar = [&mp, rolePhaseLabel, scoreLabel, codeEdit, copyBtn, startBtn, estopBtn,
                                 returnLobbyBtn, readyBtn, statusLabel, leaveBtn]() {
            const bool isHost = mp.hosting();
            const bool isClient = mp.joinedAsClient();
            const auto phase = mp.matchPhase();
            rolePhaseLabel->setText(
                QStringLiteral("%1 • %2")
                    .arg(isHost ? QObject::tr("HOST") : QObject::tr("CLIENT"),
                         QString::fromLatin1(core::match::matchPhaseName(phase))));
            scoreLabel->setText(QObject::tr("Red %1 - %2 Blue").arg(mp.redScore()).arg(mp.blueScore()));

            codeEdit->setVisible(isHost);
            copyBtn->setVisible(isHost);
            if (isHost) {
                codeEdit->setText(mp.shareCode());
                if (copyBtn->text() != QObject::tr("Copied!")) {
                    copyBtn->setText(mp.hostingWithBuiltInRelay() ? QObject::tr("Copy Code")
                                                                  : QObject::tr("Copy Invite"));
                }
            }
            startBtn->setVisible(isHost);
            startBtn->setEnabled(isHost && mp.allPlayersReady() && phase == core::match::MatchPhase::Lobby);
            estopBtn->setVisible(isHost);
            estopBtn->setEnabled(isHost && phase != core::match::MatchPhase::Lobby &&
                                 phase != core::match::MatchPhase::Ended);
            returnLobbyBtn->setVisible(isHost);
            returnLobbyBtn->setEnabled(isHost && phase == core::match::MatchPhase::Ended);

            readyBtn->setVisible(isClient);
            if (readyBtn->isChecked() != mp.clientReady()) {
                const QSignalBlocker block(readyBtn);
                readyBtn->setChecked(mp.clientReady());
            }
            statusLabel->setText(
                QStringLiteral("%1 • %2")
                    .arg(isHost ? mp.hostStatusText() : mp.clientStatusText(), mp.localRobotStatusText()));
            leaveBtn->setText(isHost ? QObject::tr("Close Room") : QObject::tr("Leave Match"));
        };
        refreshBar();
        QObject::connect(&mp, &MultiplayerPanelModel::changed, bar, refreshBar);
        QObject::connect(copyBtn, &QPushButton::clicked, bar, [codeEdit, copyBtn, &mp]() {
            if (QClipboard* cb = QApplication::clipboard()) cb->setText(codeEdit->text());
            copyBtn->setText(QObject::tr("Copied!"));
            QTimer::singleShot(1500, copyBtn, [copyBtn, &mp]() {
                copyBtn->setText(mp.hostingWithBuiltInRelay() ? QObject::tr("Copy Code") : QObject::tr("Copy Invite"));
            });
        });
        QObject::connect(startBtn, &QPushButton::clicked, &mp, &MultiplayerPanelModel::startMatch);
        QObject::connect(estopBtn, &QPushButton::clicked, &mp, &MultiplayerPanelModel::abortMatch);
        QObject::connect(returnLobbyBtn, &QPushButton::clicked, &mp, &MultiplayerPanelModel::returnToLobby);
        QObject::connect(readyBtn, &QPushButton::toggled, &mp, &MultiplayerPanelModel::setClientReady);
        QObject::connect(leaveBtn, &QPushButton::clicked, &mp, &MultiplayerPanelModel::stopAll);

        pages.multiplayerRun = mpContainer;
        pages.onOpenMultiplayerLobby = [lobbyBtn](QObject* receiver, std::function<void()> handler) {
            QObject::connect(lobbyBtn, &QPushButton::clicked, receiver, std::move(handler));
        };
    }
#else
    pages.run = placeholder(QObject::tr("Run view"), QObject::tr("The run view is not part of this build."));
    pages.multiplayerRun = placeholder(QObject::tr("Multiplayer"), QObject::tr("The run view is not part of this build."));
#endif
    return pages;
}

}  // namespace wpiemu::app
