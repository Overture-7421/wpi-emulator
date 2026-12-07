#include "ds_setup_view.h"

#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QRadioButton>
#include <QVBoxLayout>

#include "ui/widget_support.h"

namespace wpiemu::app::runview {

DsSetupView::DsSetupView(DriverStationModel& model, QWidget* parent)
    : QWidget(parent), model_(model) {
    setObjectName(QStringLiteral("runview.dsSetup"));

    redAlliance_ = new QRadioButton(tr("Red"), this);
    blueAlliance_ = new QRadioButton(tr("Blue"), this);
    redAlliance_->setStyleSheet(QStringLiteral("QRadioButton { color: #e5484d; font-weight: bold; }"));
    blueAlliance_->setStyleSheet(QStringLiteral("QRadioButton { color: #4f8cff; font-weight: bold; }"));
    station_ = ui::quietWheel(new QComboBox(this));
    for (int s = 1; s <= 3; ++s) station_->addItem(tr("Station %1").arg(s), s);
    auto* allianceRow = new QHBoxLayout;
    allianceRow->setContentsMargins(0, 0, 0, 0);
    allianceRow->addWidget(redAlliance_);
    allianceRow->addWidget(blueAlliance_);
    allianceRow->addWidget(station_, 1);

    message_ = new QLineEdit(this);
    message_->setPlaceholderText(tr("Game-specific message (e.g. field data)"));
    message_->setClearButtonEnabled(true);
    message_->setMaxLength(64);

    auto makeSeconds = [this](const SecondsRange& range) {
        auto* box = ui::quietWheel(new QDoubleSpinBox(this));
        box->setRange(range.min, range.max);
        box->setDecimals(0);
        box->setSuffix(tr(" s"));
        return box;
    };
    autoSeconds_ = makeSeconds(kAutoSecondsRange);
    gapSeconds_ = makeSeconds(kGapSecondsRange);
    teleopSeconds_ = makeSeconds(kTeleopSecondsRange);

    auto* leftForm = new QFormLayout;
    leftForm->setLabelAlignment(Qt::AlignLeft);
    leftForm->addRow(tr("Alliance"), allianceRow);
    leftForm->addRow(tr("Game message"), message_);

    auto* practiceBox = new QGroupBox(tr("Practice match"), this);
    practiceBox->setObjectName(QStringLiteral("runview.dsPracticeGroup"));
    auto* practiceCol = new QVBoxLayout(practiceBox);
    practiceCol->setContentsMargins(8, 4, 8, 4);
    practiceCol->setSpacing(4);
    auto* practiceRow = new QHBoxLayout;
    practiceRow->setContentsMargins(0, 0, 0, 0);
    practiceRow->setSpacing(10);
    auto addField = [&](const QString& label, QWidget* w) {
        auto* f = new QFormLayout;
        f->setContentsMargins(0, 0, 0, 0);
        f->addRow(label, w);
        practiceRow->addLayout(f);
    };
    addField(tr("Auto"), autoSeconds_);
    addField(tr("Gap"), gapSeconds_);
    addField(tr("Teleop"), teleopSeconds_);
    practiceCol->addLayout(practiceRow);

    auto* hintRow = new QHBoxLayout;
    hintRow->setContentsMargins(0, 0, 0, 0);
    hintRow->setSpacing(8);
    seasonHint_ = new QLabel(this);
    seasonHint_->setStyleSheet(QStringLiteral("color: palette(placeholder-text); font-size: 11px;"));
    resetTimingButton_ = new QPushButton(tr("Reset to season"), this);
    resetTimingButton_->setObjectName(QStringLiteral("runview.dsResetTiming"));
    resetTimingButton_->setFlat(true);
    hintRow->addWidget(seasonHint_, 1);
    hintRow->addWidget(resetTimingButton_);
    practiceCol->addLayout(hintRow);

    auto* root = new QHBoxLayout(this);
    root->setContentsMargins(10, 6, 10, 6);
    root->setSpacing(16);
    root->addLayout(leftForm, 1);
    root->addWidget(practiceBox, 1);

    connect(redAlliance_, &QRadioButton::toggled, this, [this](bool on) {
        if (on && !updating_) model_.setAlliance(sdk::Alliance::Red);
    });
    connect(blueAlliance_, &QRadioButton::toggled, this, [this](bool on) {
        if (on && !updating_) model_.setAlliance(sdk::Alliance::Blue);
    });
    connect(station_, &QComboBox::activated, this, [this](int i) { model_.setStation(station_->itemData(i).toInt()); });
    connect(message_, &QLineEdit::textEdited, this, [this](const QString& t) { model_.setGameMessage(t); });
    auto matchSettingsChanged = [this] {
        if (updating_) return;
        MatchSettings s = model_.matchSettings();
        s.autoSeconds = autoSeconds_->value();
        s.gapSeconds = gapSeconds_->value();
        s.teleopSeconds = teleopSeconds_->value();
        model_.setMatchSettings(s);
    };
    connect(autoSeconds_, &QDoubleSpinBox::editingFinished, this, matchSettingsChanged);
    connect(gapSeconds_, &QDoubleSpinBox::editingFinished, this, matchSettingsChanged);
    connect(teleopSeconds_, &QDoubleSpinBox::editingFinished, this, matchSettingsChanged);
    connect(resetTimingButton_, &QPushButton::clicked, this, [this] { model_.resetToSeasonTiming(); });
    connect(&model_, &DriverStationModel::changed, this, &DsSetupView::refresh);

    refresh();
}

void DsSetupView::setEditable(bool editable) { setEnabled(editable); }

void DsSetupView::refresh() {
    updating_ = true;
    redAlliance_->setChecked(model_.alliance() == sdk::Alliance::Red);
    blueAlliance_->setChecked(model_.alliance() == sdk::Alliance::Blue);
    station_->setCurrentIndex(model_.station() - 1);
    if (!message_->hasFocus()) message_->setText(model_.gameMessage());
    const MatchSettings& ms = model_.matchSettings();
    autoSeconds_->setValue(ms.autoSeconds);
    gapSeconds_->setValue(ms.gapSeconds);
    teleopSeconds_->setValue(ms.teleopSeconds);
    const auto& st = model_.seasonTiming();
    if (st.has_value()) {
        const QString teleopText = st->endgameS > 0.0
                                       ? tr("%1 + %2 s").arg(qRound(st->teleopS)).arg(qRound(st->endgameS))
                                       : tr("%1 s").arg(qRound(st->teleopTotalS()));
        seasonHint_->setText(tr("Season: %1 / %2 / %3").arg(qRound(st->autoS)).arg(qRound(st->gapS)).arg(teleopText));
        seasonHint_->setVisible(true);
        resetTimingButton_->setVisible(true);
        resetTimingButton_->setEnabled(model_.hasSeasonOverride());
    } else {
        seasonHint_->setVisible(false);
        resetTimingButton_->setVisible(false);
    }
    updating_ = false;
}

}  // namespace wpiemu::app::runview
