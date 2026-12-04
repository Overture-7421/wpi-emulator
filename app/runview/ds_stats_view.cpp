#include "ds_stats_view.h"

#include <QFontDatabase>
#include <QHBoxLayout>
#include <QLabel>
#include <QVBoxLayout>

#include "status_chip.h"
#include "ui/widget_support.h"

namespace wpiemu::app::runview {

DsStatsView::DsStatsView(QWidget* parent) : QFrame(parent) {
    setObjectName(QStringLiteral("runview.dsStats"));
    setProperty("statsGroup", true);
    setStyleSheet(QStringLiteral(
        "QFrame[statsGroup=\"true\"] { background: palette(base); border: 1px solid palette(mid); border-radius: 6px; }"
        "QFrame[statsGroup=\"true\"] QLabel { border: none; background: transparent; }"));

    auto* row = new QHBoxLayout(this);
    row->setContentsMargins(12, 8, 12, 8);
    row->setSpacing(12);

    struct StatInfo {
        const char* caption;
        const char* tip;
    };
    const StatInfo stats[6] = {
        {QT_TR_NOOP("Sim time"), QT_TR_NOOP("Simulated time")},
        {QT_TR_NOOP("Tick rate"), QT_TR_NOOP("Simulation ticks per second")},
        {QT_TR_NOOP("Speed"), QT_TR_NOOP("Simulation speed relative to real time")},
        {QT_TR_NOOP("Battery"), QT_TR_NOOP("Simulated battery voltage")},
        {QT_TR_NOOP("Physics"), QT_TR_NOOP("Physics step time")},
        {QT_TR_NOOP("Entities"), QT_TR_NOOP("Instanced entities (game pieces)")},
    };

    const QFont mono = QFontDatabase::systemFont(QFontDatabase::FixedFont);
    for (int i = 0; i < 6; ++i) {
        auto* cell = new QVBoxLayout;
        cell->setSpacing(2);
        auto* caption = ui::captionLabel(tr(stats[i].caption), this);
        statValues_[i] = new QLabel(QStringLiteral("—"), this);
        statValues_[i]->setFont(mono);
        cell->addWidget(caption);
        cell->addWidget(statValues_[i]);
        cell->addStretch(1);
        row->addLayout(cell, 1);
        caption->setToolTip(tr(stats[i].tip));
        statValues_[i]->setToolTip(tr(stats[i].tip));
    }
}

void DsStatsView::setStats(const SimStatsValues& v) {
    if (!v.hasData) {
        statValues_[0]->setText(QStringLiteral("—"));
        for (int i = 1; i < 6; ++i) statValues_[i]->clear();
        return;
    }
    statValues_[0]->setText(v.paused ? tr("%1 (paused)").arg(formatSimTime(v.simTimeS)) : formatSimTime(v.simTimeS));
    statValues_[1]->setText(tr("%1 Hz").arg(v.tickRateHz, 0, 'f', 0));
    statValues_[2]->setText(tr("%1×").arg(v.realtimeFactor, 0, 'f', 2));
    statValues_[3]->setText(tr("%1 V").arg(v.batteryV, 0, 'f', 1));
    const QColor c = v.batteryV < 7.0 ? toneColor(Tone::Error)
                                      : (v.batteryV < 9.0 ? toneColor(Tone::Warning) : palette().color(QPalette::WindowText));
    statValues_[3]->setStyleSheet(QStringLiteral("color: %1;").arg(c.name()));
    statValues_[4]->setText(tr("%1 ms").arg(v.physicsStepMs, 0, 'f', 2));
    const QString physicsTip = tr("Physics step time");
    const QString threadsTip = v.physicsWorkers > 1 ? tr("%1 (%2 threads)").arg(physicsTip).arg(v.physicsWorkers) : physicsTip;
    statValues_[4]->setToolTip(threadsTip);
    statValues_[5]->setText(QString::number(v.entities));
}

}  // namespace wpiemu::app::runview
