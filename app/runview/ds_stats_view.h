#pragma once

#include <QFrame>

#include "sim_stats.h"

class QLabel;

namespace wpiemu::app::runview {

// Simulation telemetry strip (Sim time, Tick rate, Speed, Battery, Physics, Entities)
// hosted inside the RunDrawer Stats tab.
class DsStatsView final : public QFrame {
    Q_OBJECT
public:
    explicit DsStatsView(QWidget* parent = nullptr);

    void setStats(const SimStatsValues& values);

private:
    QLabel* statValues_[6]{};
};

}  // namespace wpiemu::app::runview
