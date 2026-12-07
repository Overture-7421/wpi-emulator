#pragma once

#include <QWidget>

#include "driver_station_model.h"

class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QLineEdit;
class QPushButton;
class QRadioButton;

namespace wpiemu::app::runview {

// Driver Station setup controls (alliance, station, game-specific message, Practice timings)
// hosted inside the RunDrawer Setup tab.
class DsSetupView final : public QWidget {
    Q_OBJECT
public:
    explicit DsSetupView(DriverStationModel& model, QWidget* parent = nullptr);

    void setEditable(bool editable);
    void refresh();

private:
    DriverStationModel& model_;
    QRadioButton* redAlliance_ = nullptr;
    QRadioButton* blueAlliance_ = nullptr;
    QComboBox* station_ = nullptr;
    QLineEdit* message_ = nullptr;
    QDoubleSpinBox* autoSeconds_ = nullptr;
    QDoubleSpinBox* gapSeconds_ = nullptr;
    QDoubleSpinBox* teleopSeconds_ = nullptr;
    QLabel* seasonHint_ = nullptr;
    QPushButton* resetTimingButton_ = nullptr;
    bool updating_ = false;
};

}  // namespace wpiemu::app::runview
