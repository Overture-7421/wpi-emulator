#pragma once

// Dialog to edit ManualInputMap (drive axes, speed caps, and per-mechanism button/voltage bindings)
// for a simplified client's chosen robot.json.

#include <QCheckBox>
#include <QDialog>
#include <QDoubleSpinBox>
#include <QSpinBox>
#include <QTableWidget>

#include "wpiemu/core/match/manual_brain.h"

namespace wpiemu::app::client {

class InputMapDialog final : public QDialog {
    Q_OBJECT
public:
    explicit InputMapDialog(core::match::ManualInputMap current, QWidget* parent = nullptr);

    core::match::ManualInputMap inputMap() const;

private:
    core::match::ManualInputMap initial_;
    QCheckBox* fieldRelative_ = nullptr;
    QDoubleSpinBox* maxSpeed_ = nullptr;
    QDoubleSpinBox* maxOmega_ = nullptr;
    QSpinBox* fwdAxis_ = nullptr;
    QCheckBox* fwdInvert_ = nullptr;
    QSpinBox* strafeAxis_ = nullptr;
    QCheckBox* strafeInvert_ = nullptr;
    QSpinBox* turnAxis_ = nullptr;
    QCheckBox* turnInvert_ = nullptr;
    QTableWidget* mechTable_ = nullptr;
};

}  // namespace wpiemu::app::client
