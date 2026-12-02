#include "client/input_map_dialog.h"

#include <QDialogButtonBox>
#include <QFormLayout>
#include <QHeaderView>
#include <QHBoxLayout>
#include <QVBoxLayout>

#include "ui/widget_support.h"

namespace wpiemu::app::client {

InputMapDialog::InputMapDialog(core::match::ManualInputMap current, QWidget* parent)
    : QDialog(parent), initial_(std::move(current)) {
    setWindowTitle(tr("Robot Controls"));
    resize(560, 420);

    auto* root = new QVBoxLayout(this);
    auto* form = new QFormLayout();

    fieldRelative_ = new QCheckBox(tr("Field-relative driving"), this);
    fieldRelative_->setChecked(initial_.fieldRelative);
    form->addRow(fieldRelative_);

    maxSpeed_ = ui::quietWheel(new QDoubleSpinBox(this));
    maxSpeed_->setRange(0.5, 8.0);
    maxSpeed_->setSingleStep(0.5);
    maxSpeed_->setSuffix(tr(" m/s"));
    maxSpeed_->setValue(initial_.maxLinearSpeedMps);
    form->addRow(tr("Max linear speed:"), maxSpeed_);

    maxOmega_ = ui::quietWheel(new QDoubleSpinBox(this));
    maxOmega_->setRange(0.5, 16.0);
    maxOmega_->setSingleStep(0.5);
    maxOmega_->setSuffix(tr(" rad/s"));
    maxOmega_->setValue(initial_.maxOmegaRadPerS);
    form->addRow(tr("Max turn rate:"), maxOmega_);

    auto makeAxisRow = [&](const core::match::ManualAxisBinding& b, QSpinBox*& spin, QCheckBox*& inv) {
        auto* row = new QWidget(this);
        auto* h = new QHBoxLayout(row);
        h->setContentsMargins(0, 0, 0, 0);
        spin = ui::quietWheel(new QSpinBox(row));
        spin->setRange(0, 11);
        spin->setValue(b.axis);
        inv = new QCheckBox(tr("Invert"), row);
        inv->setChecked(b.invert);
        h->addWidget(spin);
        h->addWidget(inv);
        h->addStretch();
        return row;
    };

    form->addRow(tr("Forward axis:"), makeAxisRow(initial_.forwardAxis, fwdAxis_, fwdInvert_));
    form->addRow(tr("Strafe axis:"), makeAxisRow(initial_.strafeAxis, strafeAxis_, strafeInvert_));
    form->addRow(tr("Turn axis:"), makeAxisRow(initial_.turnAxis, turnAxis_, turnInvert_));
    root->addLayout(form);

    mechTable_ = new QTableWidget(static_cast<int>(initial_.mechanisms.size()), 5, this);
    mechTable_->setHorizontalHeaderLabels(
        {tr("Mechanism"), tr("Fwd button"), tr("Rev button"), tr("Fwd V"), tr("Toggle")});
    mechTable_->horizontalHeader()->setStretchLastSection(true);
    for (int i = 0; i < static_cast<int>(initial_.mechanisms.size()); ++i) {
        const auto& m = initial_.mechanisms[static_cast<std::size_t>(i)];
        auto* nameItem = new QTableWidgetItem(QString::fromStdString(m.mechanismId));
        nameItem->setFlags(nameItem->flags() & ~Qt::ItemIsEditable);
        mechTable_->setItem(i, 0, nameItem);

        auto* fwdBtn = ui::quietWheel(new QSpinBox(mechTable_));
        fwdBtn->setRange(0, 32);
        fwdBtn->setSpecialValueText(tr("None"));
        fwdBtn->setValue(m.forwardButton.button);
        mechTable_->setCellWidget(i, 1, fwdBtn);

        auto* revBtn = ui::quietWheel(new QSpinBox(mechTable_));
        revBtn->setRange(0, 32);
        revBtn->setSpecialValueText(tr("None"));
        revBtn->setValue(m.reverseButton.button);
        mechTable_->setCellWidget(i, 2, revBtn);

        auto* volts = ui::quietWheel(new QDoubleSpinBox(mechTable_));
        volts->setRange(-12.0, 12.0);
        volts->setSingleStep(1.0);
        volts->setValue(m.forwardVoltageV);
        mechTable_->setCellWidget(i, 3, volts);

        auto* toggle = new QCheckBox(mechTable_);
        toggle->setChecked(m.toggle);
        mechTable_->setCellWidget(i, 4, toggle);
    }
    root->addWidget(mechTable_, 1);

    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    connect(buttons, &QDialogButtonBox::accepted, this, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
    root->addWidget(buttons);
}

core::match::ManualInputMap InputMapDialog::inputMap() const {
    core::match::ManualInputMap out = initial_;
    out.fieldRelative = fieldRelative_->isChecked();
    out.maxLinearSpeedMps = maxSpeed_->value();
    out.maxOmegaRadPerS = maxOmega_->value();
    out.forwardAxis.axis = fwdAxis_->value();
    out.forwardAxis.invert = fwdInvert_->isChecked();
    out.strafeAxis.axis = strafeAxis_->value();
    out.strafeAxis.invert = strafeInvert_->isChecked();
    out.turnAxis.axis = turnAxis_->value();
    out.turnAxis.invert = turnInvert_->isChecked();

    for (int i = 0; i < static_cast<int>(out.mechanisms.size()); ++i) {
        auto& m = out.mechanisms[static_cast<std::size_t>(i)];
        if (auto* sb = qobject_cast<QSpinBox*>(mechTable_->cellWidget(i, 1))) m.forwardButton.button = sb->value();
        if (auto* sb = qobject_cast<QSpinBox*>(mechTable_->cellWidget(i, 2))) m.reverseButton.button = sb->value();
        if (auto* ds = qobject_cast<QDoubleSpinBox*>(mechTable_->cellWidget(i, 3))) {
            m.forwardVoltageV = ds->value();
            m.reverseVoltageV = -ds->value();
        }
        if (auto* cb = qobject_cast<QCheckBox*>(mechTable_->cellWidget(i, 4))) m.toggle = cb->isChecked();
    }
    return out;
}

}  // namespace wpiemu::app::client
