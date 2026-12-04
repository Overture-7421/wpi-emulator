#pragma once

#include <QAbstractButton>
#include <QPropertyAnimation>
#include <QString>

namespace wpiemu::app::runview {

// Controlled enable control for the Driver Station bar.
//  - Kind::Switch: sliding knob with DISABLED / ENABLED inside the track, green when on,
//    red-tinted and knob-locked when E-STOPPED, dimmed but readable when disabled.
//  - Kind::Action: one-shot pill button (e.g. multiplayer host Start Match / Return to Lobby).
//
// State is controlled by the caller: clicking emits clicked() without mutating isChecked()
// until setChecked() is called from model/refresh updates. Space and Enter keys are ignored
// so global E-stop / Disable shortcuts remain authoritative even when this widget has focus.
class EnableSwitch final : public QAbstractButton {
    Q_OBJECT
    Q_PROPERTY(qreal knob READ knob WRITE setKnob)
public:
    enum class Kind { Switch, Action };

    explicit EnableSwitch(QWidget* parent = nullptr);

    Kind kind() const { return kind_; }
    void setKind(Kind kind);

    bool locked() const { return locked_; }
    void setLocked(bool locked);

    QString offLabel() const { return offLabel_; }
    QString onLabel() const { return onLabel_; }
    void setSwitchLabels(const QString& offLabel, const QString& onLabel);

    qreal knob() const { return knob_; }
    void setKnob(qreal position);

    // Immediately snaps the knob animation to its target (used in deterministic tests).
    void finishAnimation();

    QSize sizeHint() const override;
    QSize minimumSizeHint() const override;

protected:
    void nextCheckState() override;
    void keyPressEvent(QKeyEvent* event) override;
    void keyReleaseEvent(QKeyEvent* event) override;
    void paintEvent(QPaintEvent* event) override;

private:
    void startKnobAnimation(qreal target);
    qreal targetKnob() const;

    Kind kind_ = Kind::Switch;
    bool locked_ = false;
    QString offLabel_;
    QString onLabel_;
    qreal knob_ = 0.0;
    QPropertyAnimation* anim_ = nullptr;
};

}  // namespace wpiemu::app::runview
