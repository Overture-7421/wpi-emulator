#include "enable_switch.h"

#include <QEasingCurve>
#include <QKeyEvent>
#include <QPainter>
#include <QPainterPath>

#include <algorithm>

#include "status_chip.h"

namespace wpiemu::app::runview {
namespace {

constexpr int kAnimDurationMs = 140;
constexpr int kMinSwitchWidth = 116;
constexpr int kDefaultSwitchWidth = 140;
constexpr int kDefaultHeight = 36;
constexpr int kMinHeight = 26;

QColor lerpColor(const QColor& a, const QColor& b, qreal t) {
    const qreal k = std::clamp(t, 0.0, 1.0);
    return QColor::fromRgbF(a.redF() + (b.redF() - a.redF()) * k,
                            a.greenF() + (b.greenF() - a.greenF()) * k,
                            a.blueF() + (b.blueF() - a.blueF()) * k,
                            a.alphaF() + (b.alphaF() - a.alphaF()) * k);
}

}  // namespace

EnableSwitch::EnableSwitch(QWidget* parent)
    : QAbstractButton(parent),
      offLabel_(tr("DISABLED")),
      onLabel_(tr("ENABLED")),
      anim_(new QPropertyAnimation(this, "knob", this)) {
    setObjectName(QStringLiteral("runview.enableSwitch"));
    setCheckable(true);
    setCursor(Qt::PointingHandCursor);
    setFocusPolicy(Qt::StrongFocus);
    setSizePolicy(QSizePolicy::Minimum, QSizePolicy::Fixed);

    anim_->setDuration(kAnimDurationMs);
    anim_->setEasingCurve(QEasingCurve::OutCubic);

    connect(this, &QAbstractButton::toggled, this, [this](bool) {
        if (kind_ == Kind::Switch) startKnobAnimation(targetKnob());
        else update();
    });
}

void EnableSwitch::setKind(Kind kind) {
    if (kind_ == kind) return;
    kind_ = kind;
    anim_->stop();
    knob_ = targetKnob();
    updateGeometry();
    update();
}

void EnableSwitch::setLocked(bool locked) {
    if (locked_ == locked) return;
    locked_ = locked;
    if (kind_ == Kind::Switch) startKnobAnimation(targetKnob());
    else update();
}

void EnableSwitch::setSwitchLabels(const QString& offLabel, const QString& onLabel) {
    if (offLabel_ == offLabel && onLabel_ == onLabel) return;
    offLabel_ = offLabel;
    onLabel_ = onLabel;
    updateGeometry();
    update();
}

void EnableSwitch::setKnob(qreal position) {
    const qreal clamped = std::clamp(position, 0.0, 1.0);
    if (qFuzzyCompare(knob_, clamped)) return;
    knob_ = clamped;
    update();
}

void EnableSwitch::finishAnimation() {
    anim_->stop();
    knob_ = targetKnob();
    update();
}

qreal EnableSwitch::targetKnob() const {
    return (isChecked() && !locked_) ? 1.0 : 0.0;
}

void EnableSwitch::startKnobAnimation(qreal target) {
    if (!isVisible()) {
        anim_->stop();
        knob_ = target;
        update();
        return;
    }
    if (qFuzzyCompare(knob_, target)) return;
    anim_->stop();
    anim_->setStartValue(knob_);
    anim_->setEndValue(target);
    anim_->start();
}

QSize EnableSwitch::sizeHint() const {
    QFont f = font();
    f.setBold(true);
    const QFontMetrics fm(f);
    if (kind_ == Kind::Action) {
        const int w = std::max(kMinSwitchWidth, fm.horizontalAdvance(text()) + 28);
        return {w, kDefaultHeight};
    }
    const int labelW = std::max(fm.horizontalAdvance(offLabel_), fm.horizontalAdvance(onLabel_));
    const int h = std::max(kMinHeight, kDefaultHeight);
    const int w = std::max(kDefaultSwitchWidth, labelW + h + 24);
    return {w, h};
}

QSize EnableSwitch::minimumSizeHint() const {
    if (kind_ == Kind::Action) {
        QFont f = font();
        f.setBold(true);
        const QFontMetrics fm(f);
        return {std::max(kMinSwitchWidth, fm.horizontalAdvance(text()) + 20), kMinHeight};
    }
    return {kMinSwitchWidth, kMinHeight};
}

void EnableSwitch::nextCheckState() {
    // Controlled widget: user clicks emit clicked(), and DriverStationPanel::refresh()
    // updates checked state explicitly via setChecked().
}

void EnableSwitch::keyPressEvent(QKeyEvent* event) {
    if (event->key() == Qt::Key_Space || event->key() == Qt::Key_Return || event->key() == Qt::Key_Enter) {
        event->ignore();
        return;
    }
    QAbstractButton::keyPressEvent(event);
}

void EnableSwitch::keyReleaseEvent(QKeyEvent* event) {
    if (event->key() == Qt::Key_Space || event->key() == Qt::Key_Return || event->key() == Qt::Key_Enter) {
        event->ignore();
        return;
    }
    QAbstractButton::keyReleaseEvent(event);
}

void EnableSwitch::paintEvent(QPaintEvent*) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);

    const bool enabled = isEnabled();
    if (!enabled) p.setOpacity(0.65);

    const QRectF bounds = QRectF(rect()).adjusted(1.5, 1.5, -1.5, -1.5);
    const QColor green = toneColor(Tone::Success);
    const QColor red = toneColor(Tone::Error);
    const QColor focusColor = palette().color(QPalette::Highlight);
    const bool hovered = enabled && underMouse();

    if (kind_ == Kind::Action) {
        const qreal radius = std::min(8.0, bounds.height() * 0.35);
        QColor fill = isChecked() ? green : QColor(green.red(), green.green(), green.blue(), hovered ? 70 : 32);
        QColor border = enabled ? green : QColor(green.red(), green.green(), green.blue(), 110);
        if (hasFocus()) border = focusColor;

        p.setPen(QPen(border, 2.0));
        p.setBrush(fill);
        p.drawRoundedRect(bounds, radius, radius);

        QFont f = font();
        f.setBold(true);
        p.setFont(f);
        p.setPen(isChecked() ? Qt::white : palette().color(QPalette::ButtonText));
        p.drawText(bounds.adjusted(8, 0, -8, 0), Qt::AlignCenter, text());
        return;
    }

    // Kind::Switch
    const qreal radius = bounds.height() * 0.5;
    const qreal k = locked_ ? 0.0 : knob_;

    QColor offBg = palette().color(QPalette::Button);
    if (hovered && !isChecked()) offBg = palette().color(QPalette::Midlight);
    QColor offBorder = palette().color(QPalette::Mid);

    QColor trackFill;
    QColor trackBorder;
    if (locked_) {
        trackFill = QColor(red.red(), red.green(), red.blue(), 48);
        trackBorder = red;
    } else {
        QColor onBg = hovered ? green.lighter(108) : green;
        trackFill = lerpColor(offBg, onBg, k);
        trackBorder = lerpColor(offBorder, green.darker(110), k);
    }

    p.setPen(QPen(hasFocus() ? focusColor : trackBorder, hasFocus() ? 2.0 : 1.5));
    p.setBrush(trackFill);
    p.drawRoundedRect(bounds, radius, radius);

    // Knob geometry
    const qreal pad = 3.0;
    const qreal knobDiameter = std::max(10.0, bounds.height() - 2.0 * pad);
    const qreal travel = std::max(0.0, bounds.width() - 2.0 * pad - knobDiameter);
    const qreal knobX = bounds.left() + pad + travel * k;
    const QRectF knobRect(knobX, bounds.top() + pad, knobDiameter, knobDiameter);

    // Label inside the open half of the track
    QFont f = font();
    f.setBold(true);
    f.setPixelSize(std::clamp(static_cast<int>(bounds.height() * 0.34), 9, 13));
    p.setFont(f);

    const bool showOn = !locked_ && (k >= 0.5);
    const QString label = showOn ? onLabel_ : offLabel_;
    const QRectF textRect = showOn
                                ? QRectF(bounds.left() + 10.0, bounds.top(),
                                         std::max(0.0, knobRect.left() - bounds.left() - 12.0), bounds.height())
                                : QRectF(knobRect.right() + 2.0, bounds.top(),
                                         std::max(0.0, bounds.right() - knobRect.right() - 10.0), bounds.height());
    QColor textColor = showOn ? Qt::white : (locked_ ? red : palette().color(QPalette::ButtonText));
    p.setPen(textColor);
    p.drawText(textRect, Qt::AlignCenter, label);

    // Knob circle
    p.setPen(QPen(QColor(0, 0, 0, 50), 1.0));
    p.setBrush(locked_ ? red.lighter(115) : QColor(Qt::white));
    p.drawEllipse(knobRect);
}

}  // namespace wpiemu::app::runview
