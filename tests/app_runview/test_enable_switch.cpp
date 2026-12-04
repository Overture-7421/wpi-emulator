#include <doctest/doctest.h>

#include <QApplication>
#include <QImage>
#include <QKeyEvent>
#include <QPixmap>

#include "enable_switch.h"

using namespace wpiemu::app::runview;

TEST_CASE("EnableSwitch: controlled clicks do not mutate checked state until setChecked") {
    EnableSwitch sw;
    sw.resize(150, 38);
    int clicks = 0;
    QObject::connect(&sw, &QAbstractButton::clicked, [&] { ++clicks; });

    CHECK_FALSE(sw.isChecked());
    CHECK(sw.knob() == doctest::Approx(0.0));

    sw.click();
    CHECK(clicks == 1);
    CHECK_FALSE(sw.isChecked());
    CHECK(sw.knob() == doctest::Approx(0.0));

    sw.setChecked(true);
    sw.finishAnimation();
    CHECK(sw.isChecked());
    CHECK(sw.knob() == doctest::Approx(1.0));

    sw.click();
    CHECK(clicks == 2);
    CHECK(sw.isChecked());

    sw.setChecked(false);
    sw.finishAnimation();
    CHECK_FALSE(sw.isChecked());
    CHECK(sw.knob() == doctest::Approx(0.0));
}

TEST_CASE("EnableSwitch: locked forces knob left and Action kind sizes for its text") {
    EnableSwitch sw;
    sw.setChecked(true);
    sw.finishAnimation();
    CHECK(sw.knob() == doctest::Approx(1.0));

    sw.setLocked(true);
    sw.finishAnimation();
    CHECK(sw.locked());
    CHECK(sw.knob() == doctest::Approx(0.0));

    sw.setLocked(false);
    sw.setKind(EnableSwitch::Kind::Action);
    sw.setText(QStringLiteral("Start Match (Practice)"));
    CHECK(sw.kind() == EnableSwitch::Kind::Action);
    CHECK(sw.sizeHint().width() >= sw.minimumSizeHint().width());
    CHECK(sw.sizeHint().width() >= 116);
}

TEST_CASE("EnableSwitch: paints green when enabled and neutral when disabled") {
    EnableSwitch sw;
    sw.resize(150, 38);

    sw.setChecked(false);
    sw.finishAnimation();
    const QImage offImg = sw.grab().toImage();
    REQUIRE_FALSE(offImg.isNull());

    sw.setChecked(true);
    sw.finishAnimation();
    const QImage onImg = sw.grab().toImage();
    REQUIRE_FALSE(onImg.isNull());

    // Sample the left-center of the track where the green fill is visible when ON (knob is on the right).
    const QColor offPx = offImg.pixelColor(40, offImg.height() / 2);
    const QColor onPx = onImg.pixelColor(40, onImg.height() / 2);
    CHECK(onPx.green() > onPx.red() + 25);
    CHECK(std::abs(offPx.green() - offPx.red()) < 10);
}

TEST_CASE("EnableSwitch: ignores Space and Enter key presses so global shortcuts stay authoritative") {
    EnableSwitch sw;
    int clicks = 0;
    QObject::connect(&sw, &QAbstractButton::clicked, [&] { ++clicks; });

    QKeyEvent spacePress(QEvent::KeyPress, Qt::Key_Space, Qt::NoModifier);
    QApplication::sendEvent(&sw, &spacePress);
    CHECK_FALSE(spacePress.isAccepted());

    QKeyEvent enterPress(QEvent::KeyPress, Qt::Key_Return, Qt::NoModifier);
    QApplication::sendEvent(&sw, &enterPress);
    CHECK_FALSE(enterPress.isAccepted());

    CHECK(clicks == 0);
}
