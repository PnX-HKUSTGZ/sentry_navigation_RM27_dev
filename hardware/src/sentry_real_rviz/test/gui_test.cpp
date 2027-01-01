// Optional display test. The drive UI only runs with the UUID-isolated mock sink.
#include <QApplication>
#include <QLabel>
#include <QPainter>
#include <QPushButton>
#include <QTest>
#include <QTimer>
#include <chrono>
#include <cmath>
#include <iostream>
#include <rviz_common/ros_integration/ros_client_abstraction.hpp>
#include <rviz_common/visualization_frame.hpp>
#include <rviz_common/visualization_manager.hpp>
#include <rviz_rendering/render_window.hpp>
#include <rviz_rendering/viewport_projection_finder.hpp>

int main(int argc, char** argv) {
  const auto sink = qEnvironmentVariable("SENTRY_TEST_SINK");
  const auto session = qEnvironmentVariable("SENTRY_SESSION");
  const bool exercise_send = qEnvironmentVariable("SENTRY_DRIVE") == "1";
  if (argc != 3 || qEnvironmentVariable("ROS_DOMAIN_ID").toInt() < 100 ||
      session.size() != 32 || sink != "/ci/unused_" + session ||
      qEnvironmentVariable("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST")
    return 2;
  QApplication app(argc, argv);
  const QString profile = argv[1], out = argv[2];
  auto client = std::make_shared<rviz_common::ros_integration::RosClientAbstraction>();
  auto ros = client->init(argc, argv, "rm27_gui_test", false);
  int result = 1;
  {
    rviz_common::VisualizationFrame win(ros);
    win.setApp(&app);
    win.setSplashPath("");
    win.initialize(ros, profile);
    win.show();
    int tick = 0, phase = 0;
    bool map = qEnvironmentVariable("SENTRY_MODE") == "map";
    const double rolling = qEnvironmentVariable("SENTRY_TEST_START").toDouble();
    // Invert the view projection to click a specified map coordinate at any
    // window size. The resulting mouse event still goes through the real tool.
    auto mapClick = [&](double x, double y) {
      auto* window = win.getRenderWindow();
      rviz_rendering::ViewportProjectionFinder finder;
      const int cx = window->width() / 2, cy = window->height() / 2;
      auto hit = [&](int a, int b) {
        auto p = finder.getViewportPointProjectionOnXYPlane(window, a, b);
        if (!p.first) throw std::runtime_error("no XY plane in current view");
        return QPointF(p.second.x, p.second.y);
      };
      const QPointF center = hit(cx, cy), diff = QPointF(x, y) - center;
      const QPointF u = hit(cx + 100, cy) - center, v = hit(cx, cy + 100) - center;
      const double det = u.x() * v.y() - u.y() * v.x();
      QPointF pixels((diff.x() * v.y() - diff.y() * v.x()) / det,
                     (u.x() * diff.y() - u.y() * diff.x()) / det);
      QTest::mouseClick(window, Qt::LeftButton, Qt::NoModifier,
                        QPoint(cx, cy) + (100. * pixels).toPoint());
    };
    auto capture = [&](QString suffix = "") {
      auto* surface = win.getRenderWindow();
      QPixmap widgets = win.grab();
      const QString image = out + ".viewport.png";
      surface->captureScreenShot(image.toStdString());
      QPainter painter(&widgets);
      painter.drawImage(QRect(win.mapFromGlobal(surface->mapToGlobal({0, 0})), surface->size()),
                        QImage(image));
      painter.end();
      widgets.save(out + suffix);
    };
    auto press = [&](QString name) {
      auto* b = win.findChild<QPushButton*>(name);
      if (!b || !b->isEnabled() || !b->isVisible()) return false;
      std::cerr << "BUTTON " << name.toStdString() << " visible=" << b->isVisible() << std::endl;
      QTest::mouseClick(b, Qt::LeftButton);
      return true;
    };
    QTimer timer;
    QObject::connect(&timer, &QTimer::timeout, [&] {
      ++tick;
      auto* state = win.findChild<QLabel*>("phase");
      const QString status = state ? state->text() : "plugin missing";
      if (tick % 10 == 0) std::cerr << "STATE " << status.toStdString() << std::endl;
      if (rolling > 0.) {
        using namespace std::chrono;
        const double t = duration<double>(steady_clock::now().time_since_epoch()).count() - rolling;
        if (map) {
          if (phase == 0 && t > 19. && press("fit")) phase = 1;
          if (phase == 1 && t > 22. && press("inspect")) phase = 2;
          auto* info = win.findChild<QLabel*>("coverage");
          if (phase == 2 && t > 23.8 && info && info->text().contains("连通区域")) {
            capture();
            phase = 3;
          }
          if (phase == 3 && t > 24.2 && press("save")) phase = 4;
          if (phase == 4 && status.contains("已保存")) result = 0;
        } else {
          if (phase == 0 && t > 11.9 && press("fit")) phase = 1;
          else if (phase == 1 && t > 12.2 && press("axis")) phase = 2;
          else if (phase == 2) {
            mapClick(.42, .78);
            phase = 3;
          } else if (phase == 3) {
            mapClick(1.06, -1.48);
            phase = 4;
          } else if (phase == 4 && t > 13.3 &&
                     win.findChild<QLabel*>("bearing")->text().contains("参考")) {
            capture(".bearing.png");
            if (press("lock")) phase = 5;
          } else if (phase == 5 && press("pick")) phase = 6;
          else if (phase == 6) {
            mapClick(-.65, -.75);
            phase = 7;
          } else if (phase == 7 && press("preview")) phase = 8;
          else if (phase == 8 && t > 14.9 && status.contains("路线预览")) {
            capture();
            if (press("go")) phase = 9;
          } else if (phase == 9 && t > 16.5 && status.contains("导航中")) {
            capture(".sending.png");
            phase = 10;
          } else if (phase == 10 && status.contains("已锁向") &&
                     win.findChild<QLabel*>("instructions")->text().contains("已到达")) {
            capture(".arrived.png");
            result = 0;
          }
        }
        if (result == 0 || t > 29.0) {
          if (result != 0) capture(".timeout.png");
          timer.stop();
          app.quit();
        }
        return;
      }
      if (qEnvironmentVariableIsSet("SENTRY_TEST_SLALOM")) {
        const QPointF marks[] = {{-3,-2},{3,-1.5},{-3,-.5},{3,.5},{-3,1.5},{3,2}};
        if (phase == 0 && tick > 18 && press("lock")) phase = 1;
        else if (phase == 1 && (!qEnvironmentVariable("SENTRY_TRIAL").isEmpty() || press("slalom"))) phase = 2;
        else if (phase == 2 && press("pick")) phase = 3;
        else if (phase >= 3 && phase <= 8) {
          const auto p = marks[phase++ - 3];
          mapClick(p.x(), p.y());
        } else if (phase == 9 && press("undo")) phase = 10;
        else if (phase == 10 && press("pick")) phase = 11;
        else if (phase == 11) { mapClick(3,2); phase = 12; }
        else if (phase == 12 && press("go")) phase = 13;
        else if (phase >= 13 && status.contains("路线预览") && ++phase > 24) result = 0;
        if (!result || tick > 150) {
          capture();
          timer.stop();
          app.quit();
        }
        return;
      }
      if (tick == 13) press("oblique");
      if (tick == 16) press("nearby");
      if (tick == 18) press("fit");
      if (map && tick == 22 && press("inspect")) phase = -1;
      if (map && phase == -1) {
        auto* info = win.findChild<QLabel*>("coverage");
        if (info && info->text().contains("连通区域")) phase = 1;
      }
      if (tick == 32) capture();
      if (!map && tick > 20) {
        auto* window = win.getRenderWindow();
        if (phase == 0 && press("axis"))
          phase = -1;
        else if (phase == -1) {
          QTest::mouseClick(window, Qt::LeftButton, Qt::NoModifier,
                            QPoint(window->width() * .55, window->height() * .56));
          phase = -2;
        } else if (phase == -2) {
          QTest::mouseClick(window, Qt::LeftButton, Qt::NoModifier,
                            QPoint(window->width() * .37, window->height() * .50));
          phase = -3;
        } else if (phase == -3 && tick > 30 &&
                   win.findChild<QLabel*>("bearing")->text().contains("参考")) {
          std::cerr << "GUIDE " << win.findChild<QLabel*>("bearing")->text().toStdString() << std::endl;
          if (!win.findChild<QLabel*>("bearing")->text().contains("cm")) {
            timer.stop();
            app.quit();
            return;
          }
          capture(".bearing.png");
          phase = -4;
        } else if (phase == -4 && press("lock"))
          phase = 1;
        else if (phase == 1 && press("pick"))
          phase = 2;
        else if (phase == 2) {
          auto* window = win.getRenderWindow();
          QTest::mouseClick(window, Qt::LeftButton, Qt::NoModifier,
                            QPoint(window->width() * .575, window->height() * .48));
          phase = 3;
        } else if (phase == 3 && press(exercise_send ? "preview" : "go"))
          phase = 4;
        else if (phase >= 4 && phase < 20 && status.contains("路线预览") && ++phase > 16) {
          capture();
          if (exercise_send && press("go"))
            phase = 40;
          else if (!exercise_send && press("cancel"))
            phase = 20;
        } else if (phase >= 40 && status.contains("导航中") && ++phase > 46) {
          capture(".sending.png");
          QTest::keyClick(&win, Qt::Key_Escape);
          phase = 20;
        } else if (phase == 20 && status.contains("已定位") && press("locate")) {
          phase = 21;
        } else if (phase == 21 && (status.contains("重新定位") || status.contains("全场定位"))) {
          phase = 22;
        } else if (phase == 22 && status.contains("已定位") && press("lock")) {
          phase = 23;
        } else if (phase == 23 && status.contains("已锁向")) {
          win.findChild<QPushButton*>("cancel")->parentWidget()->hide();
          phase = 24;
        } else if (phase >= 24 && phase < 30) {
          if (++phase == 30) win.findChild<QPushButton*>("cancel")->parentWidget()->show();
        } else if (phase == 30 && status.contains("已定位") &&
                   win.findChild<QPushButton*>("lock")->isEnabled()) {
          std::cerr << "HIDDEN PANEL RELEASED" << std::endl;
          result = 0;
          timer.stop();
          app.quit();
          return;
        }
      }
      if (map && tick > 35 && phase == 1 && press("save")) {
        phase = 2;
      }
      if (map && phase == 2 && status.contains("已保存")) {
        result = 0;
        timer.stop();
        app.quit();
        return;
      }
      if (tick > 115) {
        capture();
        timer.stop();
        app.quit();
      }
    });
    timer.start(100);
    app.exec();
  }
  client->shutdown();
  return result;
}
