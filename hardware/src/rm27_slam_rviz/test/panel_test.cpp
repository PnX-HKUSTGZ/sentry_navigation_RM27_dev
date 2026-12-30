#include "../src/panel.hpp"

#include <QApplication>
#include <QJsonArray>
#include <QPixmap>
#include <iostream>

int main(int argc, char** argv) {
  QApplication application(argc, argv);
  rm27_slam_rviz::Survey panel;
  panel.resize(330, 780);
  auto* phase = panel.findChild<QLabel*>("phase");
  auto* result = panel.findChild<QLabel*>("result");
  auto* coverage = panel.findChild<QLabel*>("coverage");
  auto* button = panel.findChild<QPushButton*>("finish");
  if (!phase || !result || !button || !coverage || button->isEnabled())
    return 1;
  QJsonObject s{{"mode", "field"},   {"name", "practice_01"},
                {"phase", "nearby"}, {"target", 1},
                {"can_save", true},  {"keys", 187},
                {"scans", 1044},     {"duration", 104.4},
                {"path_m", 24.3},    {"home_m", .17},
                {"area", 75.2},      {"sweep_deg", 212.},
                {"stations", 9},     {"pose", QJsonArray{.15, .07, .08, .71}},
                {"fresh", true}};
  panel.display(s);
  if (!phase->text().contains("接近") || button->isEnabled()) return 2;
  s["phase"] = "checking";
  panel.display(s);
  if (!phase->text().contains("核验")) return 3;
  s["phase"] = "rejected";
  panel.display(s);
  if (!phase->text().contains("未通过")) return 4;
  s["phase"] = "confirmed";
  s["confirmed_home"] = true;
  s["still"] = true;
  s["sweep_deg"] = 356.;
  s["accepted"] = 2;
  s["match"] = QJsonObject{{"source", 1},
                           {"revisit", 9},
                           {"overlap", .928},
                           {"plane_rmse_m", .0119}};
  panel.display(s);
  if (!phase->text().contains("起点") || !button->isEnabled() ||
      !result->text().contains("11.9"))
    return 5;
  s["coverage"] = QJsonObject{{"checked_frames", 180},
                              {"track_clear_fraction", .813},
                              {"largest_m2", 25.3}};
  panel.display(s);
  if (coverage->isHidden() || !coverage->text().contains("粉叉") ||
      !coverage->text().contains("81.3%"))
    return 13;
  s["coverage"] = QJsonObject{{"checked_frames", 187},
                              {"track_clear_fraction", 1.},
                              {"largest_m2", 25.7}};
  panel.display(s);
  if (coverage->text().contains("粉叉") || !coverage->text().contains("100.0%"))
    return 14;
  if (argc > 1) {
    panel.setAttribute(Qt::WA_DontShowOnScreen);
    panel.show();
    application.processEvents();
    if (!panel.grab().save(argv[1])) return 6;
  }
  s["phase"] = "stale";
  s["fresh"] = false;
  panel.display(s);
  if (button->isEnabled() || !phase->text().contains("中断")) return 7;
  s["mode"] = "practice";
  s["can_save"] = false;
  panel.display(s);
  if (!button->isHidden() || !coverage->isHidden()) return 8;
  s["mode"] = "field";
  s["phase"] = "saved";
  s["accepted"] = 0;
  panel.display(s);
  if (!phase->text().contains("暂无回环") || button->isEnabled()) return 10;
  s["phase"] = "fault";
  panel.display(s);
  if (!phase->text().contains("停止") || button->isEnabled()) return 11;
  s["mode"] = "fixture";
  s["phase"] = "confirmed";
  s["fresh"] = true;
  panel.display(s);
  if (!button->isHidden() || button->isEnabled()) return 12;
  panel.display({});
  if (button->isEnabled() || phase->text().contains("确认")) return 9;
  std::cout << "Survey panel OK\n";
}
