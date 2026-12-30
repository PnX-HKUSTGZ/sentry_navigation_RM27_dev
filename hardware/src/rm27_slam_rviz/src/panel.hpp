#pragma once

#include <QJsonObject>
#include <QLabel>
#include <QProgressBar>
#include <QPushButton>
#include <QTimer>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace rm27_slam_rviz {
class Survey : public rviz_common::Panel {
  Q_OBJECT
 public:
  explicit Survey(QWidget* parent = nullptr);
  void onInitialize() override;
  void display(const QJsonObject& state);

 private:
  using Trigger = std_srvs::srv::Trigger;
  using String = std_msgs::msg::String;
  enum class View { Free, Track, Map, Pivot, Oblique };
  void changeView(View next);
  void center();
  bool eventFilter(QObject* object, QEvent* event) override;
  void save();
  void refresh();

  rclcpp::Subscription<String>::SharedPtr status_;
  rclcpp::Client<Trigger>::SharedPtr finish_;
  QString session_;
  QJsonObject state_;
  QTimer timer_;
  double received_ = -1., clicked_ = -1.;
  bool pending_ = false;
  View view_ = View::Track;
  double feedback_until_ = -1.;
  QLabel *mode_, *name_, *phase_, *hint_, *stats_, *pose_, *result_, *legend_,
      *operation_, *angle_, *coverage_;
  QProgressBar* progress_;
  QPushButton *save_, *track_, *near_, *overview_, *oblique_;
};
}  // namespace rm27_slam_rviz
