#pragma once
#include <QJsonObject>
#include <QJsonArray>
#include <QDoubleSpinBox>
#include <QLabel>
#include <QPointF>
#include <QPointer>
#include <QPushButton>
#include <QTimer>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>
#include <rviz_common/tool.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker.hpp>

namespace sentry_real_rviz {
using String = std_msgs::msg::String;
using Marker = visualization_msgs::msg::Marker;

class Goal : public rviz_common::Tool {
  Q_OBJECT
 public:
  Goal();
  void onInitialize() override;
  void activate() override;
  void deactivate() override;
  void measure();
  bool repeat = false;
  void abortMeasure();
  int processMouseEvent(rviz_common::ViewportMouseEvent&) override;
 Q_SIGNALS:
  void picked(double x, double y);
  void measuring(int step);
  void linePicked(double x1, double y1, double x2, double y2);

 private:
  int step_ = 0;
  QPointF first_;
};

class Controls : public rviz_common::Panel {
  Q_OBJECT
 public:
  explicit Controls(QWidget* parent = nullptr);
  ~Controls() override;
  void onInitialize() override;

 private:
  void pump();
  void render();
  void fit();
  bool fitted_ = false;
  QLabel* coverage_ = nullptr;
  QPushButton* inspect_ = nullptr;
  void choose(double x, double y);
  void clearTarget();
  void commit();
  void courseChanged();
  QJsonObject request(const QString& op) const;
  QPushButton *course_ = nullptr, *undo_ = nullptr;
  QDoubleSpinBox* radius_ = nullptr;
  QJsonArray marks_;
  void send(const QString& op);
  void publish(const rclcpp::Publisher<String>::SharedPtr& pub, QJsonObject fields);
  void showTarget(bool visible);
  void clearBearing();
  void direction(double x1, double y1, double x2, double y2);
  std::optional<double> bearing_;
  QPointF axis_origin_;
  QPushButton* nearby_ = nullptr;
  int measuring_ = 0;
  QPushButton* axis_ = nullptr;
  QPushButton* preview_ = nullptr;
  QPointer<Goal> tool_;
  QString session_, token_;
  bool mapping_ = false, drive_ = false, selected_ = false, ack_ = false, online_ = false;
  double x_ = 0., y_ = 0., last_ = -1., issued_ = -1.;
  QJsonObject data_;
  QTimer timer_;
  QLabel *title_, *state_, *message_, *input_, *position_, *angles_, *accuracy_, *mechanical_,
      *goal_ = nullptr, *gate_ = nullptr, *reference_ = nullptr;
  QPushButton *save_ = nullptr, *retry_ = nullptr, *lock_ = nullptr, *pick_ = nullptr, *go_ = nullptr,
              *stop_ = nullptr;
  rclcpp::Publisher<String>::SharedPtr action_, heartbeat_;
  rclcpp::Publisher<Marker>::SharedPtr target_;
  rclcpp::Subscription<String>::SharedPtr status_;
};
}  // namespace sentry_real_rviz
