#include "controls.hpp"

#include <QApplication>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QJsonArray>
#include <QJsonDocument>
#include <QPainter>
#include <QScrollArea>
#include <QShortcut>
#include <QUuid>
#include <QVBoxLayout>
#include <chrono>
#include <cmath>
#include <geometry_msgs/msg/point.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/render_panel.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include <rviz_common/tool_manager.hpp>
#include <rviz_common/view_controller.hpp>
#include <rviz_common/view_manager.hpp>
#include <rviz_common/viewport_mouse_event.hpp>
#include <rviz_rendering/viewport_projection_finder.hpp>

namespace sentry_real_rviz {
namespace {
double mono() {
  // Session is confined to one Linux host. Same clock as Python time.monotonic.
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
QString number(double n, int decimals = 2) { return QString::number(n, 'f', decimals); }
QString deg(double angle) { return number(angle * 180. / M_PI, 1) + "°"; }
QString xy(double x, double y) { return "X  " + number(x) + "     Y  " + number(y) + " m"; }
QLabel* label(const QString& value = "") {
  auto* w = new QLabel(value);
  w->setWordWrap(true);
  w->setTextFormat(Qt::PlainText);
  w->setTextInteractionFlags(Qt::TextSelectableByMouse);
  return w;
}
QPushButton* button(const char* id, const QString& value) {
  auto* w = new QPushButton(value);
  w->setObjectName(id);
  w->setMinimumHeight(29);
  return w;
}
}  // namespace

Goal::Goal() { shortcut_key_ = 'g'; }
void Goal::onInitialize() {
  setName("导航选点");
  QPixmap icon(32, 32);
  icon.fill(Qt::transparent);
  QPainter p(&icon);
  p.setRenderHint(QPainter::Antialiasing);
  p.setPen(QPen(QColor("#176b9e"), 3));
  p.drawEllipse(QPoint(16, 16), 11, 11);
  p.drawEllipse(QPoint(16, 16), 4, 4);
  for (int i = 0; i < 4; i++) {
    p.drawLine(16, 0, 16, 8);
    p.translate(16, 16);
    p.rotate(90);
    p.translate(-16, -16);
  }
  p.end();
  setIcon(QIcon(icon));
  setCursor(QCursor(Qt::CrossCursor));
}
void Goal::activate() {
  // A perspective click while inspecting a raised floor from the side can
  // otherwise move the XY goal substantially. Keep zoom and the current focus.
  auto* view = context_->getViewManager()->getCurrent();
  if (view && view->getClassId() == "rviz_default_plugins/Orbit")
    view->subProp("Pitch")->setValue(1.5707);
  setStatus("俯视选点，保持已锁定的车身朝向。右键取消选点。");
}
void Goal::measure() {
  step_ = 1;
  Q_EMIT measuring(step_);
  setStatus("按车头期望方向依次点击两个点。右键取消量取。");
}
void Goal::abortMeasure() {
  if (!step_) return;
  step_ = 0;
  Q_EMIT measuring(step_);
}
void Goal::deactivate() { abortMeasure(); }

int Goal::processMouseEvent(rviz_common::ViewportMouseEvent& event) {
  if (event.rightUp()) return Finished;
  if (!event.leftUp()) return 0;
  if (context_->getFixedFrame() != "map") {
    setStatus("请选择 map 固定坐标系");
    return Finished;
  }
  auto* view = context_->getViewManager()->getCurrent();
  if (!view || view->getClassId() != "rviz_default_plugins/Orbit" ||
      view->subProp("Pitch")->getValue().toDouble() < 1.56) {
    setStatus("请使用 Orbit 俯视地图再选点");
    return Finished;
  }
  rviz_rendering::ViewportProjectionFinder finder;
  const auto hit =
      finder.getViewportPointProjectionOnXYPlane(event.panel->getRenderWindow(), event.x, event.y);
  if (hit.first && std::isfinite(hit.second.x) && std::isfinite(hit.second.y)) {
    const QPointF pt(hit.second.x, hit.second.y);
    if (step_ == 1) {
      first_ = pt;
      step_ = 2;
      Q_EMIT measuring(step_);
      setStatus("选择前方第二点。间距越大，读数越稳定。");
      return Render;
    }
    if (step_ == 2) {
      if (std::hypot(pt.x() - first_.x(), pt.y() - first_.y()) < .35) {
        setStatus("两点太近，请把第二点放在至少 0.35 m 之外。");
        return Render;
      }
      abortMeasure();
      setStatus("参考线已量取。手动对齐车头并停稳后锁定。");
      Q_EMIT linePicked(first_.x(), first_.y(), pt.x(), pt.y());
    } else {
      setStatus("请在左侧复核坐标和当前模式。");
      Q_EMIT picked(pt.x(), pt.y());
      if (repeat) return Render;
    }
  }
  return Render | Finished;
}

Controls::Controls(QWidget* parent) : rviz_common::Panel(parent) {
  session_ = qEnvironmentVariable("SENTRY_SESSION");
  mapping_ = qEnvironmentVariable("SENTRY_MODE") == "map";
  drive_ = qEnvironmentVariable("SENTRY_DRIVE") == "1";
  setMinimumWidth(273);
  auto* outer = new QVBoxLayout(this);
  outer->setContentsMargins(6, 6, 6, 6);
  outer->setSpacing(4);
  auto* scroll = new QScrollArea;
  scroll->setWidgetResizable(true);
  scroll->setFrameShape(QFrame::NoFrame);
  scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  scroll->setMinimumHeight(268);
  auto* content = new QWidget();
  scroll->setWidget(content);
  auto* layout = new QVBoxLayout(content);
  layout->setContentsMargins(1, 1, 1, 1);
  layout->setSpacing(3);
  title_ = label(mapping_ ? "手动建图" : drive_ ? "固定朝向导航 · 实车" : "固定朝向导航 · 仅预览");
  const auto brake = qEnvironmentVariable("SENTRY_BRAKE");
  if (!brake.isEmpty() && !mapping_)
    title_->setText(QString("制动标定 %1 m/s · %2").arg(brake, drive_ ? "实车" : "预览"));
  const auto trial = qEnvironmentVariable("SENTRY_TRIAL");
  if (!trial.isEmpty() && !mapping_)
    title_->setText(QString("四标测评 %1 m/s · %2").arg(trial, drive_ ? "实车" : "预览"));
  title_->setStyleSheet(drive_ ? "font-weight:600;color:#ab3b13" : "font-weight:600");
  auto* header = new QHBoxLayout();
  header->addWidget(title_, 1);
  auto* fit_button = button("fit", "全图");
  header->addWidget(fit_button);
  connect(fit_button, &QPushButton::clicked, this, &Controls::fit);
  nearby_ = button("nearby", "车旁");
  nearby_->setEnabled(false);
  nearby_->setToolTip("以当前车体为中心俯视局部，方便检查窄口和量取轴线。");
  header->addWidget(nearby_);
  connect(nearby_, &QPushButton::clicked, this, [this] {
    auto* view = getDisplayContext()->getViewManager()->getCurrent();
    const auto p = data_["pose"].toArray();
    if (!online_ || p.size() != 4 || !view || view->getClassId() != "rviz_default_plugins/Orbit")
      return;
    auto* focal = view->subProp("Focal Point");
    focal->subProp("X")->setValue(p[0].toDouble());
    focal->subProp("Y")->setValue(p[1].toDouble());
    focal->subProp("Z")->setValue(0.);
    view->subProp("Pitch")->setValue(1.5707);
    view->subProp("Distance")->setValue(5.2);
    fitted_ = true;
  });
  auto* oblique = button("oblique", "立体");
  for (auto* b : {fit_button, nearby_, oblique})
    b->setFixedWidth(std::max(48, b->fontMetrics().horizontalAdvance(b->text()) + 16));
  oblique->setToolTip("切换到斜视图检查点云。全图和选点返回俯视。");
  header->addWidget(oblique);
  connect(oblique, &QPushButton::clicked, this, [this] {
    auto* view = getDisplayContext()->getViewManager()->getCurrent();
    if (view && view->getClassId() == "rviz_default_plugins/Orbit")
      view->subProp("Pitch")->setValue(.78);
  });
  outer->addLayout(header);
  state_ = label("等待传感器");
  state_->setObjectName("phase");
  state_->setStyleSheet("font-size:16px;font-weight:600;");
  outer->addWidget(state_);
  message_ = label("请保持静止，等待雷达和 IMU 初始化。");
  message_->setObjectName("instructions");
  outer->addWidget(message_);
  outer->addWidget(scroll, 1);
  input_ = label();
  position_ = label();
  angles_ = label();
  accuracy_ = label();
  mechanical_ = label();
  auto* box = new QGroupBox("传感器与定位");
  auto* rows = new QVBoxLayout(box);
  rows->setSpacing(1);
  rows->setContentsMargins(7, 1, 5, 4);
  rows->addWidget(input_);
  rows->addWidget(position_);
  rows->addWidget(angles_);
  rows->addWidget(accuracy_);
  rows->addWidget(mechanical_);
  layout->addWidget(box);

  if (mapping_) {
    inspect_ = button("inspect", "检查地面覆盖");
    layout->addWidget(inspect_);
    coverage_ = label("停车检查覆盖。橙点标出轨迹上净空不足或仍需补扫的位置。");
    coverage_->setObjectName("coverage");
    layout->addWidget(coverage_);
    connect(inspect_, &QPushButton::clicked, this, [this] {
      send("inspect");
      inspect_->setEnabled(false);
    });
    save_ = button("save", "结束采集并保存地图");
    outer->addWidget(save_);
    connect(save_, &QPushButton::clicked, this, [this] {
      send("save");
      save_->setEnabled(false);
    });
  } else {
    gate_ = label();
    goal_ = label("未选择目标");
    reference_ = label();
    auto* row = new QHBoxLayout;
    lock_ = button("lock", "锁定当前朝向");
    retry_ = button("locate", "重新定位");
    axis_ = button("axis", "量朝向");
    axis_->setToolTip("沿通道中心线从近到远选两点，显示车头角差和车体中心偏距。仅作手控参考。");
    reference_->setObjectName("bearing");
    row->addWidget(axis_);
    row->addWidget(lock_);
    row->addWidget(retry_);
    layout->addLayout(row);
    layout->addWidget(reference_);
    auto* dest = new QGroupBox("地图目标");
    auto* area = new QVBoxLayout(dest);
    area->setSpacing(2);
    area->setContentsMargins(6, 2, 6, 4);
    auto* slalom = new QHBoxLayout;
    course_ = button("slalom", "四标绕行");
    course_->setCheckable(true);
    course_->setChecked(!trial.isEmpty());
    course_->setToolTip("按 G，连续点起点、标志物 1 至 4 的中心、终点。再次点击退出绕行模式。");
    undo_ = button("undo", "撤销");
    radius_ = new QDoubleSpinBox;
    radius_->setDecimals(0);
    radius_->setRange(1, 40);
    radius_->setValue(10);
    radius_->setSuffix(" cm");
    radius_->setPrefix("半径 ");
    radius_->setToolTip("四个标志物中最大的外接圆半径，方形取对角线的一半");
    slalom->addWidget(course_);
    slalom->addWidget(undo_);
    slalom->addWidget(radius_);
    area->addLayout(slalom);
    area->addWidget(goal_);
    connect(course_, &QPushButton::toggled, this, [this] {
      clearTarget();
      marks_ = {};
      courseChanged();
    });
    connect(undo_, &QPushButton::clicked, this, [this] {
      if (!marks_.isEmpty()) marks_.removeLast();
      courseChanged();
    });
    connect(radius_, qOverload<double>(&QDoubleSpinBox::valueChanged), this,
            [this] { courseChanged(); });
    auto* actions = new QHBoxLayout;
    pick_ = button("pick", "选点  G");
    go_ = button("go", drive_ ? "发送目标" : "预览路径");
    actions->addWidget(pick_);
    if (drive_) {
      preview_ = button("preview", "预览路径");
      preview_->setToolTip("只计算当前备选路线，保留选点。实际发送时重新检查。");
      connect(preview_, &QPushButton::clicked, this, [this] {
        if (!online_ || (!selected_ && !(course_->isChecked() && marks_.size() == 6)) || mono() - last_ > .35) return;
        publish(action_, request("preview"));
      });
      actions->addWidget(preview_);
    }
    actions->addWidget(go_);
    area->addLayout(actions);
    layout->addWidget(dest);
    layout->addWidget(gate_);
    gate_->setVisible(drive_);
    stop_ = button("cancel", "停止并解锁    Esc");
    stop_->setStyleSheet("color:#aa2d20;font-weight:600;");
    outer->addWidget(stop_);
    connect(axis_, &QPushButton::clicked, this, [this] {
      if (!tool_) return;
      if (bearing_ || measuring_) {
        clearBearing();
        render();
        return;
      }
      getDisplayContext()->getToolManager()->setCurrentTool(tool_);
      tool_->measure();
      render();
    });
    connect(lock_, &QPushButton::clicked, this, [this] { send("lock"); });
    connect(retry_, &QPushButton::clicked, this, [this] { send("locate"); });
    connect(pick_, &QPushButton::clicked, this, [this] {
      if (tool_) getDisplayContext()->getToolManager()->setCurrentTool(tool_);
    });
    connect(go_, &QPushButton::clicked, this, &Controls::commit);
    connect(stop_, &QPushButton::clicked, this, [this] { send("cancel"); });
    auto* escape = new QShortcut(QKeySequence(Qt::Key_Escape), this);
    escape->setContext(Qt::ApplicationShortcut);
    connect(escape, &QShortcut::activated, stop_, &QPushButton::click);
  }
  layout->addStretch();
  render();
}

Controls::~Controls() {
  timer_.stop();
  if (action_ && rclcpp::ok() && !mapping_) {
    try {
      send("cancel");
    } catch (const std::exception&) {
    }
  }
}

void Controls::onInitialize() {
  auto node = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
  action_ = node->create_publisher<String>("/sentry_real/action", 5);
  heartbeat_ = node->create_publisher<String>("/sentry_real/panel", 1);
  target_ = node->create_publisher<Marker>("/sentry_real/selected", 32);
  status_ =
      node->create_subscription<String>("/sentry_real/status", 1, [this](String::ConstSharedPtr m) {
        auto d = QJsonDocument::fromJson(QByteArray::fromStdString(m->data)).object();
        if (session_.size() != 32 || d["session"].toString() != session_) return;
        QMetaObject::invokeMethod(
            this,
            [this, d] {
              const double stamp = d["sent"].toDouble();
              if (stamp <= last_ || mono() - stamp > .60 || mono() < stamp ||
                  d["drive"].toBool() != drive_ || (d["mode"].toString() == "map") != mapping_)
                return;
              data_ = d;
              last_ = stamp;
            },
            Qt::QueuedConnection);
      });
  connect(&timer_, &QTimer::timeout, this, &Controls::pump);
  timer_.start(80);
}

void Controls::publish(const rclcpp::Publisher<String>::SharedPtr& pub, QJsonObject d) {
  if (!pub || session_.size() != 32 || !rclcpp::ok()) return;
  d["sent"] = mono();
  d["session"] = session_;
  String m;
  m.data = QJsonDocument(d).toJson(QJsonDocument::Compact).toStdString();
  pub->publish(m);
}
void Controls::pump() {
  if (!mapping_ && !tool_) {
    auto* mgr = getDisplayContext()->getToolManager();
    for (int i = 0; i < mgr->numTools(); ++i)
      if (auto* tool = qobject_cast<Goal*>(mgr->getTool(i))) {
        tool_ = tool;
        connect(tool, &Goal::picked, this, &Controls::choose);
        connect(tool, &Goal::measuring, this, [this](int step) { measuring_ = step; });
        connect(tool, &Goal::linePicked, this, &Controls::direction);
        break;
      }
  }
  // Hiding the control dock or minimizing RViz must not leave a vehicle
  // moving with no visible stop control. Reopening requires a new lock.
  if (!mapping_ && (!isVisible() || window()->isMinimized())) {
    if (online_) send("cancel");
    online_ = false;
    token_.clear();
    clearTarget();
    return;
  }
  online_ = mono() - last_ < .50;
  if (!online_) {
    clearBearing();
    token_.clear();
    clearTarget();
  }
  // A blocked Qt event loop also stops renewing the motion lease.
  publish(heartbeat_, {{"token", token_}});
  render();
}

void Controls::fit() {
  const auto bounds = data_["bounds"].toArray();
  if (!online_ || bounds.size() != 4) return;
  auto* view = getDisplayContext()->getViewManager()->getCurrent();
  if (!view || view->getClassId() != "rviz_default_plugins/Orbit") return;
  auto* focal = view->subProp("Focal Point");
  focal->subProp("X")->setValue(bounds[0].toDouble());
  focal->subProp("Y")->setValue(bounds[1].toDouble());
  focal->subProp("Z")->setValue(0.);
  view->subProp("Yaw")->setValue(3.14);
  view->subProp("Pitch")->setValue(1.5707);
  auto* panel = getDisplayContext()->getViewManager()->getRenderPanel();
  const double aspect = panel ? double(panel->width()) / std::max(1, panel->height()) : 1.;
  const double span = std::max(bounds[2].toDouble(), bounds[3].toDouble() / std::max(.35, aspect));
  view->subProp("Distance")->setValue(std::max(4., 1.37 * span));
  fitted_ = true;
}

void Controls::render() {
  if (!online_) {
    nearby_->setEnabled(false);
    if (!mapping_) {
      goal_->setText("等待连接");
      gate_->clear();
      reference_->clear();
    }
    state_->setText("等待连接");
    message_->setText("等待导航节点，运动输出未授权。");
    for (auto* w : {position_, angles_, accuracy_, mechanical_, input_}) w->clear();
    if (mapping_) {
      save_->setEnabled(false);
      inspect_->setEnabled(false);
    } else
      for (auto* w : {lock_, retry_, pick_, go_, axis_}) w->setEnabled(false);
    if (preview_) preview_->setEnabled(false);
    if (course_) {
      course_->setEnabled(false);
      undo_->setEnabled(false);
      radius_->setEnabled(false);
    }
    return;
  }
  if (!fitted_) fit();
  auto& s = data_;
  state_->setText(s["stage"].toString() + "   /   " + s["name"].toString());
  message_->setText(s["note"].toString());
  input_->setText(s["sensors"].toString() +
                  (s["age"].isDouble() ? "   " + number(s["age"].toDouble() * 1000, 0) + " ms" : ""));
  auto pose = s["pose"].toArray();
  bool valid = pose.size() == 4;
  nearby_->setEnabled(valid);
  position_->setText(valid ? xy(pose[0].toDouble(), pose[1].toDouble()) : "坐标待确认");
  angles_->setText(valid ? "底盘  " + deg(pose[2].toDouble()) + "     云台  " + deg(pose[3].toDouble())
                         : "朝向待确认");
  mechanical_->setText(s["yaw_mount"].toString() == "locked" ? "假定云台与底盘零位锁定"
                                                             : "云台编码器反馈");
  if (mapping_) {
    accuracy_->setText(QString("%1 帧     %2 个体素").arg(s["scans"].toInt()).arg(s["voxels"].toInt()));
    const bool ready = s["scans"].toInt() >= 12 && !s["saved"].toBool() && !s["saving"].toBool() &&
                       !s["inspecting"].toBool();
    save_->setEnabled(ready);
    inspect_->setEnabled(ready);
    auto cov = s["coverage"].toObject();
    if (s["inspecting"].toBool())
      coverage_->setText("正在检查轨迹与整车周边的地面支撑…");
    else if (!cov.isEmpty())
      coverage_->setText(QString("第 %1 帧检查   连通区域约 %2 m²\n轨迹净空充足 %3%   橙点请复核或补扫")
                             .arg(cov["checked_frames"].toInt())
                             .arg(number(cov["largest_m2"].toDouble(), 1))
                             .arg(number(cov["track_clear_fraction"].toDouble() * 100., 0)));
    return;
  }
  accuracy_->setText("匹配  " + number(s["quality"].toDouble()) + "    内点  " +
                     number(100 * s["inliers"].toDouble(), 0) + "%    " +
                     s["backend"].toString().toUpper());
  accuracy_->setToolTip(s["reason"].toString() + " " + s["fallback"].toString());
  const auto active = s["token"].toString();
  if (!active.isEmpty() && active == token_) ack_ = true;
  if (active.isEmpty() && !token_.isEmpty() && (ack_ || mono() - issued_ > .8)) token_.clear();
  const bool locked = s["locked"].isDouble() && valid;
  if (!locked) clearTarget();
  const bool idle = active.isEmpty() && token_.isEmpty();
  if (!valid) clearBearing();
  axis_->setEnabled(valid && idle && (!locked || bearing_) && tool_ &&
                    getDisplayContext()->getFixedFrame() == "map");
  axis_->setText(measuring_ ? "取消量取" : bearing_ ? "清除参考" : "量朝向");
  lock_->setEnabled(idle && valid && !locked && !measuring_ && s["still"].toBool());
  retry_->setEnabled(idle);
  pick_->setEnabled(locked && idle && tool_ && getDisplayContext()->getFixedFrame() == "map");
  const bool slalom = course_->isChecked();
  const bool picking = pick_->isEnabled();
  course_->setEnabled(qEnvironmentVariable("SENTRY_BRAKE").isEmpty() && qEnvironmentVariable("SENTRY_TRIAL").isEmpty() && (picking || (slalom && idle)));
  undo_->setVisible(slalom);
  radius_->setVisible(slalom);
  undo_->setEnabled(picking && !marks_.isEmpty());
  radius_->setEnabled(picking);
  if (tool_) tool_->repeat = slalom && picking && marks_.size() < 6;
  if (slalom && marks_.size() == 6) pick_->setEnabled(false);
  const bool can_plan = picking && (slalom ? marks_.size() == 6 : selected_) && s["still"].toBool();
  if (preview_) preview_->setEnabled(can_plan);
  go_->setEnabled(can_plan && s["ready"].toBool());
  reference_->setText(locked ? "锁定  " + deg(s["locked"].toDouble()) + "    指令  " +
                                   number(s["speed"].toDouble()) + " m/s"
                             : "手动扫描转角  " + number(s["sweep"].toDouble(), 0) + "°");
  if (measuring_)
    reference_->setText(measuring_ == 1 ? "请在通道方向线上点第一点" : "请点车头希望朝向的第二点");
  else if (bearing_ && valid) {
    const double error = std::remainder(*bearing_ - pose[2].toDouble(), 2. * M_PI);
    const double offset = std::cos(*bearing_) * (pose[1].toDouble() - axis_origin_.y()) -
                          std::sin(*bearing_) * (pose[0].toDouble() - axis_origin_.x());
    const auto side = std::abs(error) < .00087 ? QString("角差 <0.1°")
                                             : (error > 0 ? "左调 " : "右调 ") + deg(std::abs(error));
    const auto cross = std::abs(offset) < .005 ? QString("线距 <1 cm")
                                               : (offset > 0 ? "线左 " : "线右 ") +
                                                     number(100 * std::abs(offset), 0) + " cm";
    if (locked)
      reference_->setText("锁 " + deg(s["locked"].toDouble()) + "   " + cross + "   指令 " +
                          number(s["speed"].toDouble()) + " m/s");
    else
      reference_->setText("参考 " + deg(*bearing_) + "   " + side + "   " + cross);
    reference_->setToolTip("左右按第一点到第二点判断。偏距为车体中心到手选直线的估计值。");
  }
  const bool limited = s["limited"].toBool();
  gate_->setVisible(drive_ || limited);
  QString hint;
  if (drive_) {
    hint = active.isEmpty() ? "速度话题已就绪，等待发送目标" : s["gate"].toString();
    if (!s["ready"].toBool()) hint = "请检查底盘订阅和速度发布冲突";
  }
  if (limited)
    hint = drive_ ? "红弧侧禁行 · " + hint : "红色断弧内低处视野不足，禁止向该侧平移";
  gate_->setToolTip(limited ? "低处回波不足。实际平移会持续复查行进方向和车身两侧。" : "");
  gate_->setText(hint);
  const auto pt = s["goal"].toArray();
  if (slalom) {
    const QStringList steps{"起点", "标志物 1", "标志物 2", "标志物 3", "标志物 4", "终点"};
    goal_->setText(marks_.size() == 6 ? "6/6  已选齐 · 请核对绕行方向和半径"
                                      : QString("%1/6  按 G 选%2中心").arg(marks_.size()).arg(steps[marks_.size()]));
  } else if (!selected_ && pt.size() == 2)
    goal_->setText(xy(pt[0].toDouble(), pt[1].toDouble()));
  else if (!selected_)
    goal_->setText("单击选点后确认发送");
}

void Controls::clearBearing() {
  if (tool_ && measuring_) tool_->abortMeasure();
  if (!bearing_) return;
  bearing_.reset();
  if (!target_ || !rclcpp::ok()) return;
  Marker m;
  m.header.frame_id = "map";
  m.ns = "bearing";
  m.action = Marker::DELETE;
  target_->publish(m);
}

void Controls::direction(double x1, double y1, double x2, double y2) {
  if (!online_ || !axis_ || !axis_->isEnabled() || !target_) return;
  bearing_ = std::atan2(y2 - y1, x2 - x1);
  axis_origin_ = QPointF(x1, y1);
  Marker m;
  m.header.frame_id = "map";
  m.ns = "bearing";
  m.type = Marker::ARROW;
  m.action = Marker::ADD;
  m.pose.orientation.w = 1.;
  m.scale.x = .034;
  m.scale.y = .12;
  m.scale.z = .17;
  m.color.r = .80;
  m.color.g = .16;
  m.color.b = .66;
  m.color.a = 1.;
  geometry_msgs::msg::Point p;
  p.x = x1;
  p.y = y1;
  p.z = .39;
  m.points.push_back(p);
  p.x = x2;
  p.y = y2;
  m.points.push_back(p);
  target_->publish(m);
  render();
}

void Controls::clearTarget() {
  if (selected_) showTarget(false);
  selected_ = false;
}

void Controls::choose(double x, double y) {
  if (!online_ || !pick_ || !pick_->isEnabled()) return;
  if (course_->isChecked()) {
    if (marks_.size() < 6) marks_.append(QJsonArray{x, y});
    courseChanged();
    return;
  }
  if (data_["stage"].toString() == "路线预览") send("clear_preview");
  x_ = x;
  y_ = y;
  selected_ = true;
  goal_->setText(xy(x_, y_));
  showTarget(true);
  render();
}

void Controls::courseChanged() {
  if (online_ && data_["stage"].toString() == "路线预览") send("clear_preview");
  if (target_ && rclcpp::ok()) {
    for (int i = 0; i < 6; ++i) {
      Marker m;
      m.header.frame_id = "map";
      m.ns = "slalom";
      m.id = i;
      m.type = Marker::CYLINDER;
      m.pose.orientation.w = 1.;
      m.action = i < marks_.size() ? Marker::ADD : Marker::DELETE;
      if (i < marks_.size()) {
        const auto xy = marks_[i].toArray();
        m.pose.position.x = xy[0].toDouble();
        m.pose.position.y = xy[1].toDouble();
      }
      m.pose.position.z = .12;
      m.scale.x = m.scale.y = i == 0 || i == 5 ? .25 : radius_->value() * .02;
      m.scale.z = .24;
      m.color.r = .1;
      m.color.g = i == 0 || i == 5 ? .85 : .35;
      m.color.b = .88;
      m.color.a = .95;
      target_->publish(m);
      m.id += 6;
      m.type = Marker::TEXT_VIEW_FACING;
      m.text = i == 0 ? "S" : i == 5 ? "F" : std::to_string(i);
      m.pose.position.z = .32;
      m.scale.z = .20;
      m.color.r = m.color.g = m.color.b = 1.;
      target_->publish(m);
    }
  }
  render();
}

QJsonObject Controls::request(const QString& op) const {
  QJsonObject obj{{"op", op}, {"xy", QJsonArray{x_, y_}}};
  if (course_->isChecked()) {
    obj["slalom"] = marks_;
    obj["radius"] = radius_->value() / 100.;
    obj["xy"] = marks_.last().toArray();
  }
  return obj;
}

void Controls::showTarget(bool visible) {
  if (!target_ || !rclcpp::ok()) return;
  Marker m;
  m.header.frame_id = "map";
  m.ns = "pending";
  m.action = visible ? Marker::ADD : Marker::DELETE;
  m.type = Marker::CYLINDER;
  m.pose.orientation.w = 1.;
  m.pose.position.x = x_;
  m.pose.position.y = y_;
  m.pose.position.z = .16;
  m.scale.x = m.scale.y = .25;
  m.scale.z = .32;
  m.color.r = 1.;
  m.color.g = .48;
  m.color.a = .92;
  target_->publish(m);
}
void Controls::commit() {
  if (!online_ || (!selected_ && !(course_->isChecked() && marks_.size() == 6)) || !go_->isEnabled() || mono() - last_ > .35) return;
  if (!drive_) {
    publish(action_, request("preview"));
    clearTarget();
    render();
    return;
  }
  token_ = QUuid::createUuid().toString(QUuid::Id128);
  issued_ = mono();
  ack_ = false;
  auto obj = request("goal");
  obj["token"] = token_;
  publish(action_, obj);
  clearTarget();
  pump();
}
void Controls::send(const QString& op) {
  if (op == "cancel" || op == "locate") {
    clearBearing();
    token_.clear();
    clearTarget();
  }
  publish(action_, {{"op", op}});
}
}  // namespace sentry_real_rviz
PLUGINLIB_EXPORT_CLASS(sentry_real_rviz::Controls, rviz_common::Panel)
PLUGINLIB_EXPORT_CLASS(sentry_real_rviz::Goal, rviz_common::Tool)
