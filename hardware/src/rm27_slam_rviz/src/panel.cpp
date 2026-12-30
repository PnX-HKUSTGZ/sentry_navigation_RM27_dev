#include "panel.hpp"

#include <QCheckBox>
#include <QEvent>
#include <QHBoxLayout>
#include <QJsonArray>
#include <QJsonDocument>
#include <QPointer>
#include <QScrollArea>
#include <QVBoxLayout>
#include <chrono>
#include <cmath>
#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/display_group.hpp>
#include <rviz_common/render_panel.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include <rviz_common/view_controller.hpp>
#include <rviz_common/view_manager.hpp>

namespace rm27_slam_rviz {
namespace {
double now() {
  return std::chrono::duration<double>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}
QString value(double x, int n = 2) { return QString::number(x, 'f', n); }
QLabel* text(const char* id, const QString& css = "") {
  auto* label = new QLabel;
  label->setObjectName(id);
  label->setWordWrap(true);
  label->setTextFormat(Qt::PlainText);
  label->setStyleSheet(css);
  return label;
}
QPushButton* button(const QString& name) {
  auto* w = new QPushButton(name);
  w->setMinimumHeight(30);
  return w;
}
}  // namespace

Survey::Survey(QWidget* parent) : rviz_common::Panel(parent) {
  setMinimumWidth(310);
  auto* column = new QVBoxLayout(this);
  column->setContentsMargins(9, 9, 9, 8);
  column->setSpacing(7);
  auto* heading = new QHBoxLayout;
  auto* title = text("title", "font-weight:600;font-size:16px;color:#15314b");
  title->setText("手控建图");
  heading->addWidget(title, 1);
  mode_ = text(
      "mode", "color:#115e64;background:#d6eeec;border-radius:4px;padding:4px");
  heading->addWidget(mode_);
  column->addLayout(heading);
  name_ = text("name", "font-size:12px;color:#425365;");
  column->addWidget(name_);
  phase_ = text("phase");
  column->addWidget(phase_);
  hint_ = text("hint", "font-size:14px;");
  hint_->setMinimumHeight(42);
  column->addWidget(hint_);
  angle_ = text("sweep");
  column->addWidget(angle_);
  progress_ = new QProgressBar;
  progress_->setRange(0, 360);
  progress_->setFixedHeight(7);
  progress_->setTextVisible(false);
  progress_->setStyleSheet(
      "QProgressBar {background:#c5cfd9;border:0;border-radius:3px}"
      "QProgressBar::chunk {background:#058694;border-radius:3px}");
  column->addWidget(progress_);

  auto* views = new QHBoxLayout;
  auto makeView = [this, views](const QString& label, View next) {
    auto* b = button(label);
    b->setCheckable(true);
    b->setChecked(view_ == next);
    b->setMinimumWidth(50);
    b->setStyleSheet(
        "QPushButton:checked{background:#106e78;color:white;border-radius:"
        "4px}");
    connect(b, &QPushButton::clicked, this, [this, next] { changeView(next); });
    views->addWidget(b);
    return b;
  };
  track_ = makeView("轨迹", View::Track);
  overview_ = makeView("全图", View::Map);
  near_ = makeView("车旁", View::Pivot);
  oblique_ = makeView("立体", View::Oblique);
  column->addLayout(views);
  auto* layers = new QHBoxLayout;
  auto layer = [this, layers](const QString& label, const QString& id) {
    auto* box = new QCheckBox(label);
    box->setChecked(true);
    layers->addWidget(box);
    connect(box, &QCheckBox::toggled, this, [this, id](bool visible) {
      auto* context = getDisplayContext();
      if (!context) return;
      auto* group = context->getRootDisplayGroup();
      for (int i = 0; i < group->numDisplays(); ++i) {
        auto* display = group->getDisplayAt(i);
        if (display && display->getName() == id) display->setEnabled(visible);
      }
    });
  };
  layer("地面", "Ground preview");
  layer("点云", "Accumulated returns");
  layer("当前帧", "Current scan");
  layer("测站", "Stations and loops");
  column->addLayout(layers);
  auto* scroll = new QScrollArea;
  scroll->setFrameShape(QFrame::NoFrame);
  scroll->setWidgetResizable(true);
  scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  auto* inner = new QWidget;
  auto* rows = new QVBoxLayout(inner);
  rows->setContentsMargins(1, 0, 1, 1);
  rows->setSpacing(7);
  auto section = [rows](const QString& name, const char* id) {
    auto* h = text("section", "font-size:13px;color:#36576c;font-weight:600;");
    h->setText(name);
    rows->addWidget(h);
    auto* body = text(id, "font-size:13px;color:#1f3547;");
    rows->addWidget(body);
    return body;
  };
  result_ = section("回环核验", "result");
  coverage_ = text("coverage", "font-size:13px;color:#36576c;");
  rows->addWidget(coverage_);
  stats_ = section("采集进度", "stats");
  pose_ = section("雷达偏航中心", "pose");
  legend_ = section("地图标记", "legend");
  legend_->setText(
      "青圈  旋转站     黄线  待核验\n绿圈  已确认     红圈  未通过\n白点  "
      "当前扫描   橙箭头  雷达朝向\n点云由青到浅黄，表示高度由低到高");
  rows->addStretch(1);
  scroll->setWidget(inner);
  column->addWidget(scroll, 1);
  operation_ = text("operation", "font-size:12px;color:#475d70;");
  column->addWidget(operation_);
  save_ = button("结束采集并保存地图");
  save_->setObjectName("finish");
  save_->setMinimumHeight(37);
  save_->setStyleSheet(
      "QPushButton:enabled {color:white;background:#106e78;border:0;"
      "border-radius:4px;font-weight:bold;} QPushButton:pressed "
      "{background:#155266;}");
  connect(save_, &QPushButton::clicked, this, &Survey::save);
  column->addWidget(save_);
  display({});
}

void Survey::onInitialize() {
  session_ = qEnvironmentVariable("SLAM_SESSION");
  if (auto* panel = getDisplayContext()->getViewManager()->getRenderPanel())
    panel->installEventFilter(this);
  auto node =
      getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
  const auto qos = rclcpp::QoS(1).transient_local().reliable();
  status_ = node->create_subscription<String>(
      "/manual_slam/ui", qos, [this](String::ConstSharedPtr msg) {
        auto packet =
            QJsonDocument::fromJson(QByteArray::fromStdString(msg->data))
                .object();
        QMetaObject::invokeMethod(
            this,
            [this, packet] {
              if (session_.size() != 32 ||
                  packet["session"].toString() != session_)
                return;
              state_ = packet;
              received_ = now();
              center();
            },
            Qt::QueuedConnection);
      });
  finish_ = node->create_client<Trigger>("/manual_slam/finish");
  connect(&timer_, &QTimer::timeout, this, &Survey::refresh);
  timer_.start(125);
}

void Survey::refresh() {
  if (pending_ && now() - clicked_ > 3.) pending_ = false;
  display(now() - received_ < 1.5 ? state_ : QJsonObject());
}

bool Survey::eventFilter(QObject* object, QEvent* event) {
  if (view_ != View::Free && (event->type() == QEvent::MouseButtonPress ||
                              event->type() == QEvent::Wheel)) {
    changeView(View::Free);
  }
  return rviz_common::Panel::eventFilter(object, event);
}

void Survey::changeView(View next) {
  view_ = next;
  track_->setChecked(next == View::Track);
  overview_->setChecked(next == View::Map);
  near_->setChecked(next == View::Pivot);
  oblique_->setChecked(next == View::Oblique);
  center();
}

void Survey::center() {
  if (view_ == View::Free || !getDisplayContext()) return;
  auto* manager = getDisplayContext()->getViewManager();
  auto* view = manager->getCurrent();
  if (!view || view->getClassId() != "rviz_default_plugins/Orbit") return;
  bool local = view_ == View::Pivot, oblique = view_ == View::Oblique;
  auto box = state_[local                ? "pose"
                    : view_ == View::Map ? "bounds"
                                         : "route"]
                 .toArray();
  if (box.size() != 4) return;
  auto* focal = view->subProp("Focal Point");
  focal->subProp("X")->setValue(box[0].toDouble());
  focal->subProp("Y")->setValue(box[1].toDouble());
  focal->subProp("Z")->setValue(local ? box[2].toDouble() : 0.);
  auto* panel = manager->getRenderPanel();
  double ratio = panel && panel->width() > 0
                     ? double(panel->height()) / panel->width()
                     : 1.;
  auto extent = std::max(box[3].toDouble(), box[2].toDouble() * ratio);
  view->subProp("Yaw")->setValue(oblique ? 5.30 : 1.5 * M_PI);
  view->subProp("Pitch")->setValue(oblique ? .81 : 1.5707);
  view->subProp("Distance")
      ->setValue(
          local ? 8.0 : std::clamp((oblique ? 1.85 : 1.37) * extent, 8., 150.));
}

void Survey::save() {
  if (!save_->isEnabled() || !finish_ || pending_ || now() - received_ > 1.)
    return;
  if (!finish_->service_is_ready()) {
    feedback_until_ = now() + 2.;
    operation_->setText("保存服务尚未就绪");
    return;
  }
  save_->setEnabled(false);
  pending_ = true;
  clicked_ = now();
  QPointer<Survey> self(this);
  finish_->async_send_request(
      std::make_shared<Trigger::Request>(),
      [self](rclcpp::Client<Trigger>::SharedFuture future) {
        if (!self) return;
        auto result = future.get();
        QMetaObject::invokeMethod(
            self,
            [self, result] {
              if (!self) return;
              self->pending_ = false;
              self->feedback_until_ = now() + 2.;
              self->operation_->setText(
                  QString::fromStdString(result->message));
            },
            Qt::QueuedConnection);
      });
}

void Survey::display(const QJsonObject& s) {
  auto mode = s["mode"].toString();
  mode_->setText(mode == "field"      ? "实车 · 只读"
                 : mode == "manual"   ? "仿真 · 手控"
                 : mode == "practice" ? "仿真 · 演练"
                 : mode == "fixture"  ? "传感器测试"
                 : mode == "replay"   ? "离线回放"
                                      : "待连接");
  name_->setText(s["name"].toString("等待建图进程"));
  auto status = s["phase"].toString();
  bool fresh = s["fresh"].toBool();
  int loops = s["accepted"].toInt();
  double turn = s["sweep_deg"].toDouble();
  QString head = "等待初始化", hint = "请保持静止，等待雷达和 IMU。";
  QString color = "#275067", background = "#e5f0f5";
  if (status == "mapping" || status == "station") {
    head = status == "station" ? "正在扫测" : "手控巡场";
    hint = turn >= 330 ? "已接近一圈。停稳后驶向下一处。"
           : s["stations"].toInt() == 0
               ? "起点先停车慢转一圈，建立回环参考。"
               : "在平稳处停车慢转。相邻测站要有重叠视野。";
  } else if (status == "checking" || status == "nearby") {
    color = "#864600";
    background = "#fff0c9";
    head = (status == "checking" ? "核验中" : "接近旧测站") +
           QString("  #%1").arg(s["target"].toInt());
    hint = status == "checking" ? "正在双向核对点云，请继续慢转。"
                                : "停车慢转，扫到墙面和固定结构后再确认。";
  } else if (status == "confirmed") {
    color = "#0c6044";
    background = "#d6f5e5";
    head = s["confirmed_home"].toBool() ? "起点回环已确认" : "回环已确认";
    hint = turn < 330 ? "轨迹和点云已刷新，建议继续转满一圈。"
           : s["confirmed_home"].toBool()
               ? "若已覆盖目标区域，请停稳后保存。"
               : "可继续补扫，最后回起点再慢转一圈。";
  } else if (status == "saved") {
    color = "#0c6044";
    background = "#d6f5e5";
    head = loops ? "地图已保存" : "已保存 · 暂无回环";
    if (!loops) {
      color = "#864600";
      background = "#fff0c9";
    }
  } else if (status == "saving") {
    head = "复核回环并保存";
    hint = "请勿关闭窗口，正在生成地图和定位索引。";
  } else if (status == "stale" || status == "fault" || status == "rejected" ||
             status == "error") {
    color = "#972f22";
    background = "#ffe4dc";
    head = status == "stale"      ? "扫描中断"
           : status == "rejected" ? "回环未通过"
           : status == "error"    ? "实时核验失败"
                                  : "采集已停止";
    hint = status == "rejected" ? "未使用此次约束。换个角度补扫有墙角的区域。"
                                : "请停车，检查传感器和采集终端。";
  }
  if (status == "confirmed" && s["confirmed_home"].toBool()) {
    if (mode == "practice") hint = "起点核验通过。演练结束时自动复核并保存。";
    if (mode == "fixture" || mode == "replay")
      hint = "两次扫到的固定结构匹配，已更新预览。";
  }
  coverage_->setVisible(mode == "field");
  if (mode == "field") {
    auto check = s["coverage"].toObject();
    bool missing = check["track_clear_fraction"].toDouble(1.) < 1.;
    bool failed = check["error"].toBool();
    QString info = "每站停稳后自动检查轨迹净空";
    if (failed) {
      info = "暂不能检查净空，请补扫或查看终端";
    } else if (!check.isEmpty()) {
      info = QString(
                 "净空检查  ·  至关键帧 %1\n轨迹满足率 %2%    最大连通区 %3 m²")
                 .arg(check["checked_frames"].toInt())
                 .arg(value(check["track_clear_fraction"].toDouble() * 100., 1))
                 .arg(value(check["largest_m2"].toDouble(), 1));
      if (missing) {
        info += "\n粉叉标出余量不足或观测缺失的位置";
        if (status == "confirmed" && fresh)
          hint = "请从侧面补扫粉叉附近的地面，检查是否有障碍。";
      }
    }
    coverage_->setText(info);
    coverage_->setStyleSheet(failed || missing
                                 ? "font-size:13px;color:#8a2e5b;background:#"
                                   "fbe8f1;padding:5px;border-radius:4px;"
                                 : "font-size:13px;color:#33556b;background:#"
                                   "e0edf3;padding:5px;border-radius:4px;");
  }
  if (!s["note"].toString().isEmpty()) hint = s["note"].toString();
  phase_->setText(head);
  phase_->setStyleSheet(
      "font-size:17px;font-weight:600;padding:8px;border-radius:5px;color:" +
      color + ";background:" + background);
  hint_->setText(hint);
  angle_->setText(QString("本次扫角  %1°      %2 个旋转站")
                      .arg(qRound(turn))
                      .arg(s["stations"].toInt()));
  progress_->setValue(std::clamp(qRound(turn), 0, 360));
  auto last = s["match"].toObject();
  QString line = QString("通过 %1 条    未通过 %2 次")
                     .arg(loops)
                     .arg(s["rejected"].toInt());
  if (!last.isEmpty()) {
    line += QString("\n最近  #%1 ↔ #%2    重叠 %3%\n点面残差  %4 mm")
                .arg(last["source"].toInt())
                .arg(last["revisit"].toInt())
                .arg(qRound(last["overlap"].toDouble() * 100.))
                .arg(value(last["plane_rmse_m"].toDouble() * 1000., 1));
  } else if (s["stations"].toInt() > 0 && !s["first_at_home"].toBool()) {
    line += "\n起点附近还没有完整的扫测记录";
  } else {
    line += "\n离开一段距离再回到旧站可触发核验";
  }
  result_->setText(line);
  stats_->setText(QString("%1 帧    关键帧 %2    %3 s\n轨迹 %4 m    距起点 %5 "
                          "m\n地面观测约 %6 m²  ·  预览\n跳过 %7 帧")
                      .arg(s["scans"].toInt())
                      .arg(s["keys"].toInt())
                      .arg(value(s["duration"].toDouble(), 1))
                      .arg(value(s["path_m"].toDouble()))
                      .arg(value(s["home_m"].toDouble()))
                      .arg(value(s["area"].toDouble(), 1))
                      .arg(s["skipped"].toInt()));
  auto p = s["pose"].toArray();
  pose_->setText(p.size() == 4
                     ? QString("X  %1     Y  %2     Z  %3 m\n朝向  %4°")
                           .arg(value(p[0].toDouble()))
                           .arg(value(p[1].toDouble()))
                           .arg(value(p[2].toDouble()))
                           .arg(value(p[3].toDouble() * 180. / M_PI, 1))
                     : "等待有效扫描");
  track_->setEnabled(s.contains("route"));
  near_->setEnabled(p.size() == 4);
  overview_->setEnabled(s.contains("bounds"));
  oblique_->setEnabled(s.contains("bounds"));
  bool manual = s["can_save"].toBool();
  save_->setVisible(manual);
  save_->setEnabled(manual && fresh && !pending_ && s["still"].toBool() &&
                    s["keys"].toInt() >= (mode == "field" ? 12 : 4));
  if (feedback_until_ > now() && !s.isEmpty()) return;
  operation_->setText(mode == "fixture" ? "合成数据演示，不连接设备或写入地图。"
                      : mode == "practice" ? "按预设路线采集，返航后自动保存。"
                      : mode == "replay" ? "回放记录，不写入地图。"
                      : mode == "manual"
                          ? "终端按住 WASD 移动、Q/E 转动，空格停。"
                      : mode == "field" && fresh && s["keys"].toInt() < 12
                          ? "继续采集，至少需要 12 个关键帧。"
                      : mode == "field" && fresh && !s["still"].toBool()
                          ? "请先停稳，再点击保存。"
                      : mode == "field" ? "手控驾驶，本站不发送底盘指令。"
                                        : "当前窗口仅用于建图。");
}

}  // namespace rm27_slam_rviz

PLUGINLIB_EXPORT_CLASS(rm27_slam_rviz::Survey, rviz_common::Panel)
