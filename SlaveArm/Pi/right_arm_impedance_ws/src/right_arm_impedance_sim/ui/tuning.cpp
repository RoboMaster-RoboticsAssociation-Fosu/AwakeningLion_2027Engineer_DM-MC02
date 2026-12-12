// RViz dock for live six-axis gains, reproducible test forces and response traces.
#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <map>
#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QGridLayout>
#include <QGroupBox>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QPainter>
#include <QPainterPath>
#include <QPushButton>
#include <QSignalBlocker>
#include <QSlider>
#include <QTimer>
#include <QVBoxLayout>
#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/panel.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include <rclcpp/parameter_client.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/float64.hpp>

namespace impedance_ui {
using Vec = std::vector<double>;
static Vec values(const QJsonValue &value) {
  Vec result;
  for (const auto v : value.toArray()) result.push_back(v.toDouble());
  return result;
}
static double norm(const Vec &v) {
  double sum = 0.; for (auto x : v) sum += x*x;
  return std::sqrt(sum);
}

// Both traces use simulation time, each with its own zero-based scale and units.
class Traces : public QWidget {
public:
  explicit Traces(QWidget *parent) : QWidget(parent) {setMinimumHeight(140);}
  void add(double t, double input, double response, bool twist, bool comparison) {
    comparison_=comparison;
    if (twist != twist_ || (!samples_.empty() && t < samples_.back()[0])) samples_.clear();
    twist_ = twist;
    samples_.push_back({t,input,response});
    while (samples_.size() > 1 && t-samples_.front()[0] > 8.) samples_.pop_front();
    update();
  }
protected:
  void paintEvent(QPaintEvent *) override {
    QPainter p(this); p.setRenderHint(QPainter::Antialiasing);
    p.fillRect(rect(), QColor("#1c2630"));
    if (samples_.empty()) return;
    const auto &last = samples_.back();
    const QString prefix=comparison_ ? "仿真" : "";
    const std::array<QString, 2> labels = {prefix+(twist_ ? "外力矩  N·m" : "外力  N"),
                                         prefix+(twist_ ? "末端角偏差  °" : "末端位移  mm")};
    for (int i=0; i<2; ++i) {
      const int top = i*height()/2;
      const QColor color(i ? "#72d9bb" : "#ffad69");
      double peak = twist_ ? 0.1 : 1.;
      for (const auto &s : samples_) peak = std::max(peak, s[i+1]);
      p.setPen(color);
      p.drawText(8, top+17, labels[i] + "    " + QString::number(last[i+1],'f',2));
      const int bottom=top+height()/2-5;
      QPainterPath path;
      for (size_t j=0; j<samples_.size(); ++j) {
        const auto &s=samples_[j];
        const QPointF xy(6+(width()-12)*(1.-(last[0]-s[0])/8.),
                         bottom-(bottom-top-22)*s[i+1]/peak);
        if (j) path.lineTo(xy); else path.moveTo(xy);
      }
      p.drawPath(path);
    }
  }
private:
  std::deque<std::array<double,3>> samples_;
  bool twist_ = false, comparison_ = false;
};

class Tuning : public rviz_common::Panel {
public:
  explicit Tuning(QWidget *parent=nullptr) : Panel(parent) {
    auto *layout = new QVBoxLayout(this);
    auto *tools = new QGridLayout();
    mode_ = new QComboBox(); mode_->addItems({"推拉连杆","扭转夹爪"});
    axis_ = new QComboBox(); axis_->addItems({"屏幕平面","锁定 X","锁定 Y","锁定 Z"});
    tools->addWidget(mode_,0,0); tools->addWidget(axis_,0,1); layout->addLayout(tools);
    hint_ = new QLabel("选「鼠标施力」，按住模型拖动，松手卸力。扭转时拖动夹爪旁的彩色圆环。");
    hint_->setWordWrap(true); layout->addWidget(hint_);
    experiment_=new QWidget();
    auto *comparison=new QGridLayout(experiment_);
    comparison->setContentsMargins(0,0,0,0);
    method_=new QComboBox();
    comparison->addWidget(method_,0,0,1,2);
    record_=new QPushButton("记录操作");
    auto *play=new QPushButton("回放同一输入");
    comparison->addWidget(record_,1,0); comparison->addWidget(play,1,1);
    replayNote_=new QLabel(); replayNote_->setWordWrap(true);
    comparison->addWidget(replayNote_,2,0,1,2);
    experiment_->hide(); layout->addWidget(experiment_);
    connect(method_,qOverload<int>(&QComboBox::activated),this,[this](int i){
      compareAction("select/"+method_->itemData(i).toString());
    });
    connect(record_,&QPushButton::clicked,this,[this](){compareAction(recording_?"finish":"record");});
    connect(play,&QPushButton::clicked,this,[this](){compareAction("play");});
    recover_=new QPushButton("停稳后重新接管"); recover_->hide(); layout->addWidget(recover_);
    connect(recover_,&QPushButton::clicked,this,[this]() {
      if(recoverPub_) recoverPub_->publish(std_msgs::msg::Empty{});
    });
    auto *gripRow = new QHBoxLayout();
    gripRow->addWidget(new QLabel("夹爪开度"));
    grip_ = new QDoubleSpinBox(); grip_->setObjectName("gripperOpening");
    grip_->setRange(0.,100.); grip_->setDecimals(1); grip_->setSingleStep(5.);
    grip_->setSuffix("%"); grip_->setKeyboardTracking(false); gripRow->addWidget(grip_);
    gripActual_ = new QLabel("等待反馈"); gripRow->addWidget(gripActual_); layout->addLayout(gripRow);
    connect(grip_,qOverload<double>(&QDoubleSpinBox::valueChanged),this,[this](double percent){
      if(gripPub_) {std_msgs::msg::Float64 cmd; cmd.data=percent/100.; gripPub_->publish(cmd);}
    });
    contact_ = new QLabel("等待仿真反馈"); layout->addWidget(contact_);
    auto *box = new QGroupBox("阻抗参数");
    auto *g = new QGridLayout(box);
    edit_axis_ = new QComboBox(); edit_axis_->addItems({"XYZ 联调（同时修改三轴）","仅 X","仅 Y","仅 Z"});
    g->addWidget(edit_axis_,0,0,1,2);
    for (int i=0; i<4; ++i) {
      auto *caption = new QLabel(titles_[i]); g->addWidget(caption,2*i+1,0,1,2);
      slides_[i]=new QSlider(Qt::Horizontal); slides_[i]->setRange(0,1000);
      spins_[i]=new QDoubleSpinBox(); spins_[i]->setRange(0,max_[i]); spins_[i]->setDecimals(2);
      spins_[i]->setSingleStep(i==0 ? 10. : (i==2 ? 1. : 0.1)); spins_[i]->setKeyboardTracking(false);
      g->addWidget(slides_[i],2*i+2,0); g->addWidget(spins_[i],2*i+2,1);
      connect(slides_[i],&QSlider::valueChanged,this,[this,i](int v){edit(i,v*max_[i]/1000.);});
      connect(spins_[i],qOverload<double>(&QDoubleSpinBox::valueChanged),this,[this,i](double v){edit(i,v);});
    }
    actual_=new QLabel(); actual_->setWordWrap(true); g->addWidget(actual_,9,0,1,2);
    layout->addWidget(box);
    auto *forceRow = new QHBoxLayout();
    constant_=new QCheckBox("TCP 恒力");
    force_axis_=new QComboBox(); force_axis_->addItems({"X","Y","Z"});
    force_=new QDoubleSpinBox(); force_->setValue(2);force_->setSuffix(" N");
    force_->setKeyboardTracking(false);
    forceRow->addWidget(constant_);forceRow->addWidget(force_axis_);forceRow->addWidget(force_);
    layout->addLayout(forceRow);
    chart_=new Traces(this);layout->addWidget(chart_);
    status_=new QLabel("正在连接仿真");status_->setWordWrap(true);layout->addWidget(status_);
    layout->addStretch();
    connect(edit_axis_,qOverload<int>(&QComboBox::currentIndexChanged),this,[this](){showEdits();});
    connect(mode_,qOverload<int>(&QComboBox::activated),this,[this](int i){queue(rclcpp::Parameter("mouse_mode",i?"twist":"push"));});
    connect(axis_,qOverload<int>(&QComboBox::activated),this,[this](int i){queue(rclcpp::Parameter("mouse_axis",i-1));});
    connect(constant_,&QCheckBox::toggled,this,[this](){setForce();});
    connect(force_axis_,qOverload<int>(&QComboBox::activated),this,[this](){if(constant_->isChecked()) setForce();});
    connect(force_,qOverload<double>(&QDoubleSpinBox::valueChanged),this,[this](){if(constant_->isChecked()) setForce();});
    setEnabled(false);
  }
  void onInitialize() override {
    auto node=getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
    recoverPub_=node->create_publisher<std_msgs::msg::Empty>("/impedance_sim/cartesian/recover",1);
    comparePub_=node->create_publisher<std_msgs::msg::String>("/impedance_sim/cartesian/comparison_action",5);
    gripPub_=node->create_publisher<std_msgs::msg::Float64>("/right/gripper_opening",1);
    client_=std::make_shared<rclcpp::AsyncParametersClient>(node,"/impedance_sim/cartesian");
    subscription_=node->create_subscription<std_msgs::msg::String>("dynamic_result",1,[this](std_msgs::msg::String::ConstSharedPtr msg){
      // ROS callbacks hand the most recent snapshot to the GUI timer, never modify widgets.
      std::lock_guard<std::mutex> guard(mutex_); latest_=QByteArray::fromStdString(msg->data);
    });
    auto *timer=new QTimer(this);connect(timer,&QTimer::timeout,this,[this](){tick();});timer->start(80);
  }
private:
  void compareAction(const QString &action) {
    if(!comparePub_) return;
    std_msgs::msg::String msg;
    msg.data=action.toStdString(); comparePub_->publish(msg);
  }
  void edit(int row,double value) {
    int axis=edit_axis_->currentIndex()-1;
    if (axis<0) target_[row].assign(3,value); else target_[row][axis]=value;
    showEdits();
    queue(rclcpp::Parameter(keys_[row],target_[row]));
  }
  void showEdits() {
    auto axis = std::max(0,edit_axis_->currentIndex()-1);
    for (int i=0;i<4;++i) {
      if (target_[i].size()!=3) continue;
      QSignalBlocker a(slides_[i]), b(spins_[i]);
      const double v=target_[i][axis]; slides_[i]->setValue(std::lround(v*1000./max_[i]));
      if (!spins_[i]->hasFocus() || std::abs(spins_[i]->value()-v)>.0001) spins_[i]->setValue(v);
    }
  }
  void setForce() {
    Vec f(3,0.);if (constant_->isChecked()) f[force_axis_->currentIndex()]=force_->value();
    queue(rclcpp::Parameter("force_N",f));
  }
  void queue(rclcpp::Parameter param) {pending_[param.get_name()]=std::move(param);}
  void tick() {
    QByteArray raw;
    {std::lock_guard<std::mutex> guard(mutex_); raw.swap(latest_);}
    // Coalesce slider changes; one atomic request at a time keeps edits ordered.
    if (future_.valid() && future_.wait_for(std::chrono::seconds(0))==std::future_status::ready) {
      auto answer=future_.get(); future_={};
      status_->setText(answer.successful ? "已应用" : QString::fromStdString(answer.reason));
    }
    if (!pending_.empty() && !future_.valid() && client_->service_is_ready()) {
      std::vector<rclcpp::Parameter> update;
      for (const auto &kv:pending_) update.push_back(kv.second);
      future_=client_->set_parameters_atomically(update);pending_.clear();
    }
    if (raw.isEmpty()) return;
    auto s=QJsonDocument::fromJson(raw).object();
    const bool compare=s["real_comparison"].toBool();
    // Render the solver's force envelope before enabling edits.
    const double forceLimit=s["operator_force_limit_N"].toDouble(12.);
    if(force_->maximum()!=forceLimit) {
      QSignalBlocker block(force_);
      force_->setRange(-forceLimit,forceLimit);
    }
    const bool observed=!compare || s["measured_opening"].isDouble();
    const double opened=100.*s[compare?"measured_opening":"opening"].toDouble();
    for(QWidget *w : std::array<QWidget*,7>{mode_,axis_,constant_,force_axis_,force_,contact_,hint_})
      w->setVisible(!compare || w==hint_);
    const bool held=s["mpc_drive_hold"].toBool();
    const auto methods=s["comparison_methods"].toObject();
    experiment_->setVisible(!methods.isEmpty());
    if(!methods.isEmpty()) {
      for(auto it=methods.begin();it!=methods.end();++it)
        if(method_->findData(it.key())<0) method_->addItem(it.value().toString(),it.key());
      method_->setCurrentIndex(method_->findData(s["comparison_method"].toString()));
      method_->setEnabled(!held);
      recording_=s["comparison_recording"].toBool();
      record_->setText(recording_?"结束记录":"记录操作");
      replayNote_->setText(s["comparison_note"].toString());
    }
    recover_->setVisible(held);
    recover_->setEnabled(s["mpc_can_recover"].toBool());
    if(s.contains("mpc_profile")) {
      const auto condition=s["mpc_drive_status"].toString();
      QString motion=QString("路径进度倍率 %1×").arg(s["mpc_rate"].toDouble(),0,'f',2);
      if(held) {
        motion="保持："+condition+"。"+s["mpc_recovery_note"].toString();
        motion+=s["mpc_can_recover"].toBool() ? "可重新接管，再勾选末端直控。" : "等待停稳或重新对齐。";
      } else if(!condition.isEmpty()) {
        motion="逐轴减速："+condition+" · "+motion;
      }
      hint_->setText(QString("MPC %1 · %2\n用 Interact 拖动末端，切到「鼠标施力」推连杆。")
          .arg(s["mpc_profile"].toString()).arg(motion));
    }
    if(compare) hint_->setText("实体显示实测姿态，青色轮廓显示仿真。用 Interact 拖动末端目标。");
    if(s["wired_preview"].toBool()) {
      hint_->setText(held ? QString("保持：%1。%2")
          .arg(s["mpc_drive_status"].toString(),s["mpc_recovery_note"].toString())
          : "新版有线阻抗仿真。用 Interact 拖末端目标，用「鼠标施力」推连杆。");
    }
    gripActual_->setText(QString("实测 %1%  %2").arg(opened,0,'f',1).arg(
        !s["combined"].toBool() ? "" : s["attached"].toBool() ? "已夹持 400 g" : "空夹"));
    if(!observed) gripActual_->setText("等待实测开度");
    if(observed && !grip_->hasFocus() && !grip_->underMouse()) {QSignalBlocker block(grip_);grip_->setValue(opened);}
    auto actual=s["gains"].toObject(), target=s["gain_targets"].toObject();
    if (target.isEmpty()) return;
    const bool sync=!future_.valid() && pending_.empty();
    QStringList rows;
    for (int i=0;i<4;++i) {
      // The simulator owns both the transport profile and the manual editing range.
      const double limit=s["gain_edit_limits"].toObject().value(keys_[i]).toDouble(max_[i]);
      if (limit>0. && limit!=max_[i]) {
        QSignalBlocker block(spins_[i]);
        max_[i]=limit;
        spins_[i]->setMaximum(limit);
      }
      auto v=values(actual[keys_[i]]);
      if (v.size()!=3) return;
      rows << QString("%1    %2 / %3 / %4").arg(short_[i]).arg(v[0],0,'f',2).arg(v[1],0,'f',2).arg(v[2],0,'f',2);
      if(sync) target_[i]=values(target[keys_[i]]);
    }
    actual_->setText("实际生效  X / Y / Z\n"+rows.join("\n"));showEdits();
    auto wrench=values(s["applied_wrench"]), force=values(s["mouse_force_N"]), moment=values(s["mouse_torque_Nm"]);
    if (wrench.size()!=6 || force.size()!=3 || moment.size()!=3) return;
    if(sync) {
      mode_->setCurrentIndex(s["mouse_mode"].toString()=="twist");
      axis_->setCurrentIndex(s["mouse_axis"].toInt()+1);
      QSignalBlocker b(constant_), c(force_);
      const auto it=std::max_element(wrench.begin(),wrench.begin()+3,[](double a,double b){return std::abs(a)<std::abs(b);});
      constant_->setChecked(std::abs(*it)>1e-9);
      if(constant_->isChecked()) {force_axis_->setCurrentIndex(it-wrench.begin());force_->setValue(*it);}
    }
    bool twist=s["mouse_mode"].toString()=="twist";
    axis_->setEnabled(!twist);
    for (int i=0;i<3;++i) {force[i]+=wrench[i];moment[i]+=wrench[3+i];}
    force[2]+=s["plane_normal_force_N"].toDouble();
    auto name=s["mouse_link"].toString();
    contact_->setText(name.isEmpty()?"鼠标已卸力":QString("%1    %2 N    %3 N·m").arg(name).arg(norm(values(s["mouse_force_N"])),0,'f',2).arg(norm(values(s["mouse_torque_Nm"])),0,'f',2));
    chart_->add(s["sim_time_s"].toDouble(),twist?norm(moment):norm(force),
                norm(values(s[twist?"target_minus_tcp_rotvec_deg":"target_minus_tcp_mm"])),twist,compare);
    if (!isEnabled()) {setEnabled(true);status_->setText("仿真已连接");}
  }
  const std::array<const char*,4> keys_={"linear_stiffness","angular_stiffness","linear_damping","angular_damping"};
  const std::array<QString,4> titles_={"平移刚度   N/m","旋转刚度   N·m/rad","平移阻尼   N·s/m","旋转阻尼   N·m·s/rad"};
  const std::array<QString,4> short_={"平移刚度","旋转刚度","平移阻尼","旋转阻尼"};
  std::array<double,4> max_={800.,12.,80.,3.};
  std::array<Vec,4> target_;
  std::array<QDoubleSpinBox*,4> spins_;std::array<QSlider*,4> slides_;
  QComboBox *mode_,*axis_,*edit_axis_,*force_axis_;QDoubleSpinBox *force_;
  QDoubleSpinBox *grip_;
  QLabel *gripActual_,*hint_;
  QPushButton *recover_;
  QWidget *experiment_;
  QComboBox *method_;
  QPushButton *record_;
  QLabel *replayNote_;
  bool recording_=false;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr comparePub_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr recoverPub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr gripPub_;
  QCheckBox *constant_;QLabel *actual_,*contact_,*status_;Traces *chart_;
  rclcpp::AsyncParametersClient::SharedPtr client_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;
  std::map<std::string,rclcpp::Parameter> pending_;
  std::shared_future<rcl_interfaces::msg::SetParametersResult> future_;
  std::mutex mutex_;QByteArray latest_;
};
}  // namespace impedance_ui
PLUGINLIB_EXPORT_CLASS(impedance_ui::Tuning,rviz_common::Panel)
