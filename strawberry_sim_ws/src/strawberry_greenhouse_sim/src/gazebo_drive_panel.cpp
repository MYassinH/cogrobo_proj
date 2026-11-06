#include <algorithm>
#include <chrono>
#include <cstdint>
#include <exception>
#include <memory>
#include <set>
#include <string>

#include <QApplication>
#include <QEvent>
#include <QKeyEvent>
#include <QSlider>
#include <gazebo/common/KeyEvent.hh>
#include <gazebo/gui/GuiPlugin.hh>
#include <gazebo/gui/KeyEventHandler.hh>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int8.hpp>

namespace gazebo {

class StrawberryDrivePanel : public GUIPlugin {
 public:
  StrawberryDrivePanel() {
    setObjectName("strawberry_drive_panel");
    setStyleSheet("#strawberry_drive_panel { background: rgba(35, 42, 46, 225); "
                  "border: 1px solid #67777b; border-radius: 8px; } "
                  "#strawberry_drive_panel QLabel { color: white; } "
                  "#strawberry_drive_panel QPushButton { min-width: 42px; "
                  "min-height: 30px; font-weight: bold; }");

    auto *layout = new QVBoxLayout(this);
    layout->setContentsMargins(10, 8, 10, 8);
    auto *title = new QLabel("TIAGo base", this);
    title->setAlignment(Qt::AlignCenter);
    layout->addWidget(title);

    auto *grid = new QGridLayout();
    AddButton(grid, "↑", 0, 1, Qt::Key_Up);
    AddButton(grid, "←", 1, 0, Qt::Key_Left);
    AddButton(grid, "STOP", 1, 1, 0);
    AddButton(grid, "→", 1, 2, Qt::Key_Right);
    AddButton(grid, "↓", 2, 1, Qt::Key_Down);
    layout->addLayout(grid);

    auto *hint = new QLabel("Hold arrows / WASD or buttons to drive\nRelease to stop", this);
    hint->setAlignment(Qt::AlignCenter);
    layout->addWidget(hint);

    speed_label_ = new QLabel(this);
    speed_label_->setAlignment(Qt::AlignCenter);
    layout->addWidget(speed_label_);
    speed_slider_ = new QSlider(Qt::Horizontal, this);
    speed_slider_->setFocusPolicy(Qt::NoFocus);
    speed_slider_->setRange(0, 100);
    speed_slider_->setTickInterval(10);
    speed_slider_->setTickPosition(QSlider::TicksBelow);
    speed_slider_->setValue(45);
    layout->addWidget(speed_slider_);
    QObject::connect(speed_slider_, &QSlider::valueChanged, this, [this]() {
      UpdateSpeedLabel();
      UpdateMotion();
    });
    UpdateSpeedLabel();

    auto *arm_title = new QLabel("TIAGo arm: hold Ctrl as the deadman", this);
    arm_title->setAlignment(Qt::AlignCenter);
    layout->addWidget(arm_title);
    auto *arm_hint = new QLabel(
        "Ctrl + I/K: forward/back  J/L: left/right  U/O: up/down\n"
        "Add Shift: roll (I/K), pitch (J/L), yaw (U/O)", this);
    arm_hint->setAlignment(Qt::AlignCenter);
    arm_hint->setWordWrap(true);
    layout->addWidget(arm_hint);
    arm_speed_label_ = new QLabel(this);
    arm_speed_label_->setAlignment(Qt::AlignCenter);
    layout->addWidget(arm_speed_label_);
    arm_speed_slider_ = new QSlider(Qt::Horizontal, this);
    arm_speed_slider_->setFocusPolicy(Qt::NoFocus);
    arm_speed_slider_->setRange(0, 100);
    arm_speed_slider_->setTickInterval(10);
    arm_speed_slider_->setTickPosition(QSlider::TicksBelow);
    arm_speed_slider_->setValue(36);
    layout->addWidget(arm_speed_slider_);
    QObject::connect(arm_speed_slider_, &QSlider::valueChanged, this, [this]() {
      UpdateArmSpeedLabel();
      if (!held_arm_keys_.empty()) UpdateArmMotion();
    });
    UpdateArmSpeedLabel();
    arm_status_ = new QLabel("Arm Servo: waiting...", this);
    arm_status_->setAlignment(Qt::AlignCenter);
    layout->addWidget(arm_status_);

    camera_toggle_ = new QPushButton("Hide color camera", this);
    camera_toggle_->setFocusPolicy(Qt::NoFocus);
    layout->addWidget(camera_toggle_);
    camera_image_ = new QLabel("Waiting for color camera...", this);
    camera_image_->setAlignment(Qt::AlignCenter);
    camera_image_->setFixedSize(320, 240);
    camera_image_->setStyleSheet("background: #1b2022; color: white;");
    layout->addWidget(camera_image_);
    camera_status_ = new QLabel("/head_front_camera/rgb/image_raw", this);
    camera_status_->setAlignment(Qt::AlignCenter);
    layout->addWidget(camera_status_);
    QObject::connect(camera_toggle_, &QPushButton::clicked, this, [this]() {
      const bool show = !camera_image_->isVisible();
      camera_image_->setVisible(show);
      camera_status_->setVisible(show);
      camera_toggle_->setText(show ? "Hide color camera" : "Show color camera");
      setFixedSize(340, show ? 690 : 405);
    });
    setFixedSize(340, 690);
    move(10, 10);

    timer_ = new QTimer(this);
    timer_->setInterval(50);
    QObject::connect(timer_, &QTimer::timeout, this, [this]() { OnTick(); });
    arm_timer_ = new QTimer(this);
    arm_timer_->setInterval(50);
    QObject::connect(arm_timer_, &QTimer::timeout, this, [this]() { OnArmTick(); });

    // Gazebo owns this process. A private ROS context avoids replacing Gazebo's
    // SIGINT/SIGTERM handlers with rclcpp's process-wide handlers.
    ros_context_ = std::make_shared<rclcpp::Context>();
    ros_context_->init(0, nullptr);
    node_ = rclcpp::Node::make_shared(
        "strawberry_gazebo_drive", rclcpp::NodeOptions().context(ros_context_));
    publisher_ = node_->create_publisher<geometry_msgs::msg::Twist>("/key_vel", 10);
    arm_twist_publisher_ = node_->create_publisher<geometry_msgs::msg::TwistStamped>(
        "/strawberry/hand_twist", 10);
    arm_clutch_publisher_ = node_->create_publisher<std_msgs::msg::Bool>(
        "/strawberry/hand_clutch", 10);
    servo_ready_subscription_ = node_->create_subscription<std_msgs::msg::Bool>(
        "/strawberry/servo_ready", 10,
        [this](std_msgs::msg::Bool::ConstSharedPtr message) {
          servo_ready_ = message->data;
          servo_ready_at_ = std::chrono::steady_clock::now();
          UpdateArmStatus();
        });
    servo_status_subscription_ = node_->create_subscription<std_msgs::msg::Int8>(
        "/strawberry/servo_status", 10,
        [this](std_msgs::msg::Int8::ConstSharedPtr message) {
          if (message->data > 0) {
            servo_warning_ = message->data;
            servo_warning_at_ = std::chrono::steady_clock::now();
          }
          UpdateArmStatus();
        });
    camera_subscription_ = node_->create_subscription<sensor_msgs::msg::Image>(
        "/head_front_camera/rgb/image_raw", rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::Image::ConstSharedPtr message) {
          OnCameraImage(message);
        });
    ros_timer_ = new QTimer(this);
    ros_timer_->setInterval(50);
    QObject::connect(ros_timer_, &QTimer::timeout, this, [this]() {
      if (!ros_context_->is_valid()) {
        ros_timer_->stop();
        return;
      }
      try {
        rclcpp::spin_some(node_);
        if (!ArmReady() && !held_arm_keys_.empty()) StopArm();
        UpdateArmStatus();
      } catch (const std::exception &) {
        // ROS can shut down while Gazebo is closing its GUI.
        ros_timer_->stop();
      }
    });
    ros_timer_->start();

    qApp->installEventFilter(this);
    gui::KeyEventHandler::Instance()->AddPressFilter(
        "strawberry_drive", [this](const common::KeyEvent &event) {
          return OnKeyPress(event);
        });
    gui::KeyEventHandler::Instance()->AddReleaseFilter(
        "strawberry_drive", [this](const common::KeyEvent &event) {
          return OnKeyRelease(event);
        });
  }

  ~StrawberryDrivePanel() override {
    qApp->removeEventFilter(this);
    gui::KeyEventHandler::Instance()->RemovePressFilter("strawberry_drive");
    gui::KeyEventHandler::Instance()->RemoveReleaseFilter("strawberry_drive");
    Stop();
    StopArm();
    if (ros_timer_) ros_timer_->stop();
    camera_subscription_.reset();
    servo_ready_subscription_.reset();
    servo_status_subscription_.reset();
    arm_twist_publisher_.reset();
    arm_clutch_publisher_.reset();
    publisher_.reset();
    node_.reset();
    if (ros_context_ && ros_context_->is_valid()) ros_context_->shutdown("Gazebo GUI closed");
  }

 private:
  bool eventFilter(QObject *watched, QEvent *event) override {
    if (event->type() == QEvent::KeyPress) {
      auto *key_event = static_cast<QKeyEvent *>(event);
      if (!key_event->isAutoRepeat() && key_event->key() == Qt::Key_Control) Stop();
      if (!key_event->isAutoRepeat() && key_event->key() == Qt::Key_Shift &&
          !held_arm_keys_.empty()) StopArm();
    } else if (event->type() == QEvent::KeyRelease) {
      auto *key_event = static_cast<QKeyEvent *>(event);
      if (!key_event->isAutoRepeat() &&
          (key_event->key() == Qt::Key_Control || key_event->key() == Qt::Key_Shift)) {
        StopArm();
      }
      if (held_arm_keys_.count(key_event->key()) != 0 ||
          blocked_arm_keys_.count(key_event->key()) != 0) {
        if (key_event->isAutoRepeat()) return true;
        blocked_arm_keys_.erase(key_event->key());
        if (held_arm_keys_.erase(key_event->key()) != 0) UpdateArmMotion();
        return true;
      }
      if (held_keys_.count(key_event->key()) != 0 ||
          blocked_keys_.count(key_event->key()) != 0) {
        if (key_event->isAutoRepeat()) return true;
        blocked_keys_.erase(key_event->key());
        if (held_keys_.erase(key_event->key()) != 0) UpdateMotion();
      }
    } else if (event->type() == QEvent::WindowDeactivate ||
               event->type() == QEvent::ApplicationDeactivate) {
      Stop(false);
      StopArm();
    }
    return GUIPlugin::eventFilter(watched, event);
  }

  void OnCameraImage(const sensor_msgs::msg::Image::ConstSharedPtr &message) {
    if (!camera_image_->isVisible()) return;

    QImage::Format format;
    if (message->encoding == "rgb8") {
      format = QImage::Format_RGB888;
    } else if (message->encoding == "bgr8") {
      format = QImage::Format_BGR888;
    } else {
      camera_status_->setText("Unexpected camera format: " +
                              QString::fromStdString(message->encoding));
      return;
    }
    if (message->width == 0 || message->height == 0 ||
        message->step < message->width * 3 ||
        message->data.size() < static_cast<size_t>(message->step) * message->height) {
      camera_status_->setText("Invalid color camera frame");
      return;
    }
    QImage frame(message->data.data(), static_cast<int>(message->width),
                 static_cast<int>(message->height), static_cast<int>(message->step),
                 format);
    camera_image_->setPixmap(QPixmap::fromImage(
        frame.scaled(camera_image_->size(), Qt::KeepAspectRatio,
                     Qt::SmoothTransformation)));
    camera_status_->setText("TIAGo color camera");
  }

  void AddButton(QGridLayout *grid, const QString &label, int row, int column,
                 int direction_key) {
    auto *button = new QPushButton(label, this);
    button->setFocusPolicy(Qt::NoFocus);
    grid->addWidget(button, row, column);
    if (direction_key == 0) {
      QObject::connect(button, &QPushButton::pressed, this,
                       [this]() { Stop(); StopArm(); });
    } else {
      QObject::connect(button, &QPushButton::pressed, this, [this, direction_key]() {
        held_buttons_.insert(direction_key);
        UpdateMotion();
      });
      QObject::connect(button, &QPushButton::released, this, [this, direction_key]() {
        held_buttons_.erase(direction_key);
        UpdateMotion();
      });
    }
  }

  bool OnKeyPress(const common::KeyEvent &event) {
    if (event.control && !event.alt && IsArmKey(event.key)) {
      if (!ArmReady()) {
        blocked_arm_keys_.insert(event.key);
        return true;
      }
      if (blocked_arm_keys_.count(event.key) != 0) return true;
      if (!held_arm_keys_.empty() && arm_rotation_mode_ != event.shift) StopArm();
      arm_rotation_mode_ = event.shift;
      held_arm_keys_.insert(event.key);
      UpdateArmMotion();
      return true;
    }
    if (event.control || event.alt) return false;
    switch (event.key) {
      case Qt::Key_Up:
      case Qt::Key_W:
      case Qt::Key_Down:
      case Qt::Key_S:
      case Qt::Key_Left:
      case Qt::Key_A:
      case Qt::Key_Right:
      case Qt::Key_D:
        if (blocked_keys_.count(event.key) != 0) return true;
        held_keys_.insert(event.key);
        UpdateMotion();
        return true;
      default: return false;
    }
  }

  bool OnKeyRelease(const common::KeyEvent &event) {
    if (event.key == Qt::Key_Control || event.key == Qt::Key_Shift) {
      StopArm();
      return false;
    }
    if (blocked_arm_keys_.erase(event.key) != 0) return true;
    if (held_arm_keys_.erase(event.key) != 0) {
      UpdateArmMotion();
      return true;
    }
    if (blocked_keys_.erase(event.key) != 0) return true;
    if (held_keys_.erase(event.key) == 0) return false;
    UpdateMotion();
    return true;
  }

  bool Held(int arrow, int letter) const {
    return held_keys_.count(arrow) || held_keys_.count(letter) ||
           held_buttons_.count(arrow);
  }

  static bool IsArmKey(int key) {
    return key == Qt::Key_I || key == Qt::Key_K || key == Qt::Key_J ||
           key == Qt::Key_L || key == Qt::Key_U || key == Qt::Key_O;
  }

  void UpdateSpeedLabel() {
    speed_label_->setText(
        QString("Forward %1 m/s  |  turn %2 rad/s")
            .arg(SliderSpeed(speed_slider_, 0.08, 0.80), 0, 'f', 2)
            .arg(SliderSpeed(speed_slider_, 0.25, 1.00), 0, 'f', 2));
  }

  void UpdateArmSpeedLabel() {
    arm_speed_label_->setText(
        QString("Tool %1 m/s  |  rotate %2 rad/s")
            .arg(SliderSpeed(arm_speed_slider_, 0.01, 0.15), 0, 'f', 2)
            .arg(SliderSpeed(arm_speed_slider_, 0.05, 0.60), 0, 'f', 2));
  }

  static double SliderSpeed(const QSlider *slider, double minimum, double maximum) {
    return minimum + (maximum - minimum) * slider->value() / 100.0;
  }

  void UpdateMotion() {
    if (!ros_context_->is_valid()) return;
    const double speed = SliderSpeed(speed_slider_, 0.08, 0.80);
    const int drive = static_cast<int>(Held(Qt::Key_Up, Qt::Key_W)) -
                      static_cast<int>(Held(Qt::Key_Down, Qt::Key_S));
    // PAL's simulated differential-drive controller clips reverse motion at 0.20 m/s.
    command_.linear.x = drive > 0 ? speed :
                        drive < 0 ? -std::min(speed, 0.20) : 0.0;
    command_.angular.z = SliderSpeed(speed_slider_, 0.25, 1.00) *
        (static_cast<int>(Held(Qt::Key_Left, Qt::Key_A)) -
         static_cast<int>(Held(Qt::Key_Right, Qt::Key_D)));
    if (command_.linear.x == 0.0 && command_.angular.z == 0.0) {
      timer_->stop();
    } else {
      timer_->start();
    }
    publisher_->publish(command_);
  }

  void OnTick() {
    if (!ros_context_->is_valid()) {
      timer_->stop();
      return;
    }
    publisher_->publish(command_);
  }

  bool ArmReady() const {
    return servo_ready_ &&
           std::chrono::steady_clock::now() - servo_ready_at_ <
               std::chrono::milliseconds(500);
  }

  void UpdateArmStatus() {
    if (!ArmReady()) {
      arm_status_->setText("Arm Servo: waiting...");
      return;
    }
    if (std::chrono::steady_clock::now() - servo_warning_at_ <
        std::chrono::seconds(2)) {
      switch (servo_warning_) {
        case 1: case 6:
          arm_status_->setText("Arm Servo: slowing near singularity");
          return;
        case 2:
          arm_status_->setText("Arm Servo: stopped at singularity");
          return;
        case 3:
          arm_status_->setText("Arm Servo: slowing near collision");
          return;
        case 4:
          arm_status_->setText("Arm Servo: stopped for collision");
          return;
        case 5:
          arm_status_->setText("Arm Servo: stopped at joint limit");
          return;
      }
    }
    arm_status_->setText("Arm Servo ready | Ctrl is the clutch");
  }

  void UpdateArmMotion() {
    if (!ArmReady()) {
      StopArm();
      return;
    }
    const auto axis = [this](int positive, int negative) {
      return static_cast<int>(held_arm_keys_.count(positive) != 0) -
             static_cast<int>(held_arm_keys_.count(negative) != 0);
    };
    const int x = axis(Qt::Key_I, Qt::Key_K);
    const int y = axis(Qt::Key_J, Qt::Key_L);
    const int z = axis(Qt::Key_U, Qt::Key_O);
    arm_command_ = geometry_msgs::msg::Twist();
    if (arm_rotation_mode_) {
      const double speed = SliderSpeed(arm_speed_slider_, 0.05, 0.60);
      arm_command_.angular.x = speed * x;
      arm_command_.angular.y = speed * y;
      arm_command_.angular.z = speed * z;
    } else {
      const double speed = SliderSpeed(arm_speed_slider_, 0.01, 0.15);
      arm_command_.linear.x = speed * x;
      arm_command_.linear.y = speed * y;
      arm_command_.linear.z = speed * z;
    }
    const bool moving = x != 0 || y != 0 || z != 0;
    if (moving) arm_timer_->start();
    else arm_timer_->stop();
    PublishArm(moving);
  }

  void PublishArm(bool enabled) {
    if (!node_ || !ros_context_ || !ros_context_->is_valid()) return;
    const bool active = enabled && ArmReady();
    geometry_msgs::msg::TwistStamped command;
    command.header.stamp = node_->now();
    command.header.frame_id = "base_link";
    if (active) command.twist = arm_command_;
    arm_twist_publisher_->publish(command);
    std_msgs::msg::Bool clutch;
    clutch.data = active;
    arm_clutch_publisher_->publish(clutch);
  }

  void OnArmTick() {
    if (!ArmReady()) {
      StopArm();
      return;
    }
    PublishArm(true);
  }

  void StopArm(bool block_held_keys = true) {
    if (arm_timer_) arm_timer_->stop();
    if (block_held_keys) {
      blocked_arm_keys_.insert(held_arm_keys_.begin(), held_arm_keys_.end());
    } else {
      blocked_arm_keys_.clear();
    }
    held_arm_keys_.clear();
    arm_command_ = geometry_msgs::msg::Twist();
    PublishArm(false);
  }

  void Stop(bool block_held_keys = true) {
    if (timer_) timer_->stop();
    if (block_held_keys) {
      blocked_keys_.insert(held_keys_.begin(), held_keys_.end());
    } else {
      blocked_keys_.clear();
    }
    held_keys_.clear();
    held_buttons_.clear();
    command_ = geometry_msgs::msg::Twist();
    if (publisher_ && ros_context_ && ros_context_->is_valid()) publisher_->publish(command_);
  }

  rclcpp::Context::SharedPtr ros_context_;
  QTimer *timer_{nullptr};
  QTimer *arm_timer_{nullptr};
  QTimer *ros_timer_{nullptr};
  QSlider *speed_slider_{nullptr};
  QSlider *arm_speed_slider_{nullptr};
  QLabel *speed_label_{nullptr};
  QLabel *arm_speed_label_{nullptr};
  QPushButton *camera_toggle_{nullptr};
  QLabel *camera_image_{nullptr};
  QLabel *camera_status_{nullptr};
  QLabel *arm_status_{nullptr};
  std::set<int> held_keys_;
  std::set<int> blocked_keys_;
  std::set<int> held_arm_keys_;
  std::set<int> blocked_arm_keys_;
  std::set<int> held_buttons_;
  bool arm_rotation_mode_{false};
  bool servo_ready_{false};
  std::chrono::steady_clock::time_point servo_ready_at_{};
  int8_t servo_warning_{0};
  std::chrono::steady_clock::time_point servo_warning_at_{};
  geometry_msgs::msg::Twist command_;
  geometry_msgs::msg::Twist arm_command_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr arm_twist_publisher_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr arm_clutch_publisher_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr camera_subscription_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr servo_ready_subscription_;
  rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr servo_status_subscription_;
};

GZ_REGISTER_GUI_PLUGIN(StrawberryDrivePanel)

}  // namespace gazebo
