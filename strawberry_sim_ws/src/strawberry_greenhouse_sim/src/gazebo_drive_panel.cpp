#include <array>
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
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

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

    auto *hint = new QLabel("Hold arrows / WASD or buttons to drive\nRelease to stop; Space is STOP", this);
    hint->setAlignment(Qt::AlignCenter);
    layout->addWidget(hint);

    speed_label_ = new QLabel(this);
    speed_label_->setAlignment(Qt::AlignCenter);
    layout->addWidget(speed_label_);
    speed_slider_ = new QSlider(Qt::Horizontal, this);
    speed_slider_->setFocusPolicy(Qt::NoFocus);
    speed_slider_->setRange(0, 4);
    speed_slider_->setTickInterval(1);
    speed_slider_->setTickPosition(QSlider::TicksBelow);
    speed_slider_->setValue(2);
    layout->addWidget(speed_slider_);
    QObject::connect(speed_slider_, &QSlider::valueChanged, this, [this]() {
      UpdateSpeedLabel();
      UpdateMotion();
    });
    UpdateSpeedLabel();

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
      setFixedSize(340, show ? 540 : 255);
    });
    setFixedSize(340, 540);
    move(10, 10);

    timer_ = new QTimer(this);
    timer_->setInterval(50);
    QObject::connect(timer_, &QTimer::timeout, this, [this]() { OnTick(); });

    // Gazebo owns this process. A private ROS context avoids replacing Gazebo's
    // SIGINT/SIGTERM handlers with rclcpp's process-wide handlers.
    ros_context_ = std::make_shared<rclcpp::Context>();
    ros_context_->init(0, nullptr);
    node_ = rclcpp::Node::make_shared(
        "strawberry_gazebo_drive", rclcpp::NodeOptions().context(ros_context_));
    publisher_ = node_->create_publisher<geometry_msgs::msg::Twist>("/key_vel", 10);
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
    if (ros_timer_) ros_timer_->stop();
    camera_subscription_.reset();
    publisher_.reset();
    node_.reset();
    if (ros_context_ && ros_context_->is_valid()) ros_context_->shutdown("Gazebo GUI closed");
  }

 private:
  bool eventFilter(QObject *watched, QEvent *event) override {
    if (event->type() == QEvent::KeyRelease) {
      auto *key_event = static_cast<QKeyEvent *>(event);
      if (held_keys_.count(key_event->key()) != 0 ||
          blocked_keys_.count(key_event->key()) != 0) {
        if (key_event->isAutoRepeat()) return true;
        blocked_keys_.erase(key_event->key());
        if (held_keys_.erase(key_event->key()) != 0) UpdateMotion();
      }
    } else if (event->type() == QEvent::WindowDeactivate ||
               event->type() == QEvent::ApplicationDeactivate) {
      Stop(false);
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
                       [this]() { Stop(); });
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
      case Qt::Key_Space: Stop(); return true;
      default: return false;
    }
  }

  bool OnKeyRelease(const common::KeyEvent &event) {
    if (blocked_keys_.erase(event.key) != 0) return true;
    if (held_keys_.erase(event.key) == 0) return false;
    UpdateMotion();
    return true;
  }

  bool Held(int arrow, int letter) const {
    return held_keys_.count(arrow) || held_keys_.count(letter) ||
           held_buttons_.count(arrow);
  }

  void UpdateSpeedLabel() {
    speed_label_->setText(
        QString("Speed %1 m/s  |  turn %2 rad/s")
            .arg(kLinearSpeeds[speed_slider_->value()], 0, 'f', 2)
            .arg(kAngularSpeeds[speed_slider_->value()], 0, 'f', 2));
  }

  void UpdateMotion() {
    if (!ros_context_->is_valid()) return;
    command_.linear.x = kLinearSpeeds[speed_slider_->value()] *
        (static_cast<int>(Held(Qt::Key_Up, Qt::Key_W)) -
         static_cast<int>(Held(Qt::Key_Down, Qt::Key_S)));
    command_.angular.z = kAngularSpeeds[speed_slider_->value()] *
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
  static constexpr std::array<double, 5> kLinearSpeeds{0.08, 0.12, 0.16, 0.24, 0.32};
  static constexpr std::array<double, 5> kAngularSpeeds{0.30, 0.45, 0.60, 0.90, 1.20};
  QTimer *timer_{nullptr};
  QTimer *ros_timer_{nullptr};
  QSlider *speed_slider_{nullptr};
  QLabel *speed_label_{nullptr};
  QPushButton *camera_toggle_{nullptr};
  QLabel *camera_image_{nullptr};
  QLabel *camera_status_{nullptr};
  std::set<int> held_keys_;
  std::set<int> blocked_keys_;
  std::set<int> held_buttons_;
  geometry_msgs::msg::Twist command_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr camera_subscription_;
};

GZ_REGISTER_GUI_PLUGIN(StrawberryDrivePanel)

}  // namespace gazebo
