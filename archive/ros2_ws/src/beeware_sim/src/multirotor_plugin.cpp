// BeeWare Project - Plugin Gazebo Classic (gazebo 11) pour quadricoptère.
//
// Le plugin souscrit 4 commandes normalisées (0..1) sur les topics ROS :
//   /beeware_sim/motor_<i>/command   (std_msgs/Float64)
// et applique au châssis (base_link) :
//   - une poussée totale F = Σ f_i selon l'axe z du body, avec
//     f_i = speed_i^2 * maxThrustPerMotor  (speed_i suit la commande avec une
//     constante de temps du 1er ordre) ;
//   - le couple Σ (r_i × F_i) + couple de lacet dir_i * yawMoment * f_i.
//
// Réglage de la "force des moteurs" : <maxThrustPerMotor> en newtons.
// Hover = m*g/4 par moteur. Ex. drone 1.2 kg -> ~3 N/moteur en hover ;
// maxThrustPerMotor = 15 N donne un rapport poussée/poids ~5 (agile).

#include <algorithm>
#include <array>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/Link.hh>
#include <gazebo/physics/Model.hh>
#include <gazebo/physics/World.hh>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>

namespace beeware_sim
{

class MultirotorPlugin : public gazebo::ModelPlugin
{
public:
  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    model_ = model;
    link_ = model_->GetLink("base_link");
    if (!link_) {
      gzerr << "[beeware_multirotor] base_link introuvable dans le modèle "
            << model_->GetName() << "\n";
      return;
    }

    max_thrust_ = sdf->Get<double>("maxThrustPerMotor", 15.0).first;
    yaw_moment_ = sdf->Get<double>("yawMoment", 0.016).first;  // m (bras de levier du couple de réaction)
    time_constant_ = sdf->Get<double>("timeConstant", 0.03).first;  // s (montée en régime moteur)
    const std::string ns = sdf->Get<std::string>("robotNamespace", "/beeware_sim").first;

    // Positions des moteurs ( repère body : x avant, y gauche, z haut )
    if (sdf->HasElement("motor")) {
      auto m = sdf->GetElement("motor");
      while (m) {
        gz::math::Vector3 pos = m->Get<gz::math::Vector3>("position");
        double dir = m->Get<double>("direction");
        motors_.push_back({pos, dir >= 0.0 ? 1.0 : -1.0, 0.0, 0.0});
        m = m->GetNextElement("motor");
      }
    } else {
      const double a = sdf->Get<double>("armLength", 0.11).first;
      const double z = 0.04;
      motors_ = {
        {{ a,  a, z},  1.0, 0.0, 0.0},
        {{-a,  a, z}, -1.0, 0.0, 0.0},
        {{-a, -a, z},  1.0, 0.0, 0.0},
        {{ a, -a, z}, -1.0, 0.0, 0.0},
      };
    }

    // Nœud ROS du plugin (le contexte rclcpp est initialisé par gazebo_ros_init
    // lancé par le launch gazebo_ros ; on ne réinitialise que si besoin).
    if (!rclcpp::ok()) {
      int argc = 0;
      rclcpp::init(argc, nullptr);
    }
    ros_node_ = rclcpp::Node::make_shared(
      "beeware_multirotor_" + model_->GetName());
    for (size_t i = 0; i < motors_.size(); ++i) {
      const std::string topic = ns + "/motor_" + std::to_string(i) + "/command";
      subs_[i] = ros_node_->create_subscription<std_msgs::msg::Float64>(
        topic, rclcpp::QoS(rclcpp::KeepLast(1)),
        [this, i](std_msgs::msg::Float64::SharedPtr msg) {
          std::lock_guard<std::mutex> lock(cmd_mutex_);
          motors_[i].cmd = std::clamp(msg->data, 0.0, 1.0);
        });
      gzmsg << "[beeware_multirotor] souscrit à " << topic << "\n";
    }
    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(ros_node_);
    spin_thread_ = std::thread([this]() { executor_->spin(); });

    last_time_ = model_->GetWorld()->SimTime();
    update_conn_ = gazebo::event::Events::ConnectWorldUpdateBegin(
      std::bind(&MultirotorPlugin::OnUpdate, this));
  }

  ~MultirotorPlugin() override
  {
    if (executor_) {
      executor_->cancel();
      if (spin_thread_.joinable()) spin_thread_.join();
    }
  }

private:
  struct Motor
  {
    gz::math::Vector3 pos;  // position dans le repère body (m)
    double dir;             // +1 CCW, -1 CW (couple de réaction)
    double cmd = 0.0;       // commande normalisée 0..1
    double speed = 0.0;     // régime lissé 0..1
  };

  void OnUpdate()
  {
    const auto now = model_->GetWorld()->SimTime();
    double dt = (now - last_time_).Double();
    last_time_ = now;
    if (dt <= 0.0) return;

    double total_force = 0.0;
    gz::math::Vector3 total_torque(0.0, 0.0, 0.0);
    {
      std::lock_guard<std::mutex> lock(cmd_mutex_);
      for (auto & m : motors_) {
        // 1er ordre : le régime moteur poursuit la commande
        m.speed += (m.cmd - m.speed) * std::min(1.0, dt / time_constant_);
        const double f = m.speed * m.speed * max_thrust_;  // poussée du moteur (N)
        total_force += f;
        // r × F avec F = (0,0,f)
        total_torque += gz::math::Vector3(m.pos.Y() * f, -m.pos.X() * f, 0.0);
        // couple de réaction de l'hélice autour de z
        total_torque.Z() += m.dir * yaw_moment_ * f;
      }
    }

    // poussée selon z du body, couples dans le repère body
    link_->AddRelativeForce(gz::math::Vector3(0.0, 0.0, total_force));
    link_->AddRelativeTorque(total_torque);
  }

  gazebo::physics::ModelPtr model_;
  gazebo::physics::LinkPtr link_;
  gazebo::event::ConnectionPtr update_conn_;
  gazebo::common::Time last_time_;

  std::vector<Motor> motors_;
  std::array<rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr, 8> subs_{};
  double max_thrust_ = 15.0;    // N par moteur à commande = 1
  double yaw_moment_ = 0.016;   // m
  double time_constant_ = 0.03; // s

  std::mutex cmd_mutex_;
  rclcpp::Node::SharedPtr ros_node_;
  rclcpp::executors::SingleThreadedExecutor::SharedPtr executor_;
  std::thread spin_thread_;
};

GZ_REGISTER_MODEL_PLUGIN(MultirotorPlugin)

}  // namespace beeware_sim
