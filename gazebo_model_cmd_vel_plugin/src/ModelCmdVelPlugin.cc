#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/Model.hh>
#include <ignition/gazebo/components/Pose.hh>
#include <ignition/transport/Node.hh>
#include <ignition/math/Pose3.hh>
#include <ignition/math/Vector3.hh>
#include <ignition/plugin/Register.hh>

using namespace ignition;
using namespace gazebo;
using namespace systems;

class ModelCmdVelPlugin : public System, public ISystemConfigure, public ISystemPreUpdate {
  private: Model model{kNullEntity};
  private: transport::Node node;
  public: virtual void Configure(
    const Entity& entity,
    const std::shared_ptr<const sdf::Element>& sdf,
    EntityComponentManager& ecm,
    EventManager&
  ) override {
    this->model = Model(entity);
    if (!this->model.Valid(ecm)) {
      ignerr << "ModelCmdVelPlugin: invalid model.\n";
      return;
    }

    std::string topic = "/cmd_vel";
    if (sdf && sdf->HasElement("topic"))
      topic = sdf->Get<std::string>("topic");

    this->node.Subscribe(topic, &ModelCmdVelPlugin::OnCmdVel, this);
    ignmsg << "ModelCmdVelPlugin subscribed to " << topic << std::endl;
  }

  private: void OnCmdVel(const msgs::Twist& msg) {
    std::lock_guard<std::mutex> lock(this->mutex);
    this->linear_vel = math::Vector3d(msg.linear().x(), msg.linear().y(), msg.linear().z());
    this->angular_vel = math::Vector3d(msg.angular().x(), msg.angular().y(), msg.angular().z());
  }

  private: std::mutex mutex;
  private: math::Vector3d linear_vel{0, 0, 0};
  private: math::Vector3d angular_vel{0, 0, 0};
  public: void virtual PreUpdate(const UpdateInfo& info, EntityComponentManager& ecm) override {
    if (info.paused) return;

    std::lock_guard<std::mutex> lock(this->mutex);
    
    if (linear_vel.SquaredLength() == 0.0 && angular_vel.SquaredLength() == 0.0) return;

    auto poseComp = ecm.Component<components::Pose>(this->model.Entity());
    if (!poseComp) return;

    auto pose = poseComp->Data();
    double dt = std::chrono::duration<double>(info.dt).count();

    // Integrate linear and angular velocity
    math::Quaterniond rot = pose.Rot();
    pose.Pos() += rot.RotateVector(this->linear_vel) * dt;

    math::Vector3d euler = this->angular_vel * dt;
    rot *= math::Quaterniond::EulerToQuaternion(euler);
    pose.Set(pose.Pos(), rot);

    bool ok = ecm.SetComponentData<components::Pose>(this->model.Entity(), pose);

    ecm.SetChanged(
      this->model.Entity(),
      gz::sim::components::Pose::typeId,
      gz::sim::ComponentState::PeriodicChange
    );
  }
};

IGNITION_ADD_PLUGIN(ModelCmdVelPlugin,
                    ignition::gazebo::System,
                    ModelCmdVelPlugin::ISystemConfigure,
                    ModelCmdVelPlugin::ISystemPreUpdate)
IGNITION_ADD_PLUGIN_ALIAS(ModelCmdVelPlugin, "gazebo_model_cmd_vel_plugin")
