#include <mutex>
#include <cmath>
#include <algorithm>
#include <ignition/gazebo/Util.hh>
#include <chrono>
#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/Model.hh>
#include <ignition/gazebo/Link.hh>
#include <ignition/gazebo/components/LinearVelocity.hh>
#include <ignition/gazebo/components/AngularVelocity.hh>
#include <ignition/transport/Node.hh>
#include <ignition/msgs/twist.pb.h>
#include <ignition/plugin/Register.hh>
using namespace ignition;
class IdealDrive final : public gazebo::System, public gazebo::ISystemConfigure, public gazebo::ISystemPreUpdate {
  gazebo::Entity link{gazebo::kNullEntity}; transport::Node node; std::mutex mutex;
  msgs::Twist target; unsigned long sequence{0}, seen{0}; std::chrono::steady_clock::duration last{}; bool initialized{false};
 public:
  void Configure(const gazebo::Entity &e, const std::shared_ptr<const sdf::Element> &, gazebo::EntityComponentManager &ecm, gazebo::EventManager &) override {
    gazebo::Model model(e); link=model.LinkByName(ecm,"base_link");
    if (link==gazebo::kNullEntity) { ignerr << "IdealDrive missing base_link\n"; return; }
    node.Subscribe(model.Name(ecm)+"/cmd_vel", &IdealDrive::OnCommand, this);
    ignmsg << "IdealDrive: direct velocity override enabled\n";
  }
  void OnCommand(const msgs::Twist &m) { if (!std::isfinite(m.linear().x()) || !std::isfinite(m.linear().y()) || !std::isfinite(m.angular().z())) return; std::lock_guard<std::mutex> guard(mutex); target=m; ++sequence; }
  void PreUpdate(const gazebo::UpdateInfo &info, gazebo::EntityComponentManager &ecm) override {
    if (info.paused || link==gazebo::kNullEntity) return;
    if (!ecm.Component<gazebo::components::LinearVelocity>(link)) ecm.CreateComponent(link,gazebo::components::LinearVelocity());
    if (!ecm.Component<gazebo::components::AngularVelocity>(link)) ecm.CreateComponent(link,gazebo::components::AngularVelocity());
    msgs::Twist cmd; {std::lock_guard<std::mutex> guard(mutex); if (sequence!=seen) {seen=sequence; last=info.simTime; initialized=true;} cmd=target;}
    if (!initialized) return;
    if (info.simTime-last>std::chrono::milliseconds(500)) cmd.Clear();
    auto v=ecm.Component<gazebo::components::LinearVelocity>(link)->Data();
    auto w=ecm.Component<gazebo::components::AngularVelocity>(link)->Data();
    gazebo::Link l(link); l.SetLinearVelocity(ecm,math::Vector3d(cmd.linear().x(),cmd.linear().y(),v.Z()));
    // Simulation-only, bounded attitude damping; never changes upstream velocity commands.
    const auto pose = gazebo::worldPose(link, ecm);
    const auto angle = pose.Rot().Euler();
    const double dt = std::clamp(std::chrono::duration<double>(info.dt).count(), 0.0, 0.02);
    constexpr double kp = 60.0, kd = 15.0, max_rate = 2.0;
    const auto x = std::clamp(w.X() + dt * (-kp * angle.X() - kd * w.X()), -max_rate, max_rate);
    const auto y = std::clamp(w.Y() + dt * (-kp * angle.Y() - kd * w.Y()), -max_rate, max_rate);
    l.SetAngularVelocity(ecm, math::Vector3d(x, y, cmd.angular().z()));
  }
};
IGNITION_ADD_PLUGIN(IdealDrive, gazebo::System, IdealDrive::ISystemConfigure, IdealDrive::ISystemPreUpdate)
IGNITION_ADD_PLUGIN_ALIAS(IdealDrive, "diagnostic::IdealDrive")
