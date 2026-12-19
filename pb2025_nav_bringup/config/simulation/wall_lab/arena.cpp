// In-process Gazebo Fortress. Commands never leave the simulation process.
#include <ignition/gazebo/Server.hh>
#include <ignition/gazebo/ServerConfig.hh>
#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/Link.hh>
#include <ignition/gazebo/Model.hh>
#include <ignition/gazebo/Joint.hh>
#include <ignition/gazebo/Util.hh>
#include <ignition/gazebo/components/Model.hh>
#include <ignition/gazebo/components/Name.hh>
#include <ignition/plugin/Register.hh>
#include <algorithm>
#include <cmath>
namespace sim = ignition::gazebo;
using Vec = ignition::math::Vector3d;

// One simulator and one drive plugin per worker process.
struct Controls {
  double *out = nullptr;
  double vx = 0, vy = 0, spin = 0, rate = 0;
  double dyn_x = 0, dyn_y = 0, dyn_z = 0, dyn_yaw = 0;
  int dyn_enabled = 0;
  int tick = 0;
};
static Controls controls;

struct Drive : sim::System, sim::ISystemPreUpdate, sim::ISystemPostUpdate {
  sim::Link base;
  sim::Joint joint;
  void PreUpdate(const sim::UpdateInfo &, sim::EntityComponentManager &ecm) override {
    if (!base.Entity()) {
      sim::Model model(ecm.EntityByComponents(sim::components::Model(),
                                             sim::components::Name("omni")));
      base = sim::Link(model.LinkByName(ecm, "body"));
      joint = sim::Joint(model.JointByName(ecm, "yaw"));
      base.EnableVelocityChecks(ecm);
      joint.EnablePositionCheck(ecm);
    }
    auto dyn_entity = ecm.EntityByComponents(sim::components::Model(),
                                             sim::components::Name("dyn0"));
    if (dyn_entity != sim::kNullEntity && controls.dyn_enabled) {
      sim::Model dyn(dyn_entity);
      dyn.SetWorldPoseCmd(ecm, ignition::math::Pose3d(
          controls.dyn_x, controls.dyn_y, controls.dyn_z,
          0, 0, controls.dyn_yaw));
    }
    Vec v = base.WorldLinearVelocity(ecm).value_or(Vec::Zero);
    double w = base.WorldAngularVelocity(ecm).value_or(Vec::Zero).Z();
    // Equivalent planar omni traction, with a shared acceleration budget.
    auto yaw = sim::worldPose(base.Entity(), ecm).Rot().Yaw();
    double vx = controls.vx, vy = controls.vy;
    double spin = controls.spin, rate = controls.rate;
    Vec ref(vx * cos(yaw) - vy * sin(yaw), vx * sin(yaw) + vy * cos(yaw), 0);
    Vec a = (ref - v) / 0.060;
    a.Z(0);
    if (a.Length() > 4.5) a *= 4.5 / a.Length();
    double alpha = std::clamp((spin - w) / 0.05, -5., 5.);
    base.AddWorldWrench(ecm, 20 * a, Vec(0, 0, 1.6 * alpha));
    joint.SetVelocity(ecm, {rate});
  }
  void PostUpdate(const sim::UpdateInfo &info, const sim::EntityComponentManager &ecm) override {
    auto p = sim::worldPose(base.Entity(), ecm);
    auto v = base.WorldLinearVelocity(ecm).value();
    auto w = base.WorldAngularVelocity(ecm).value();
    auto j = joint.Position(ecm).value();
    double *s = controls.out + controls.tick++ * 8;
    s[0] = std::chrono::duration<double>(info.simTime).count();
    s[1] = p.Pos().X(); s[2] = p.Pos().Y(); s[3] = p.Rot().Yaw();
    s[4] = v.X(); s[5] = v.Y(); s[6] = w.Z(); s[7] = j.at(0);
  }
};

IGNITION_ADD_PLUGIN(Drive, sim::System, sim::ISystemPreUpdate, sim::ISystemPostUpdate)

struct Arena {
  std::unique_ptr<sim::Server> server;
  explicit Arena(const char *file) {
    sim::ServerConfig config;
    config.SetSdfFile(file);
    server = std::make_unique<sim::Server>(config);
  }
};

extern "C" Arena *arena_open(const char *file) { return new Arena(file); }
extern "C" int arena_step(Arena *arena, double *u, double *out, int n) {
  auto *a = &controls;
  a->out = out;
  a->tick = 0;
  a->vx = u[0]; a->vy = u[1];
  a->spin = std::clamp(u[2], -5., 5.);
  a->rate = std::clamp(u[3], -8., 8.);
  a->dyn_enabled = u[4] != 0.0 ? 1 : 0;
  a->dyn_x = u[5]; a->dyn_y = u[6]; a->dyn_z = u[7];
  a->dyn_yaw = 0.0;
  return arena->server->Run(true, n, false) ? a->tick : -1;
}
extern "C" void arena_close(Arena *a) { delete a; }
