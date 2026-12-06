// Simulation-only prescribed moving obstacle. Never changes the UAV or payload.
#include <cmath>
#include <chrono>
#include <memory>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Model.hh>
#include <gz/math/Pose3.hh>
#include <sdf/Element.hh>
using namespace gz; using namespace gz::sim;
class CrowdMotion : public System, public ISystemConfigure, public ISystemPreUpdate {
 Model model{kNullEntity}; double cx=0,cy=0,ax=0,ay=0,w=0,phase=0;
 public:
 void Configure(const Entity &e,const std::shared_ptr<const sdf::Element> &s,EntityComponentManager &,EventManager &) override {
  model=Model(e);cx=s->Get<double>("cx");cy=s->Get<double>("cy");ax=s->Get<double>("ax");ay=s->Get<double>("ay");w=s->Get<double>("omega");phase=s->Get<double>("phase");
 }
 void PreUpdate(const UpdateInfo &info,EntityComponentManager &ecm) override {
  if(info.paused||model.Entity()==kNullEntity)return;
  double t=std::chrono::duration<double>(info.simTime).count();
  double q=std::sin(w*t+phase);
  model.SetWorldPoseCmd(ecm,math::Pose3d(cx+ax*q,cy+ay*q,1.75,0,0,0));
 }
};
GZ_ADD_PLUGIN(CrowdMotion,System,ISystemConfigure,ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(CrowdMotion,"x500::CrowdMotion")
