// Simulation-only bridge. Never applies forces, changes poses, or replaces native motor plugins.
#include <array>
#include <vector>
#include <mutex>
#include <string>
#include <memory>
#include <utility>
#include <cmath>
#include <chrono>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/components/Actuators.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/double_v.pb.h>
#include <gz/msgs/empty.pb.h>
#include <gz/msgs/actuators.pb.h>
using namespace gz;
using namespace gz::sim;
class FullBridge: public System, public ISystemConfigure, public ISystemPreUpdate, public ISystemPostUpdate {
  Model model{kNullEntity};
  Entity base{kNullEntity};
  std::array<Entity,4> joints{};
  transport::Node node;
  std::mutex mu;
  std::array<double,4> cmd{0,0,0,0};
  std::vector<double> state;
  unsigned long seq=0, applied=0;
  bool Set(const msgs::Double_V &req,msgs::Boolean &rep) {
    if(req.data_size()!=4){rep.set_data(false);return true;}
    for(double v:req.data()) if(!std::isfinite(v)||v<0||v>1000){rep.set_data(false);return true;}
    std::lock_guard<std::mutex> lock(mu);
    for(int i=0;i<4;++i)cmd[i]=req.data(i);
    ++seq; rep.set_data(true);return true;
  }
  bool Get(const msgs::Empty &,msgs::Double_V &rep){
    std::lock_guard<std::mutex> lock(mu);
    for(double v:state)rep.add_data(v);
    return true;
  }
 public:
  void Configure(const Entity &e,const std::shared_ptr<const sdf::Element> &,EntityComponentManager &ecm,EventManager &) override {
    model=Model(e);base=model.LinkByName(ecm,"base_link");
    if(base==kNullEntity)return;
    Link(base).EnableVelocityChecks(ecm);
    for(int i=0;i<4;++i){joints[i]=model.JointByName(ecm,"rotor_"+std::to_string(i)+"_joint");if(joints[i]==kNullEntity)return;
      if(!ecm.Component<components::JointVelocity>(joints[i]))ecm.CreateComponent(joints[i],components::JointVelocity());}
    msgs::Actuators zero;for(int i=0;i<4;++i)zero.add_velocity(0);
    if(!ecm.Component<components::Actuators>(e))ecm.CreateComponent(e,components::Actuators(zero));
    node.Advertise("/x500_v1/set_motors",&FullBridge::Set,this);
    node.Advertise("/x500_v1/state",&FullBridge::Get,this);
  }
  void PreUpdate(const UpdateInfo &,EntityComponentManager &ecm) override {
    if(base==kNullEntity)return;
    std::lock_guard<std::mutex> lock(mu);
    auto *c=ecm.Component<components::Actuators>(model.Entity());
    if(!c)return;
    msgs::Actuators a;for(double v:cmd)a.add_velocity(v);
    c->Data()=a;applied=seq;
  }
  void PostUpdate(const UpdateInfo &info,const EntityComponentManager &ecm) override {
    if(base==kNullEntity)return;
    Link l(base);auto p=l.WorldPose(ecm);auto v=l.WorldLinearVelocity(ecm);auto w=l.WorldAngularVelocity(ecm);
    if(!p||!v||!w)return;
    auto q=p->Rot();auto wb=q.RotateVectorReverse(*w);
    std::vector<double> s{std::chrono::duration<double>(info.simTime).count(),double(info.iterations),double(info.paused),0.,p->Pos().X(),p->Pos().Y(),p->Pos().Z(),v->X(),v->Y(),v->Z(),q.X(),q.Y(),q.Z(),q.W(),wb.X(),wb.Y(),wb.Z()};
    for(auto j:joints){auto *c=ecm.Component<components::JointVelocity>(j);if(!c||c->Data().empty())return;s.push_back(c->Data()[0]*10.0);}
    std::lock_guard<std::mutex> lock(mu);s[3]=double(applied);state=std::move(s);
  }
};
GZ_ADD_PLUGIN(FullBridge,System,ISystemConfigure,ISystemPreUpdate,ISystemPostUpdate)
GZ_ADD_PLUGIN_ALIAS(FullBridge,"x500::FullBridge")
