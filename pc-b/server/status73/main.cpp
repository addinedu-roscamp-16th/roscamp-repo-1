#include <rclcpp/rclcpp.hpp>
#include <frybot_interfaces/msg/arm_status.hpp>
#include <frybot_interfaces/msg/robot_status.hpp>
#include <iostream>
#include <iomanip>
#include <sstream>
#include <set>
#include <map>
using namespace std::chrono_literals;
using namespace frybot_interfaces::msg;
template<class T> std::string gid(const T& bytes) {
  std::ostringstream s;
  for (unsigned char b : bytes) s << std::hex << std::setw(2) << std::setfill('0') << int(b);
  return s.str();
}
int main(int argc,char** argv) {
  rclcpp::init(argc,argv);
  auto n=std::make_shared<rclcpp::Node>("status73_probe",rclcpp::NodeOptions().start_parameter_services(false).enable_rosout(false));
  std::map<std::string,std::map<std::string,int>> counts;
  auto arm=n->create_subscription<ArmStatus>("/fleet/arm_status",rclcpp::SensorDataQoS(),
    [&](const ArmStatus& msg,const rclcpp::MessageInfo& info){
      counts[gid(info.get_rmw_message_info().publisher_gid.data)][msg.arm_id]++;});
  auto robot=n->create_subscription<RobotStatus>("/fleet/robot_status",rclcpp::SensorDataQoS(),
    [&](const RobotStatus& msg,const rclcpp::MessageInfo& info){
      counts[gid(info.get_rmw_message_info().publisher_gid.data)][msg.robot_id]++;});
  auto end=std::chrono::steady_clock::now()+10s;
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(n);
  while(rclcpp::ok() && std::chrono::steady_clock::now()<end) executor.spin_once(100ms);
  std::map<std::string,std::set<std::string>> senders;
  for(auto topic:{"/fleet/arm_status","/fleet/robot_status","/fms/heartbeat"}) {
    auto pubs=n->get_publishers_info_by_topic(topic);
    std::cout<<topic<<" publishers="<<pubs.size()<<"\n";
    for(auto& p:pubs) {
      auto id=gid(p.endpoint_gid());
      std::cout<<p.node_namespace()<<(p.node_namespace()=="/"?"":"/")<<p.node_name()<<" "<<id;
      if(std::string(topic)!="/fms/heartbeat" && !counts.count(id)) std::cout<<" received=0";
      std::cout<<"\n";
    }
  }
  for(auto& [g,devices]:counts) for(auto& [id,num]:devices) {
    std::cout<<g<<" id="<<id<<" received="<<num<<"\n";
    senders[id].insert(g);
  }
  for(auto& [id,ids]:senders) if(ids.size()>1) std::cout<<"DUPLICATE ID: "<<id<<"\n";
  for(auto& [name,types]:n->get_topic_names_and_types())
    if(name.find("arm_job/_action/status")!=std::string::npos || name.find("joint_states")!=std::string::npos || name.find("robot_status")!=std::string::npos)
      std::cout<<name<<" publishers="<<n->count_publishers(name)<<"\n";
  rclcpp::shutdown();
}
