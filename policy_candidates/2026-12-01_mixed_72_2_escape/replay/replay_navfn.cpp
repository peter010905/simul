// Read a recorded raw Nav2 costmap and submit each world-frame goal to the installed plugin.
#include <fstream>
#include <iostream>
#include <iomanip>
#include <nav2_navfn_planner/navfn_planner.hpp>
#include <nav2_smac_planner/smac_planner_2d.hpp>
#include <nav2_costmap_2d/costmap_2d_ros.hpp>
#include <rclcpp/rclcpp.hpp>
int main(int argc, char** argv) {
  if(argc != 2) return 2;
  rclcpp::init(argc, argv);
  unsigned int w,h;
  double res,ox,oy,x,y;
  if(!(std::cin >> w >> h >> res >> ox >> oy >> x >> y)) return 2;
  std::vector<unsigned char> costs(w*h);
  std::ifstream raw(argv[1],std::ios::binary);
  if(!raw.read(reinterpret_cast<char*>(costs.data()),costs.size())) return 2;
  auto node=std::make_shared<rclcpp_lifecycle::LifecycleNode>("replay_navfn");
  auto cm=std::make_shared<nav2_costmap_2d::Costmap2DROS>("replay_cost");
  cm->set_parameter(rclcpp::Parameter("plugins",std::vector<std::string>{}));
  cm->configure();
  auto * grid=cm->getCostmap();
  grid->resizeMap(w,h,res,ox,oy);
  nav2_navfn_planner::NavfnPlanner planner;
  auto tf=std::make_shared<tf2_ros::Buffer>(node->get_clock());
  planner.configure(node,"GridBased",tf,cm);
  nav2_smac_planner::SmacPlanner2D recovery;
  node->declare_parameter("RecoveryGrid.allow_unknown",false);
  node->declare_parameter("RecoveryGrid.tolerance",0.05);
  recovery.configure(node,"RecoveryGrid",tf,cm);
  geometry_msgs::msg::PoseStamped start,goal;
  start.header.frame_id=goal.header.frame_id="map";
  start.pose.orientation.w=goal.pose.orientation.w=1.;
  start.pose.position.x=x; start.pose.position.y=y;
  while(std::cin >> goal.pose.position.x >> goal.pose.position.y) {
    std::copy(costs.begin(),costs.end(),grid->getCharMap());
    size_t count=0;
    try { count=planner.createPlan(start,goal,[]{return false;}).poses.size(); }
    catch(const std::exception &e) { std::cerr << e.what() << '\n'; }
    std::copy(costs.begin(),costs.end(),grid->getCharMap());
    size_t alt=0;
    try { alt=recovery.createPlan(start,goal,[]{return false;}).poses.size(); }
    catch(const std::exception &e) { std::cerr << e.what() << '\n'; }
    std::cout << std::setprecision(12) << "GOAL " << goal.pose.position.x << ' '
              << goal.pose.position.y << ' ' << count << ' ' << alt << '\n';
  }
  recovery.cleanup(); planner.cleanup(); cm->cleanup(); rclcpp::shutdown();
}
