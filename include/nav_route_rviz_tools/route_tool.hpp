#ifndef NAV_ROUTE_RVIZ_TOOLS__ROUTE_TOOL_HPP_
#define NAV_ROUTE_RVIZ_TOOLS__ROUTE_TOOL_HPP_

#include <ui_route_tool.h>
#include <limits>
#include <memory>
#include <string>
#include <vector>
#include <map>
#include <unordered_map>
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "rviz_common/panel.hpp"
#include "std_msgs/msg/int16.hpp"
#include "std_msgs/msg/string.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "tf2_ros/buffer.h"


namespace nav_route_rviz_tools
{

// Simple types to replace nav2_route dependencies
struct Node {
  unsigned int nodeid;
  geometry_msgs::msg::Point coords;
  std::vector<struct Edge> neighbors;
  
  void addEdge(const struct EdgeCost & cost, Node * end, unsigned int edgeid);
};

struct EdgeCost {
  double cost = 1.0;
};

struct Edge {
  unsigned int edgeid;
  EdgeCost cost;
  Node * end;
};

using Graph = std::vector<Node>;
using GraphToIDMap = std::unordered_map<unsigned int, unsigned int>;
using GraphToIncomingEdgesMap = std::unordered_map<unsigned int, std::vector<unsigned int>>;

/**
 * RViz Panel for creating and editing route graphs
 */
class RouteTool : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit RouteTool(QWidget * parent = nullptr);

  void onInitialize() override;

  virtual void save(rviz_common::Config config) const;
  virtual void load(const rviz_common::Config & config);

private Q_SLOTS:
  void on_load_button_clicked(void);
  void on_save_button_clicked(void);
  void on_create_button_clicked(void);
  void on_confirm_button_clicked(void);
  void on_delete_button_clicked(void);
  void on_add_node_button_toggled(void);
  void on_edit_node_button_toggled(void);

protected:
  std::unique_ptr<Ui::route_tool> ui_;

private:
  void update_route_graph(void);
  bool loadGraphFromFile(const std::string & filename);
  bool saveGraphToFile(const std::string & filename);
  visualization_msgs::msg::MarkerArray graphToMarkerArray(const std::string & frame_id);
  
  nav2_util::LifecycleNode::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  Graph graph_;
  GraphToIDMap graph_to_id_map_;
  GraphToIDMap edge_to_node_map_;
  GraphToIncomingEdgesMap graph_to_incoming_edges_map_;

  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr graph_vis_publisher_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr clicked_point_subscription_;

  unsigned int next_node_id_ = 0;
};

}  // namespace nav_route_rviz_tools

#endif  // NAV_ROUTE_RVIZ_TOOLS__ROUTE_TOOL_HPP_

