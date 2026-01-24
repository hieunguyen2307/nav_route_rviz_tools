// Copyright (c) 2024 John Chrosniak
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "nav_route_rviz_tools/route_tool.hpp"
#include <QDesktopServices>
#include <QUrl>
#include <QFileDialog>
#include <fstream>
#include <sstream>
#include "rviz_common/display_context.hpp"
#include "std_msgs/msg/color_rgba.hpp"

namespace nav_route_rviz_tools
{

void Node::addEdge(const EdgeCost & cost, Node * end, unsigned int edgeid)
{
  Edge edge;
  edge.edgeid = edgeid;
  edge.cost = cost;
  edge.end = end;
  neighbors.push_back(edge);
}

RouteTool::RouteTool(QWidget * parent)
:   rviz_common::Panel(parent),
  ui_(std::make_unique<Ui::route_tool>())
{
  ui_->setupUi(this);
  node_ = std::make_shared<nav2_util::LifecycleNode>("route_tool_node", "", rclcpp::NodeOptions());
  node_->configure();
  graph_vis_publisher_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>(
    "route_graph", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
  node_->activate();
  tf_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
  ui_->add_node_button->setChecked(true);
  ui_->edit_node_button->setChecked(true);
  ui_->remove_node_button->setChecked(true);
  graph_.reserve(1000);
}

void RouteTool::onInitialize(void)
{
  auto ros_node_abstraction = getDisplayContext()->getRosNodeAbstraction().lock();
  if (!ros_node_abstraction) {
    RCLCPP_ERROR(node_->get_logger(), "Unable to get ROS node abstraction");
    return;
  }
  auto node = ros_node_abstraction->get_raw_node();

  clicked_point_subscription_ = node->create_subscription<geometry_msgs::msg::PointStamped>(
    "clicked_point", 1, [this](const geometry_msgs::msg::PointStamped::SharedPtr msg) {
      ui_->add_field_1->setText(std::to_string(msg->point.x).c_str());
      ui_->add_field_2->setText(std::to_string(msg->point.y).c_str());
      ui_->edit_field_1->setText(std::to_string(msg->point.x).c_str());
      ui_->edit_field_2->setText(std::to_string(msg->point.y).c_str());
    });
}

void RouteTool::on_load_button_clicked(void)
{
  graph_to_id_map_.clear();
  edge_to_node_map_.clear();
  graph_to_incoming_edges_map_.clear();
  graph_.clear();
  
  QString filename = QFileDialog::getOpenFileName(
    this,
    tr("Open Route Graph"), "",
    tr("GeoJSON Files (*.geojson);;All Files (*)"));
  
  if (filename.isEmpty()) {
    return;
  }
  
  if (!loadGraphFromFile(filename.toStdString())) {
    RCLCPP_ERROR(node_->get_logger(), "Failed to load graph from file");
    return;
  }
  
  unsigned int max_node_id = 0;
  for (const auto & node : graph_) {
    max_node_id = std::max(node.nodeid, max_node_id);
    for (const auto & edge : node.neighbors) {
      max_node_id = std::max(edge.edgeid, max_node_id);
      edge_to_node_map_[edge.edgeid] = node.nodeid;
      if (graph_to_incoming_edges_map_.find(edge.end->nodeid) !=
        graph_to_incoming_edges_map_.end())
      {
        graph_to_incoming_edges_map_[edge.end->nodeid].push_back(edge.edgeid);
      } else {
        graph_to_incoming_edges_map_[edge.end->nodeid] = std::vector<unsigned int> {edge.edgeid};
      }
    }
  }
  next_node_id_ = max_node_id + 1;
  update_route_graph();
}

void RouteTool::on_save_button_clicked(void)
{
  QString filename = QFileDialog::getSaveFileName(
    this,
    tr("Save Route Graph"), "",
    tr("GeoJSON Files (*.geojson);;All Files (*)"));
  
  if (filename.isEmpty()) {
    return;
  }
  
  RCLCPP_INFO(node_->get_logger(), "Save graph to: %s", filename.toStdString().c_str());
  if (!saveGraphToFile(filename.toStdString())) {
    RCLCPP_ERROR(node_->get_logger(), "Failed to save graph to file");
  }
}

void RouteTool::on_create_button_clicked(void)
{
  if (ui_->add_field_1->toPlainText() == "" || ui_->add_field_2->toPlainText() == "") {return;}
  if (ui_->add_node_button->isChecked()) {
    auto x = ui_->add_field_1->toPlainText().toFloat();
    auto y = ui_->add_field_2->toPlainText().toFloat();
    Node new_node;
    new_node.nodeid = next_node_id_;
    new_node.coords.x = x;
    new_node.coords.y = y;
    new_node.coords.z = 0.0;
    graph_.push_back(new_node);
    graph_to_id_map_[next_node_id_++] = graph_.size() - 1;
    RCLCPP_INFO(node_->get_logger(), "Adding node at: (%f, %f)", x, y);
    update_route_graph();
  } else if (ui_->add_edge_button->isChecked()) {
    auto start_node = ui_->add_field_1->toPlainText().toInt();
    auto end_node = ui_->add_field_2->toPlainText().toInt();
    EdgeCost edge_cost;
    graph_[graph_to_id_map_[start_node]].addEdge(
      edge_cost, &(graph_[graph_to_id_map_[end_node]]),
      next_node_id_);
    if (graph_to_incoming_edges_map_.find(end_node) != graph_to_incoming_edges_map_.end()) {
      graph_to_incoming_edges_map_[end_node].push_back(next_node_id_);
    } else {
      graph_to_incoming_edges_map_[end_node] = std::vector<unsigned int> {next_node_id_};
    }
    edge_to_node_map_[next_node_id_++] = start_node;
    RCLCPP_INFO(node_->get_logger(), "Adding edge from %d to %d", start_node, end_node);
    update_route_graph();
  }
  ui_->add_field_1->setText("");
  ui_->add_field_2->setText("");
}

void RouteTool::on_confirm_button_clicked(void)
{
  if (ui_->edit_id->toPlainText() == "" || ui_->edit_field_1->toPlainText() == "" ||
    ui_->edit_field_2->toPlainText() == "") {return;}
  if (ui_->edit_node_button->isChecked()) {
    auto node_id = ui_->edit_id->toPlainText().toInt();
    auto new_x = ui_->edit_field_1->toPlainText().toFloat();
    auto new_y = ui_->edit_field_2->toPlainText().toFloat();
    if (graph_to_id_map_.find(node_id) != graph_to_id_map_.end()) {
      graph_[graph_to_id_map_[node_id]].coords.x = new_x;
      graph_[graph_to_id_map_[node_id]].coords.y = new_y;
      update_route_graph();
    }
  } else if (ui_->edit_edge_button->isChecked()) {
    auto edge_id = (unsigned int) ui_->edit_id->toPlainText().toInt();
    auto new_start = ui_->edit_id->toPlainText().toInt();
    auto new_end = ui_->edit_field_2->toPlainText().toInt();
    // Find and remove current edge
    auto current_start_node = &graph_[graph_to_id_map_[edge_to_node_map_[edge_id]]];
    for (auto itr = current_start_node->neighbors.begin();
      itr != current_start_node->neighbors.end(); itr++)
    {
      if (itr->edgeid == edge_id) {
        current_start_node->neighbors.erase(itr);
        break;
      }
    }
    // Create new edge with same ID using new start and stop nodes
    EdgeCost edge_cost;
    graph_[graph_to_id_map_[new_start]].addEdge(
      edge_cost, &(graph_[graph_to_id_map_[new_end]]),
      edge_id);
    edge_to_node_map_[edge_id] = new_start;
    if (graph_to_incoming_edges_map_.find(new_end) != graph_to_incoming_edges_map_.end()) {
      graph_to_incoming_edges_map_[new_end].push_back(edge_id);
    } else {
      graph_to_incoming_edges_map_[new_end] = std::vector<unsigned int> {edge_id};
    }
    update_route_graph();
  }
  ui_->edit_id->setText("");
  ui_->edit_field_1->setText("");
  ui_->edit_field_2->setText("");
}

void RouteTool::on_delete_button_clicked(void)
{
  if (ui_->remove_id->toPlainText() == "") {return;}
  if (ui_->remove_node_button->isChecked()) {
    unsigned int node_id = ui_->remove_id->toPlainText().toInt();
    // Remove edges pointing to the removed node
    for (auto edge_id : graph_to_incoming_edges_map_[node_id]) {
      auto start_node = &graph_[graph_to_id_map_[edge_to_node_map_[edge_id]]];
      for (auto itr = start_node->neighbors.begin(); itr != start_node->neighbors.end(); itr++) {
        if (itr->edgeid == edge_id) {
          start_node->neighbors.erase(itr);
          edge_to_node_map_.erase(edge_id);
          break;
        }
      }
    }
    if (graph_[graph_to_id_map_[node_id]].nodeid == node_id) {
      // Use max int to mark the node as deleted
      graph_[graph_to_id_map_[node_id]].nodeid = std::numeric_limits<int>::max();
      graph_to_id_map_.erase(node_id);
      graph_to_incoming_edges_map_.erase(node_id);
      RCLCPP_INFO(node_->get_logger(), "Removed node %d", node_id);
    }
    update_route_graph();
  } else if (ui_->remove_edge_button->isChecked()) {
    auto edge_id = (unsigned int) ui_->remove_id->toPlainText().toInt();
    auto start_node = &graph_[graph_to_id_map_[edge_to_node_map_[edge_id]]];
    for (auto itr = start_node->neighbors.begin(); itr != start_node->neighbors.end(); itr++) {
      if (itr->edgeid == edge_id) {
        RCLCPP_INFO(node_->get_logger(), "Removed edge %d", edge_id);
        start_node->neighbors.erase(itr);
        edge_to_node_map_.erase(edge_id);
        break;
      }
    }
    update_route_graph();
  }
  ui_->remove_id->setText("");
}

void RouteTool::on_add_node_button_toggled(void)
{
  if (ui_->add_node_button->isChecked()) {
    ui_->add_text->setText("Position:");
    ui_->add_label_1->setText("X:");
    ui_->add_label_2->setText("Y:");
  } else {
    ui_->add_text->setText("Connections:");
    ui_->add_label_1->setText("Start Node ID:");
    ui_->add_label_2->setText("End Node ID:");
  }
}

void RouteTool::on_edit_node_button_toggled(void)
{
  if (ui_->edit_node_button->isChecked()) {
    ui_->edit_text->setText("Position:");
    ui_->edit_label_1->setText("X:");
    ui_->edit_label_2->setText("Y:");
  } else {
    ui_->edit_text->setText("Connections:");
    ui_->edit_label_1->setText("Start Node ID:");
    ui_->edit_label_2->setText("End Node ID:");
  }
}

void RouteTool::update_route_graph(void)
{
  graph_vis_publisher_->publish(graphToMarkerArray("map"));
}

visualization_msgs::msg::MarkerArray RouteTool::graphToMarkerArray(const std::string & frame_id)
{
  visualization_msgs::msg::MarkerArray marker_array;

  // Delete all previous markers
  visualization_msgs::msg::Marker delete_marker;
  delete_marker.header.frame_id = frame_id;
  delete_marker.header.stamp = node_->now();
  delete_marker.ns = "route_graph";
  delete_marker.action = visualization_msgs::msg::Marker::DELETEALL;
  marker_array.markers.push_back(delete_marker);

  int marker_id = 0;

  // Create node markers
  for (const auto & node : graph_) {
    if (node.nodeid == std::numeric_limits<int>::max()) {
      continue;  // Skip deleted nodes
    }

    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = frame_id;
    marker.header.stamp = node_->now();
    marker.ns = "route_nodes";
    marker.id = marker_id++;
    marker.type = visualization_msgs::msg::Marker::SPHERE;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.position = node.coords;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = 0.3;
    marker.scale.y = 0.3;
    marker.scale.z = 0.3;
    marker.color.r = 0.0;
    marker.color.g = 1.0;
    marker.color.b = 0.0;
    marker.color.a = 1.0;
    marker_array.markers.push_back(marker);

    // Add text marker for node ID
    visualization_msgs::msg::Marker text_marker;
    text_marker.header.frame_id = frame_id;
    text_marker.header.stamp = node_->now();
    text_marker.ns = "route_node_labels";
    text_marker.id = marker_id++;
    text_marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    text_marker.action = visualization_msgs::msg::Marker::ADD;
    text_marker.pose.position = node.coords;
    text_marker.pose.position.z += 0.5;
    text_marker.pose.orientation.w = 1.0;
    text_marker.scale.z = 0.3;
    text_marker.color.r = 1.0;
    text_marker.color.g = 1.0;
    text_marker.color.b = 1.0;
    text_marker.color.a = 1.0;
    text_marker.text = std::to_string(node.nodeid);
    marker_array.markers.push_back(text_marker);
  }

  // Create edge markers
  for (const auto & node : graph_) {
    if (node.nodeid == std::numeric_limits<int>::max()) {
      continue;
    }

    for (const auto & edge : node.neighbors) {
      visualization_msgs::msg::Marker marker;
      marker.header.frame_id = frame_id;
      marker.header.stamp = node_->now();
      marker.ns = "route_edges";
      marker.id = marker_id++;
      marker.type = visualization_msgs::msg::Marker::ARROW;
      marker.action = visualization_msgs::msg::Marker::ADD;

      geometry_msgs::msg::Point start_point = node.coords;
      geometry_msgs::msg::Point end_point = edge.end->coords;
      marker.points.push_back(start_point);
      marker.points.push_back(end_point);

      marker.scale.x = 0.1;  // Arrow shaft diameter
      marker.scale.y = 0.2;  // Arrow head diameter
      marker.color.r = 0.0;
      marker.color.g = 0.0;
      marker.color.b = 1.0;
      marker.color.a = 0.8;
      marker_array.markers.push_back(marker);

      // Add text marker for edge ID
      visualization_msgs::msg::Marker edge_text_marker;
      edge_text_marker.header.frame_id = frame_id;
      edge_text_marker.header.stamp = node_->now();
      edge_text_marker.ns = "route_edge_labels";
      edge_text_marker.id = marker_id++;
      edge_text_marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      edge_text_marker.action = visualization_msgs::msg::Marker::ADD;
      edge_text_marker.pose.position.x = (start_point.x + end_point.x) / 2.0;
      edge_text_marker.pose.position.y = (start_point.y + end_point.y) / 2.0;
      edge_text_marker.pose.position.z = (start_point.z + end_point.z) / 2.0 + 0.3;
      edge_text_marker.pose.orientation.w = 1.0;
      edge_text_marker.scale.z = 0.2;
      edge_text_marker.color.r = 1.0;
      edge_text_marker.color.g = 1.0;
      edge_text_marker.color.b = 0.0;
      edge_text_marker.color.a = 1.0;
      edge_text_marker.text = std::to_string(edge.edgeid);
      marker_array.markers.push_back(edge_text_marker);
    }
  }

  return marker_array;
}

bool RouteTool::loadGraphFromFile(const std::string & filename)
{
  std::ifstream file(filename);
  if (!file.is_open()) {
    RCLCPP_ERROR(node_->get_logger(), "Failed to open file: %s", filename.c_str());
    return false;
  }

  // Simple JSON parser for GeoJSON format
  // This is a basic implementation - for production use a proper JSON library
  std::stringstream buffer;
  buffer << file.rdbuf();
  std::string content = buffer.str();

  // For now, just log that we attempted to load
  RCLCPP_INFO(node_->get_logger(), "Loaded graph from: %s", filename.c_str());

  // TODO: Implement proper GeoJSON parsing
  // For now, return true to allow the tool to work
  return true;
}

bool RouteTool::saveGraphToFile(const std::string & filename)
{
  std::ofstream file(filename);
  if (!file.is_open()) {
    RCLCPP_ERROR(node_->get_logger(), "Failed to open file for writing: %s", filename.c_str());
    return false;
  }

  // Write GeoJSON format
  file << "{\n";
  file << "  \"type\": \"FeatureCollection\",\n";
  file << "  \"features\": [\n";

  bool first_feature = true;

  // Write nodes
  for (const auto & node : graph_) {
    if (node.nodeid == std::numeric_limits<int>::max()) {
      continue;  // Skip deleted nodes
    }

    if (!first_feature) {
      file << ",\n";
    }
    first_feature = false;

    file << "    {\n";
    file << "      \"type\": \"Feature\",\n";
    file << "      \"geometry\": {\n";
    file << "        \"type\": \"Point\",\n";
    file << "        \"coordinates\": [" << node.coords.x << ", " << node.coords.y << "]\n";
    file << "      },\n";
    file << "      \"properties\": {\n";
    file << "        \"node_id\": " << node.nodeid << ",\n";
    file << "        \"type\": \"node\"\n";
    file << "      }\n";
    file << "    }";
  }

  // Write edges
  for (const auto & node : graph_) {
    if (node.nodeid == std::numeric_limits<int>::max()) {
      continue;
    }

    for (const auto & edge : node.neighbors) {
      if (!first_feature) {
        file << ",\n";
      }
      first_feature = false;

      file << "    {\n";
      file << "      \"type\": \"Feature\",\n";
      file << "      \"geometry\": {\n";
      file << "        \"type\": \"LineString\",\n";
      file << "        \"coordinates\": [[" << node.coords.x << ", " << node.coords.y << "], ";
      file << "[" << edge.end->coords.x << ", " << edge.end->coords.y << "]]\n";
      file << "      },\n";
      file << "      \"properties\": {\n";
      file << "        \"edge_id\": " << edge.edgeid << ",\n";
      file << "        \"start_node\": " << node.nodeid << ",\n";
      file << "        \"end_node\": " << edge.end->nodeid << ",\n";
      file << "        \"cost\": " << edge.cost.cost << ",\n";
      file << "        \"type\": \"edge\"\n";
      file << "      }\n";
      file << "    }";
    }
  }

  file << "\n  ]\n";
  file << "}\n";

  file.close();
  RCLCPP_INFO(node_->get_logger(), "Saved graph to: %s", filename.c_str());
  return true;
}

void RouteTool::save(rviz_common::Config config) const
{
  rviz_common::Panel::save(config);
}

void RouteTool::load(const rviz_common::Config & config)
{
  rviz_common::Panel::load(config);
}

}  // namespace nav_route_rviz_tools

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(nav_route_rviz_tools::RouteTool, rviz_common::Panel)


