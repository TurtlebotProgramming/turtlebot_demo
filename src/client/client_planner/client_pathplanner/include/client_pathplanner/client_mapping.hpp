#pragma once

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"

class MapSaver : public rclcpp::Node
{
public:
    MapSaver();

private:
    void map_callback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
    void timer_callback(); 

    void save_pgm(const nav_msgs::msg::OccupancyGrid::SharedPtr msg,
                  const std::string &filename);
    void save_yaml(const nav_msgs::msg::OccupancyGrid::SharedPtr msg,
                   const std::string &filename);

    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    rclcpp::TimerBase::SharedPtr save_timer_; 
    nav_msgs::msg::OccupancyGrid::SharedPtr latest_map_; 

    std::string map_name_;
    std::string save_dir_;
    bool map_received_;
    int save_count_; 
};

class MapLoader : public rclcpp::Node
{
public:
    MapLoader();

private:
    void load_map();
    void publish_map();

    std::string map_file_;
    nav_msgs::msg::OccupancyGrid map_msg_;

    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
    rclcpp::TimerBase::SharedPtr publish_timer_;

};
