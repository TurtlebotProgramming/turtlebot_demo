#include "../include/client_follower/client_mapping.hpp"

#include <opencv2/opencv.hpp>
#include <yaml-cpp/yaml.h>

#include <filesystem>
#include <fstream>
#include <functional>
#include <chrono>

using std::placeholders::_1;
namespace fs = std::filesystem;
/*


맵핑을 할 때만 실행시키는 노드


*/
MapSaver::MapSaver()
    : Node("map_saver"), map_received_(false), save_count_(0)
{
    this->declare_parameter<std::string>("map_name", "my_map");
    this->declare_parameter<std::string>("save_directory", "./maps");
    this->declare_parameter<int>("save_interval_sec", 10); //  저장 주기 파라미터

    map_name_ = this->get_parameter("map_name").as_string();
    save_dir_ = this->get_parameter("save_directory").as_string();
    int save_interval = this->get_parameter("save_interval_sec").as_int();

    fs::create_directories(save_dir_);

    map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/map", 10,
        std::bind(&MapSaver::map_callback, this, _1));

    save_timer_ = this->create_wall_timer(
        std::chrono::seconds(save_interval),
        std::bind(&MapSaver::timer_callback, this));

    RCLCPP_INFO(this->get_logger(), "Map Saver initialized");
    RCLCPP_INFO(this->get_logger(), "  Save directory: %s", save_dir_.c_str());
    RCLCPP_INFO(this->get_logger(), "  Auto-save interval: %d seconds", save_interval);
}

void MapSaver::map_callback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{

    latest_map_ = msg;

    if (!map_received_)
    {
        map_received_ = true;
        RCLCPP_INFO(this->get_logger(), "First map received! Auto-save started.");
    }
}

void MapSaver::timer_callback()
{
    if (!map_received_ || !latest_map_)
    {
        RCLCPP_WARN(this->get_logger(), "No map received yet. Skipping save.");
        return;
    }

    save_count_++;

    save_pgm(latest_map_, map_name_);
    save_yaml(latest_map_, map_name_);

    RCLCPP_INFO(this->get_logger(), "Map saved successfully!");
}

void MapSaver::save_pgm(
    const nav_msgs::msg::OccupancyGrid::SharedPtr msg,
    const std::string &filename)
{
    int width = msg->info.width;
    int height = msg->info.height;

    cv::Mat image(height, width, CV_8UC1); // 흑백 이미지 

    for (int i = 0; i < height; ++i)
    {
        for (int j = 0; j < width; ++j)
        {
            int8_t val = msg->data[i * width + j];

            if (val == -1)
                image.at<uint8_t>(i, j) = 205;
            else if (val == 0)
                image.at<uint8_t>(i, j) = 254;
            else
                image.at<uint8_t>(i, j) =
                    static_cast<uint8_t>(254 - (val / 100.0) * 254);
        }
    }

    cv::flip(image, image, 0);
    cv::imwrite(save_dir_ + "/" + filename + ".pgm", image);
}

void MapSaver::save_yaml(
    const nav_msgs::msg::OccupancyGrid::SharedPtr msg,
    const std::string &filename)
{
    YAML::Emitter out;
    out << YAML::BeginMap;
    out << YAML::Key << "image" << YAML::Value << filename + ".pgm";
    out << YAML::Key << "resolution" << YAML::Value << msg->info.resolution;
    out << YAML::Key << "origin" << YAML::Value << YAML::Flow
        << YAML::BeginSeq
        << msg->info.origin.position.x
        << msg->info.origin.position.y
        << msg->info.origin.position.z
        << YAML::EndSeq;
    out << YAML::Key << "occupied_thresh" << YAML::Value << 0.65;
    out << YAML::Key << "free_thresh" << YAML::Value << 0.196;
    out << YAML::Key << "negate" << YAML::Value << 0;
    out << YAML::EndMap;

    std::ofstream fout(save_dir_ + "/" + filename + ".yaml");
    fout << out.c_str();
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    rclcpp::spin(std::make_shared<MapSaver>());

    rclcpp::shutdown();
    return 0;
}