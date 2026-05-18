#include "../include/client_follower/client_mapping.hpp"

#include <opencv2/opencv.hpp>
#include <yaml-cpp/yaml.h>

#include <filesystem>
#include <fstream>
#include <functional>
#include <chrono>

using std::placeholders::_1;
namespace fs = std::filesystem;

MapLoader::MapLoader()
    : Node("map_loader")
{
    rclcpp::QoS qos(rclcpp::KeepLast(1));
    qos.transient_local();
    qos.reliable();

    this->declare_parameter<std::string>("map_file", "./maps/my_environment.yaml");
    map_file_ = this->get_parameter("map_file").as_string();

    map_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("/map", qos);
    publish_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(500),
        std::bind(&MapLoader::publish_map, this));

    load_map();
    map_msg_.header.stamp = rclcpp::Time(0);
    map_msg_.info.map_load_time = this->get_clock()->now();

    map_pub_->publish(map_msg_);
}

void MapLoader::load_map()
{
    YAML::Node config = YAML::LoadFile(map_file_);

    fs::path yaml_path(map_file_);
    fs::path pgm_path = yaml_path.parent_path() / config["image"].as<std::string>();

    cv::Mat image = cv::imread(pgm_path.string(), cv::IMREAD_GRAYSCALE);

    if (image.empty())
    {
        RCLCPP_ERROR(this->get_logger(),
                     "Failed to load PGM file: %s", pgm_path.c_str());
        return;
    }

    // 먑 상하 반전
    cv::flip(image, image, 0);

    int width = image.cols;
    int height = image.rows;

    map_msg_.header.frame_id = "map";
    map_msg_.info.resolution = config["resolution"].as<double>();
    map_msg_.info.width = width;
    map_msg_.info.height = height;

    map_msg_.info.map_load_time = this->get_clock()->now();

    map_msg_.info.origin.position.x = config["origin"][0].as<double>();
    map_msg_.info.origin.position.y = config["origin"][1].as<double>();
    map_msg_.info.origin.position.z = config["origin"][2].as<double>();
    map_msg_.info.origin.orientation.w = 1.0;

    map_msg_.data.resize(width * height);

    for (int i = 0; i < height; ++i)
    {
        for (int j = 0; j < width; ++j)
        {
            uint8_t pixel = image.at<uint8_t>(i, j);
            int idx = i * width + j;

            if (pixel == 205)
                map_msg_.data[idx] = -1; // 언노운 공간, pixel = 0이면 벽, 장애물
            else if (pixel >= 250)
                map_msg_.data[idx] = 0; // 자유공간
            else
                map_msg_.data[idx] =
                    static_cast<int>((254 - pixel) / 254.0 * 100); // 장애물 확률 계산
        }
    }
}

void MapLoader::publish_map()
{
    map_msg_.header.stamp = rclcpp::Time(0);
    map_msg_.info.map_load_time = this->get_clock()->now();

    map_pub_->publish(map_msg_);
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    rclcpp::spin(std::make_shared<MapLoader>());

    rclcpp::shutdown();
    return 0;
}