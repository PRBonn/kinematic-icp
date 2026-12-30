// Small test of TimeStampHandler::ProcessTimestamps(), compiled from the source file of the
// package.
//
// usage: check_timestamps [<bag> <PointCloud2 topic> <LaserScan topic>]
//
// The normalized time of every point is compared with (t - min) / (max - min), computed here from
// a copy of the values. First for made-up clouds, then for all clouds and scans of the bag.
// Exit code 0 if the times of all clouds of <PointCloud2 topic> are right, 1 if not.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <laser_geometry/laser_geometry.hpp>
#include <memory>
#include <rclcpp/serialization.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <string>
#include <vector>

#include "kinematic_icp_ros/utils/TimeStampHandler.hpp"

using sensor_msgs::msg::LaserScan;
using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;

namespace {
constexpr double kTolerance = 1e-3;  // of the scan duration

struct Result {
    double worst;                // largest difference from the right value
    double wrong;                // share of the points with a difference above kTolerance
    double first, middle, last;  // normalized time of the first, middle and last point
};

Result Compare(const PointCloud2::ConstSharedPtr &msg, const std::vector<double> &times) {
    kinematic_icp_ros::utils::TimeStampHandler handler;
    const auto normalized = std::get<2>(handler.ProcessTimestamps(msg));
    const double min = *std::min_element(times.cbegin(), times.cend());
    const double max = *std::max_element(times.cbegin(), times.cend());
    Result result{0.0, 0.0, normalized.front(), normalized[normalized.size() / 2],
                  normalized.back()};
    for (size_t i = 0; i < times.size(); ++i) {
        const double difference = std::abs(normalized[i] - (times[i] - min) / (max - min));
        result.worst = std::max(result.worst, difference);
        result.wrong += difference > kTolerance;
    }
    result.wrong /= static_cast<double>(times.size());
    return result;
}

template <typename T>
std::vector<double> ReadTimes(const PointCloud2 &msg, const std::string &field) {
    std::vector<double> times;
    sensor_msgs::PointCloud2ConstIterator<T> it(msg, field);
    for (size_t i = 0; i < msg.height * msg.width; ++i, ++it) times.push_back(*it);
    return times;
}

// Cloud that has only point times
template <typename T>
PointCloud2::SharedPtr MakeCloud(const std::vector<double> &times, const uint8_t datatype) {
    auto msg = std::make_shared<PointCloud2>();
    sensor_msgs::PointCloud2Modifier modifier(*msg);
    modifier.setPointCloud2Fields(1, "timestamp", 1, datatype);
    modifier.resize(times.size());
    sensor_msgs::PointCloud2Iterator<T> it(*msg, "timestamp");
    for (const double time : times) {
        *it = static_cast<T>(time);
        ++it;
    }
    return msg;
}

void Print(const char *name, const Result &result) {
    std::printf("%-58s %6.3f %6.3f %6.3f   %6.1f %%\n", name, result.first, result.middle,
                result.last, 100.0 * result.wrong);
}

void TestMadeUpClouds() {
    constexpr int kColumns = 1000, kRings = 16;
    constexpr double kDuration = 0.1, kEpoch = 1724403942.0;
    // Points column by column (order of the time), or ring by ring with a small delay per ring.
    // The delay is largest for the first ring, so the latest point is not in the last ring.
    std::vector<double> by_time, by_ring;
    for (int c = 0; c < kColumns; ++c) {
        for (int r = 0; r < kRings; ++r) by_time.push_back(kDuration * c / (kColumns - 1));
    }
    for (int r = 0; r < kRings; ++r) {
        for (int c = 0; c < kColumns; ++c) {
            by_ring.push_back(kDuration * c / kColumns + 1e-6 * (kRings - 1 - r));
        }
    }
    auto shift = [](std::vector<double> times, const double offset, const double scale) {
        for (auto &time : times) time = (time + offset) * scale;
        return times;
    };
    auto f64 = [](const char *name, const std::vector<double> &times) {
        Print(name, Compare(MakeCloud<double>(times, PointField::FLOAT64), times));
    };
    auto f32 = [](const char *name, const std::vector<double> &times) {
        const auto msg = MakeCloud<float>(times, PointField::FLOAT32);
        Print(name, Compare(msg, ReadTimes<float>(*msg, "timestamp")));
    };
    const auto absolute = shift(by_time, kEpoch, 1.0);
    f64("absolute, float64 seconds, in order of time", absolute);
    f64("absolute, float64 nanoseconds, in order of time", shift(by_time, kEpoch, 1e9));
    f64("absolute, float64 seconds, latest point first",
        std::vector<double>(absolute.rbegin(), absolute.rend()));
    f64("absolute, float64 seconds, ring by ring", shift(by_ring, kEpoch, 1.0));
    f32("from 0, float32 seconds, in order of time", by_time);
    f32("from 0, float32 seconds, ring by ring", by_ring);
    f32("from 0.005 s, float32 seconds, in order of time", shift(by_time, 0.005, 1.0));
    const auto nanoseconds = shift(by_time, 0.0, 1e9);
    const auto msg = MakeCloud<uint32_t>(nanoseconds, PointField::UINT32);
    Print("from 0, uint32 nanoseconds, in order of time",
          Compare(msg, ReadTimes<uint32_t>(*msg, "timestamp")));
}

template <typename Message>
void ForEach(const std::string &bag,
             const std::string &topic,
             const std::function<void(const Message &)> &function) {
    rosbag2_cpp::Reader reader;
    reader.open(bag);
    reader.set_filter({{topic}});
    const rclcpp::Serialization<Message> serializer;
    while (reader.has_next()) {
        const auto serialized = reader.read_next();
        if (serialized->topic_name != topic) continue;
        const rclcpp::SerializedMessage data(*serialized->serialized_data);
        Message message;
        serializer.deserialize_message(&data, &message);
        function(message);
    }
}

struct Summary {
    int clouds = 0, wrong = 0;
    double worst = 0.0;
    void Add(const Result &result) {
        ++clouds;
        wrong += !(result.worst <= kTolerance);
        worst = std::max(worst, result.worst);
    }
};
}  // namespace

int main(int argc, char **argv) {
    std::printf("%-58s %6s %6s %6s   %s\n", "normalized point times (right: from 0 to 1)", "first",
                "middle", "last", "wrong");
    TestMadeUpClouds();
    if (argc < 4) return 0;

    Summary lidar, laser;
    ForEach<PointCloud2>(argv[1], argv[2], [&](const PointCloud2 &message) {
        const auto msg = std::make_shared<PointCloud2>(message);
        const auto result = Compare(msg, ReadTimes<double>(message, "timestamp"));
        if (lidar.clouds == 0) Print("sample bag, first 3D cloud", result);
        lidar.Add(result);
    });
    laser_geometry::LaserProjection projector;
    ForEach<LaserScan>(argv[1], argv[3], [&](const LaserScan &scan) {
        // As in offline_node.cpp
        const auto msg = std::make_shared<PointCloud2>();
        projector.projectLaser(scan, *msg, -1.0, laser_geometry::channel_option::Timestamp);
        const auto result = Compare(msg, ReadTimes<float>(*msg, "stamps"));
        if (laser.clouds == 0) Print("sample bag, first 2D scan", result);
        laser.Add(result);
    });
    std::printf("3D: %d of %d clouds have wrong times, largest error %.3f of the scan\n",
                lidar.wrong, lidar.clouds, lidar.worst);
    std::printf("2D: %d of %d scans have wrong times, largest error %.3f of the scan\n",
                laser.wrong, laser.clouds, laser.worst);
    return lidar.clouds > 0 && lidar.wrong == 0 ? 0 : 1;
}
