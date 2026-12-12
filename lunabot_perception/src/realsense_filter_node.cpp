#include "realsense2_camera_msgs/msg/metadata.hpp"
#include <functional>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <realsense2_camera_msgs/msg/metadata.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <message_filters/subscriber.hpp>
#include <message_filters/time_synchronizer.hpp>
#include <nlohmann/json.hpp>

using RealsenseMetadata = realsense2_camera_msgs::msg::Metadata;
using Image = sensor_msgs::msg::Image;
using CameraInfo = sensor_msgs::msg::CameraInfo;
using json = nlohmann::json;

class RealsenseFilter : public rclcpp::Node {
    message_filters::Subscriber<RealsenseMetadata> depth_metadata;
    message_filters::Subscriber<Image> depth_frame;
    std::shared_ptr<message_filters::TimeSynchronizer<RealsenseMetadata, Image>> depth_sync;

    message_filters::Subscriber<RealsenseMetadata> infra_metadata;
    message_filters::Subscriber<Image> infra_frame;
    std::shared_ptr<message_filters::TimeSynchronizer<RealsenseMetadata, Image>> infra_sync;

    rclcpp::Publisher<Image>::SharedPtr depth_frame_pub;
    rclcpp::Publisher<Image>::SharedPtr infra_frame_pub;

    rclcpp::Subscription<CameraInfo>::SharedPtr cam_info_sub;
    rclcpp::Publisher<CameraInfo>::SharedPtr cam_info_pub;
    bool toggle = false;

public:
    RealsenseFilter() : rclcpp::Node("realsense_filter") {
        depth_metadata.subscribe(this, "depth/metadata");
        depth_frame.subscribe(this, "depth/image_rect_raw");
        depth_sync = std::make_shared<message_filters::TimeSynchronizer<RealsenseMetadata, Image>>(depth_metadata, depth_frame, 10);
        depth_sync->registerCallback(std::bind(&RealsenseFilter::depth_cb, this, std::placeholders::_1, std::placeholders::_2));

        infra_metadata.subscribe(this, "infra1/metadata");
        infra_frame.subscribe(this, "infra1/image_rect_raw");
        infra_sync = std::make_shared<message_filters::TimeSynchronizer<RealsenseMetadata, Image>>(infra_metadata, infra_frame, 10);
        infra_sync->registerCallback(std::bind(&RealsenseFilter::infra_cb, this, std::placeholders::_1, std::placeholders::_2));

        depth_frame_pub = create_publisher<Image>("depth/image_rect_raw_filtered", 10);
        infra_frame_pub = create_publisher<Image>("infra1/image_rect_raw_filtered", 10);

        cam_info_pub = create_publisher<CameraInfo>("camera_info", 10);
        cam_info_sub = create_subscription<CameraInfo>("depth/camera_info", 10, [this] (CameraInfo info) {
            if (toggle) {
                cam_info_pub->publish(info);
            }
            toggle = !toggle;
        });
    }

private:
    void depth_cb(const RealsenseMetadata::ConstSharedPtr &meta, const Image::ConstSharedPtr &image) {
        json data = json::parse(meta->json_data);
        int emitter_mode = data.value("frame_emitter_mode", 0);
        if (emitter_mode == 1) {
            depth_frame_pub->publish(*image);
        }
    }

    void infra_cb(const RealsenseMetadata::ConstSharedPtr &meta, const Image::ConstSharedPtr &image) {
        json data = json::parse(meta->json_data);
        int emitter_mode = data.value("frame_emitter_mode", 0);
        if (emitter_mode == 0) {
            infra_frame_pub->publish(*image);
        }
    }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RealsenseFilter>());
  rclcpp::shutdown();
  return 0;
}
