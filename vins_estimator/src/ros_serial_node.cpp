#include <iostream>

#include <ros/ros.h>
#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/Image.h>
#include <cv_bridge/cv_bridge.h>

#include "estimator/estimator.h"
#include "estimator/parameters.h"
#include "utility/visualization.h"

Estimator estimator;

cv::Mat getImageFromMsg(const sensor_msgs::ImageConstPtr &img_msg)
{
    cv_bridge::CvImageConstPtr ptr;
    if (img_msg->encoding == "8UC1")
    {
        sensor_msgs::Image img;
        img.header = img_msg->header;
        img.height = img_msg->height;
        img.width = img_msg->width;
        img.is_bigendian = img_msg->is_bigendian;
        img.step = img_msg->step;
        img.data = img_msg->data;
        img.encoding = "mono8";
        ptr = cv_bridge::toCvCopy(img, sensor_msgs::image_encodings::MONO8);
    }
    else
        ptr = cv_bridge::toCvCopy(img_msg, sensor_msgs::image_encodings::MONO8);

    return ptr->image.clone();
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "vins_estimator");
    ros::NodeHandle n("~");
    ros::console::set_logger_level(ROSCONSOLE_DEFAULT_NAME, ros::console::levels::Info);

    if (argc != 3) {
        std::cout << "Usage: rosrun vins vins_serial_node <config file> <bag_file>" << std::endl;
        return -1;
    }

    std::string config_file = argv[1];
    std::cout << "Config file: " << config_file << std::endl;

    readParameters(config_file);

    // Allow the output path to optionally be overridden by ROS
    std::string output_path_override;
    if (n.getParam("output_path", output_path_override))
    {
        OUTPUT_FOLDER = output_path_override;
        VINS_RESULT_PATH = OUTPUT_FOLDER + "/vio.csv";
        EX_CALIB_RESULT_PATH = OUTPUT_FOLDER + "/extrinsic_parameter.csv";
        std::cout << "Output path overridden by ROS param: " << OUTPUT_FOLDER << std::endl;
        std::ofstream fout(VINS_RESULT_PATH, std::ios::out);
        fout.close();
    }

    MULTIPLE_THREAD = 0;
    estimator.setParameter();
    registerPub(n);

    std::string bag_file = argv[2];
    std::cout << "Bag file: " << bag_file << std::endl;

    rosbag::Bag bag;
    bag.open(bag_file, rosbag::bagmode::Read);

    rosbag::View view_full;
    view_full.addQuery(bag);

    rosbag::View view;
    view.addQuery(bag, view_full.getBeginTime(), view_full.getEndTime());

    if (view.size() == 0) {
        std::cout << "No messages found in bag file." << std::endl;
        return -1;
    }

    // For stereo sync: hold one pending frame per camera until a pair is matched
    sensor_msgs::ImageConstPtr temp_img0, temp_img1;
    int message_idx = 0;
    for (const rosbag::MessageInstance &m : view)
    {
        if (!ros::ok())
            break;

        // Pass the IMU message to the estimator
        if (m.getTopic() == IMU_TOPIC)
        {
            sensor_msgs::ImuConstPtr imu_msg = m.instantiate<sensor_msgs::Imu>();
            Vector3d acc(imu_msg->linear_acceleration.x,
                         imu_msg->linear_acceleration.y,
                         imu_msg->linear_acceleration.z);
            Vector3d gyr(imu_msg->angular_velocity.x,
                         imu_msg->angular_velocity.y,
                         imu_msg->angular_velocity.z);
            estimator.inputIMU(imu_msg->header.stamp.toSec(), acc, gyr);
        }

        // Get our images and pass them to the estimator 
        else if (m.getTopic() == IMAGE0_TOPIC)
        {
            temp_img0 = m.instantiate<sensor_msgs::Image>();
        }
        else if (NUM_OF_CAM == 2 && m.getTopic() == IMAGE1_TOPIC)
        {
            temp_img1 = m.instantiate<sensor_msgs::Image>();
        }

        if (STEREO && temp_img0 && temp_img1)
        {
            double t0 = temp_img0->header.stamp.toSec();
            double t1 = temp_img1->header.stamp.toSec();
            if (t0 < t1 - 0.003)
            {
                std::cout << "Throwing img0" << std::endl;
                temp_img0.reset();
            }
            else if (t0 > t1 + 0.003)
            {
                std::cout << "Throwing img1" << std::endl;
                temp_img1.reset();
            }
            else
            {
                estimator.inputImage(t0, getImageFromMsg(temp_img0), getImageFromMsg(temp_img1));
                temp_img0.reset();
                temp_img1.reset();
            }
        }
        else if (!STEREO && temp_img0)
        {
            estimator.inputImage(temp_img0->header.stamp.toSec(), getImageFromMsg(temp_img0));
            temp_img0.reset();
        }

        message_idx++;

        std::cout << "Processed message " << message_idx << " / " << view.size() << "\r" << std::flush;
    }

    std::cout << "Finished processing bag file." << std::endl;

    bag.close();
    return 0;
}
