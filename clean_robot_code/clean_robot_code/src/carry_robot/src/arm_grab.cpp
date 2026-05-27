#include <ros/ros.h>
#include "tf2_geometry_msgs/tf2_geometry_msgs.h"
#include "tf2_ros/transform_listener.h"
#include "geometry_msgs/TransformStamped.h"
#include "geometry_msgs/PointStamped.h"
#include "upros_message/ArmPosition.h"
#include <apriltag_ros/AprilTagDetectionArray.h>
#include <geometry_msgs/Twist.h>
#include <std_srvs/Empty.h>

class AprilTagController
{
private:
    ros::NodeHandle nh_;
    ros::NodeHandle private_nh_;

    ros::Subscriber tag_sub_;
    ros::Publisher cmd_vel_pub_;
    ros::ServiceClient shoot_client;
    ros::ServiceClient arm_grab_client;
    ros::ServiceClient arm_pose_client;

    // PID控制参数
    const double Kp = 3;                    // 比例系数
    const double target_x_tolerance = 0.04; // X轴位置容忍误差

    const double z_target_distance = 0.10;
    const double target_z_tolerance = 0.02;
    
    int tag_id = 0;

public:
    AprilTagController() : private_nh_("~")
    {
        // 初始化订阅者和发布者
        tag_sub_ = nh_.subscribe("tag_detections", 1, &AprilTagController::tagCallback, this);

        cmd_vel_pub_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel", 10);
        arm_pose_client = nh_.serviceClient<upros_message::ArmPosition>("/control_center/arm_pos_service");
        arm_grab_client = nh_.serviceClient<std_srvs::Empty>("/control_center/grab_service");

        private_nh_.getParam("tag", tag_id);
        ROS_INFO(" The value of tag is %d .", tag_id);
    }

    void tagCallback(const apriltag_ros::AprilTagDetectionArray::ConstPtr &msg)
    {
        geometry_msgs::Twist cmd_vel;
        bool target_found = false;

        for (const auto &detection : msg->detections)
        {
            if (detection.id[0] == tag_id)
            {
                double current_x = detection.pose.pose.pose.position.x;

                double current_z = detection.pose.pose.pose.position.z;

                ROS_INFO("AprilTag ID: %d, X: %f, Z: %f", detection.id[0], current_x, current_z);

                if ((fabs(current_x) < target_x_tolerance) && (fabs(current_z - z_target_distance) < target_z_tolerance))
                {

                    tf2_ros::Buffer buffer;
                    tf2_ros::TransformListener listener(buffer);
                    geometry_msgs::TransformStamped tfs_1 = buffer.lookupTransform("arm_base_link", "tag_" + std::to_string(tag_id), ros::Time(0), ros::Duration(100));

                    int bias_x = 10;  //x方向的偏移，增加的机械臂往左多探的毫米数
                    int bias_y = 30; //y方向的偏移，增加的机械臂往前多探的毫米数
                    int bias_z = 45; //z方向的偏移，增加的机械臂往上多探的毫米数

                    // 单位转换，ros坐标系到逆运算坐标系
                    int x = int(tfs_1.transform.translation.y * 1000.0) + bias_x; 
                    int y = int(tfs_1.transform.translation.x  * 1000.0) + bias_y;
                    int z = int(tfs_1.transform.translation.z * 1000.0) + bias_z;

                    std::cout << "x: " << x << " y: " << y << " z: " << z << std::endl;

                    std_srvs::Empty empty_srv;
                    
                    // 逆运算移动抓取到上方
                    upros_message::ArmPosition srv;
                    srv.request.x = x;
                    srv.request.y = y;
                    srv.request.z = z + 50;
                    arm_pose_client.call(srv);
                    sleep(3.0);
                
                    //下探
                    srv.request.x = x;
                    srv.request.y = y;
                    srv.request.z = z;
                    arm_pose_client.call(srv);
                    sleep(3.0);

                    // 吸气
                    arm_grab_client.call(empty_srv);
                    sleep(2.0);

                    //抬起来
                    srv.request.x = x;
                    srv.request.y = y;
                    srv.request.z = z + 120;
                    arm_pose_client.call(srv);
                    sleep(5.0);
                    ros::shutdown(); // 终止ROS通信
                    return;          // 直接退出回调函数
                }

                else if (fabs(current_x) > target_x_tolerance)
                {
                    cmd_vel.angular.z = Kp * (-current_x);
                }
                else if (fabs(current_z - z_target_distance) > target_z_tolerance)
                {
                    cmd_vel.linear.x = Kp * 0.3 * (current_z - z_target_distance);
                }
                target_found = true;
                break;
            }
        }
        if (!target_found)
        {
            cmd_vel.linear.x;
            cmd_vel.angular.z = 0;
        }
        cmd_vel_pub_.publish(cmd_vel);
    }
};

int main(int argc, char **argv)
{
    ros::init(argc, argv, "apriltag_controller");
    AprilTagController controller;
    // 非阻塞式循环
    ros::Rate loop_rate(10); // 控制循环频率（10Hz）
    while (ros::ok())
    {
        ros::spinOnce(); // 处理回调队列
        loop_rate.sleep();
    }
    // 退出前的清理工作（可选）
    ROS_INFO("Node shutdown gracefully");
    return 0;
}