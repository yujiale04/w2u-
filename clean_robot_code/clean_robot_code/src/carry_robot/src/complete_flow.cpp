#include <ros/ros.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <actionlib/client/simple_action_client.h>
#include <iostream>

#include <apriltag_ros/AprilTagDetectionArray.h>
#include <geometry_msgs/Quaternion.h>
#include <tf2/LinearMath/Quaternion.h>
#include <nav_msgs/Path.h>
#include <geometry_msgs/Twist.h>

using namespace std;

typedef actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction> MoveBaseClient;

bool block_1 = false;
bool block_2 = false;
int tag = 0;

void sleep(double second)
{
    ros::Duration(second).sleep();
}

/*
 * @brief AprilTag识别回调函数
 */
void tagDetectionsCallback(const apriltag_ros::AprilTagDetectionArray::ConstPtr &msg){
    for (const auto &detection : msg->detections)
    {
        if (detection.id.size() == 1 && detection.id[0] == 1)
        {           
            tag = 1;
        }
        else if (detection.id.size() == 1 && detection.id[0] == 2)
        {
            tag = 2;
        }
    }
}

/*
 * @brief 移动到指定位置
 * @x x坐标,原点正前方为正
 * @y y坐标，原点左侧为正
 */
bool move_goal(MoveBaseClient &ac, double x, double y){
    tf2::Quaternion quaternion;
    move_base_msgs::MoveBaseGoal goal;
    quaternion.setRPY(0, 0, 0);
    goal.target_pose.pose.position.x = x;
    goal.target_pose.pose.position.y = y;
    goal.target_pose.pose.orientation.z = quaternion.z();
    goal.target_pose.pose.orientation.w = quaternion.w();
    goal.target_pose.header.frame_id = "map";
    goal.target_pose.header.stamp = ros::Time::now();
    
    ac.sendGoal(goal);
    ROS_INFO("MoveBase Send Goal !!!");
    ac.waitForResult();
    if (ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED)
    {
        ROS_INFO("The MoveBase Goal Reached Successfully!!!");
        return true;
    }
    else
    {
        ROS_WARN("The MoveBase Goal Planning Failed for some reason");
        return false;
    }
}

/*
 * @brief 线性移动函数
 * @linear_x x方向速度，向前为正
 * @linear_y y方向速度，向左为正
 * @count 移动次数。10Hz频率下，count=10表示移动1秒,距离约为10cm
 */
void move_linear(ros::Publisher &pub, double linear_x, double linear_y, int count){
    geometry_msgs::Twist vel_msg;
    vel_msg.linear.x = linear_x;
    vel_msg.linear.y = linear_y;
    ros::Rate loop_rate(10);
    
    while (ros::ok() && count > 0)
    {
        pub.publish(vel_msg);
        ros::spinOnce();
        loop_rate.sleep();
        count--;
    }
    // 停下
    vel_msg.linear.x = 0.0;
    vel_msg.linear.y = 0.0;
    pub.publish(vel_msg);
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "send_goals_node");
    ros::NodeHandle nh;

    ros::Publisher pub = nh.advertise<geometry_msgs::Twist>("/cmd_vel", 10);
    ros::Subscriber tag_sub = nh.subscribe("/tag_detections", 10, tagDetectionsCallback);

    MoveBaseClient ac("move_base", true);
    ac.waitForServer();

    double grab_desk_x = 0.00,      //抓取点x坐标
           grab_desk_y = 0.00,      //抓取点y坐标
           tag_1_put_x = 0.00,      //物块1放置点x坐标
           tag_1_put_y = 0.00,      //物块1放置点y坐标
           tag_2_put_x = 0.00,      //物块2放置点x坐标
           tag_2_put_y = 0.00;      //物块2放置点y坐标

    // 读取参数
    nh.getParam("/w4a_complete_flow_node/grab_desk_x", grab_desk_x);
    nh.getParam("/w4a_complete_flow_node/grab_desk_y", grab_desk_y);
    nh.getParam("/w4a_complete_flow_node/tag_1_put_x", tag_1_put_x);
    nh.getParam("/w4a_complete_flow_node/tag_1_put_y", tag_1_put_y);
    nh.getParam("/w4a_complete_flow_node/tag_2_put_x", tag_2_put_x);
    nh.getParam("/w4a_complete_flow_node/tag_2_put_y", tag_2_put_y);

    while(!(block_1 && block_2))
    {
        tag = 0;   

        // 导航至抓取点
        if (move_goal(ac, grab_desk_x, grab_desk_y))
        {
            //等待tag识别
            ros::Rate rate(10);
            while (ros::ok() && tag == 0)
            {
                ros::spinOnce();
                rate.sleep();
            }
            
            if(tag == 1)
            {                
                system("roslaunch carry_robot arm_grab_1.launch");     // 抓取一号物块               
                move_linear(pub, -0.1, 0.0, 30);                       // 先后退一小段,大约30cm，防止规划时发生碰撞

                // 导航至放置点
                if (move_goal(ac, tag_1_put_x, tag_1_put_y))
                {                    
                    move_linear(pub, 0.0, 0.1, 10);                    // 先左移一小段,大约10cm                   
                    system("roslaunch carry_robot arm_put.launch");    // 放置物块
                }               
                move_linear(pub, 0.0, -0.1, 30);                       // 先右移一小段,大约30cm，防止再规划碰撞

                block_1 = true;
            } 

            else if(tag == 2)
            {               
                system("roslaunch carry_robot arm_grab_2.launch");     // 抓取二号物块                
                move_linear(pub, -0.1, 0.0, 30);                       // 先后退一小段,大约30cm，防止规划时发生碰撞

                // 导航至放置点
                if (move_goal(ac, tag_2_put_x, tag_2_put_y))
                {                                       
                    move_linear(pub, 0.0, 0.1, 10);                   // 先左移一小段,大约10cm                    
                    system("roslaunch carry_robot arm_put.launch");   // 放置物块
                }
                
                move_linear(pub, 0.0, -0.1, 30);                       // 先右移一小段,大约30cm，防止再规划碰撞

                block_2 = true;
            }

            else
            {               
                ROS_WARN("Tag not detected!!!");                       // 未识别到物块
            }
        }                      
    }    
  
    // 发送返回导航点
    if (move_goal(ac, 0.0, 0.0))
    {
        ROS_INFO("Back!!!");
    }
   
    return 0;
}
