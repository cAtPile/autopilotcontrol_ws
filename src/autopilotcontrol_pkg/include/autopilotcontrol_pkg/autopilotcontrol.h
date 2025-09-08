/*  
*
*   name:       autopilotcontrol.h
*   describe:   NONE
*   vision:     2.0
*   time:       2025-7-27-14:22
*   author:     apoc
*   member:     NONE
*   value:      NONE
*   function:   NONE
*   path:       NONE
*
*/

#ifndef AUTO_PILOT_CONTROL_H
#define AUTO_PILOT_CONTROL_H

#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TwistStamped.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <vector>
#include <cmath>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
//#include "autopilotcontrol_pkg/YOLO_ACTION.h"

class AutoPilotControl {
private:
    ros::NodeHandle nh;

    // Subscribers and Publishers

    ros::Publisher local_pos_pub;
    ros::Publisher local_vel_pub;
    ros::Publisher yolo_action_pub;
    ros::ServiceClient arming_client;
    ros::ServiceClient set_mode_client;
    ros::Subscriber local_pos_sub;
    ros::Subscriber state_sub;


    // Control State
    mavros_msgs::State current_state;
    geometry_msgs::PoseStamped pose;

    ros::Time last_request;
    ros::Rate rate;

    // status callback
    void state_cb(const mavros_msgs::State::ConstPtr& msg);
    void local_pos_cb(const geometry_msgs::PoseStamped::ConstPtr& msg);

public:
    
    geometry_msgs::PoseStamped home_position;
    geometry_msgs::PoseStamped current_position;
    
    // 构造函数
    AutoPilotControl();

    // 与飞控通信
    bool connect();
    bool arm(bool arm_state = true);
    bool setMode(const std::string& mode);

    // 位置控制接口
    void setPosition(float x, float y, float z);
    bool flyToPosition(float setting_x, float setting_y, float setting_z);
    bool hasReachedTarget(float x, float y, float z);
    void move(float dx, float dy, float dz);

    // 速度控制接口
    void setVelocity(float vx, float vy, float vz);

    // 高级功能
    void takeoff(float altitude);
    void hover(float hover_time);
    void rotation(double angle, double angular_velocity = 0.1);
    void landing(float landing_x, float landing_y);
    void waitForLanding();

    // Home相关
    bool recordingHomePoints();
    void targetPositionRelativeHome(float dx, float dy, float dz);

    //识别
    //bool yoloAction(int ctrlKey);
    //void yoloLocate(const std::string& target ,float pin_x,flaoat pin_y);
};

#endif
