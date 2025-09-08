/*  
*
*   name:       yoloidentify.cpp
*   describe:   NONE
*   vision:     1.0
*   time:       2025-7-29-14:29
*   author:     apoc
*   member:     NONE
*   value:      NONE
*   function:   NONE
*   path:       NONE
*
*/

/*

#include "autopilotcontrol_pkg/autopilotcontrol.h"

AutoPilotControl::bool yoloAction(int ctrlKey){
    

}

AutoPilotControl::void yoloLocate(const std::string& target ,float pin_x,flaoat pin_y){
    // 检查目标是否匹配（可扩展）
    // 这里只是形式上使用target，如果你有多个物体，可以按目标名筛选

    // 计算误差（以图像坐标为基础）
    float error_x = det_x - pin_x; // +右，-左
    float error_y = det_y - pin_y; // +下，-上

    // 归一化误差
    float norm_error_x = error_x / 320.0f;
    float norm_error_y = error_y / 320.0f;

    // PID比例系数
    float Kp = 0.5;

    // 控制指令
    float vx = -Kp * norm_error_y; // 像素下方 => 前进
    float vy = -Kp * norm_error_x; // 像素右侧 => 左移

    // 发布速度控制指令
    geometry_msgs::Twist vel_msg;
    vel_msg.linear.x = vx;
    vel_msg.linear.y = vy;
    vel_msg.linear.z = 0.0;
    vel_msg.angular.z = 0.0;

    velocity_pub.publish(vel_msg);

}
*/