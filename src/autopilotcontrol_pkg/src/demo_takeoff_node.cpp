/*  
*   name:       demo_takeoff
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

#include <ros/ros.h>
#include "autopilotcontrol_pkg/autopilotcontrol.h"

int main(int argc, char **argv) {
  ros::init(argc, argv, "offb_node");

  AutoPilotControl controller;

  // 记录home位置
  controller.recordingHomePoints();

  if(controller.connect() && controller.arm(true) && controller.setMode("OFFBOARD")) {
    ROS_INFO("Connected, armed and mode switched successfully, ready to execute mission.");

    //1. 飞行到第一个目标位置
    controller.takeoff(1);
    controller.hover(2.0);
    controller.rotation(90,0.5);
    controller.move(0.5,0,0);
    controller.hover(2.0);
 
    controller.hover(2.0);
    //3. 降落
    controller.landing(controller.current_position.pose.position.x, 
                     controller.current_position.pose.position.y);
    controller.waitForLanding();

    ROS_INFO("Mission completed successfully!");

    }

    return 0;
}