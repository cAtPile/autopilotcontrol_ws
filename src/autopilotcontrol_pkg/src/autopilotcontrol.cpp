/*  
*
*   name:       autopilotcontrol.cpp
*   describe:   NONE
*   vision:     2.0
*   time:       2025-7-27-14:38
*   author:     apoc
*   member:     NONE
*   value:      NONE
*   function:   NONE
*   path:       NONE
*
*/

#include "autopilotcontrol_pkg/autopilotcontrol.h"

//构造函数
AutoPilotControl::AutoPilotControl() 
    : rate(20.0)
{
    //状态话题
    state_sub = nh.subscribe<mavros_msgs::State>
        ("mavros/state", 10, &AutoPilotControl::state_cb, this);
    //本地位置话题
    local_pos_sub = nh.subscribe<geometry_msgs::PoseStamped>
        ("mavros/local_position/pose", 10, &AutoPilotControl::local_pos_cb, this);
    //定点发布
    local_pos_pub = nh.advertise<geometry_msgs::PoseStamped>
        ("mavros/setpoint_position/local", 10);
    //速度发布
    local_vel_pub = nh.advertise<geometry_msgs::TwistStamped>
        ("mavros/setpoint_velocity/cmd_vel", 10);
    //yolo控制发布
    //yolo_action_pub =nh.advertise<>
    //    ("yolo_action", 10);
    //解锁发布
    arming_client = nh.serviceClient<mavros_msgs::CommandBool>
        ("mavros/cmd/arming");
    //模式发布
    set_mode_client = nh.serviceClient<mavros_msgs::SetMode>
        ("mavros/set_mode");
        
    // 初始化状态
    current_state.connected = false;
    current_state.armed = false;
    current_state.mode = "STABILIZED";  // 默认模式
    pose.header.frame_id = "map";

    // 初始化目标位置
    pose.pose.position.x = 0;
    pose.pose.position.y = 0;
    pose.pose.position.z = 0;
    pose.pose.orientation.x = 0.0;
    pose.pose.orientation.y = 0.0;
    pose.pose.orientation.z = 0.0;
    pose.pose.orientation.w = 1.0;

    //
    pose.header.frame_id = "map";
    last_request = ros::Time::now();
}

/*
*
*   状态回调函数
*   name:   state_cb
*   describe:   NONE
*   input:      msg
*   outpot:     NONE
*   describe:   NONE
*
*/
void AutoPilotControl::state_cb(const mavros_msgs::State::ConstPtr& msg) {
    current_state = *msg;
}

/*
*
*   位置回调函数
*   name:   local_pos_cb
*   describe:   NONE
*   input:      msg
*   outpot:     NONE
*   describe:   NONE
*
*/
void AutoPilotControl::local_pos_cb(const geometry_msgs::PoseStamped::ConstPtr& msg) {
    current_position = *msg;
}

/*
*
*   连接函数
*   name:       connect
*   describe:   NONE
*   input:      NONE
*   outpot:     conneted->1;disconnect->0
*   describe:   NONE
*
*/
bool AutoPilotControl::connect() {

    // 等待 FCU 连接
    ROS_INFO("Waiting for FCU connection...");
    ros::Time start_time = ros::Time::now();
    ros::Duration timeout_duration(10.0);  // 超时10秒

    // 循环等待直到 FCU 连接或者超时
    while (ros::ok() && !current_state.connected) {
        ros::spinOnce();
        rate.sleep();

        // 检查是否超时
        if ((ros::Time::now() - start_time) > timeout_duration) {
            ROS_ERROR("Failed to connect to FCU within timeout period!");
            return false;
        }
    }

    // 如果连接成功
    if (current_state.connected) {
        ROS_INFO("FCU connected!");
        local_pos_pub.publish(pose);
        return true;
    }

    // 额外的安全检查：如果出现异常没有连接成功
    ROS_ERROR("FCU connection failed unkunown reason unexpectedly!");
    return false;
}

/*
*
*   解锁函数
*   name:       arm
*   describe:   NONE
*   input:      arm_state
*   outpot:     armed->1;disarm->0
*   describe:   NONE
*
*/
bool AutoPilotControl::arm(bool arm_state) {
    
    // 容忍时间
    ros::Duration timeout_duration(5.0); 
    ros::Time start_time = ros::Time::now();

    // 检查是否连接到飞控
    if (!current_state.connected) {
        ROS_WARN("Not connected to FCU, cannot arm/disarm");
        return false;
    }

    // 检查是切换到offboard模式
    if (!setMode("OFFBOARD")) {
        ROS_WARN("Cannot arm/disarm, not in OFFBOARD mode");
        return false;
    }

    // 打印尝试解锁或锁定的状态
    std::string action = arm_state ? "arming" : "disarming";
    ROS_INFO_STREAM("Attempting to " << action);

    // 循环直到状态改变或超时
    while (ros::ok() && current_state.armed != arm_state) {
        
        // 创建解锁或锁定命令
        mavros_msgs::CommandBool arm_cmd;
        arm_cmd.request.value = arm_state;

        // 调用解锁或锁定服务
        if (arming_client.call(arm_cmd)) {
            if (arm_cmd.response.success) {
                ROS_INFO_STREAM("Vehicle " << action);
                last_request = ros::Time::now();
                return true;
            }
        }

        // 检查超时
        if ((ros::Time::now() - start_time)> timeout_duration) {
            ROS_WARN_STREAM("Timeout during " << action);
            return false;
        }

        // 发布当前位置
        local_pos_pub.publish(pose);

        // 处理回调函数
        ros::spinOnce();
        rate.sleep();
    }

    return true;
}

/*
*
*   模式设定
*   name:       setMode
*   describe:   NONE
*   input:      mode
*   outpot:     bemode->1;elsemode->0
*   describe:   NONE
*
*/
bool AutoPilotControl::setMode(const std::string& mode) {
            
    if (!current_state.connected) {
        ROS_WARN("Not connected to FCU, cannot set mode");
        return false;
    }
        
    ROS_INFO_STREAM("Attempting to set mode: " << mode);
    ros::Time start = ros::Time::now();

    while (ros::ok() && current_state.mode != mode) {
        mavros_msgs::SetMode mode_cmd;
        mode_cmd.request.custom_mode = mode;

        if (set_mode_client.call(mode_cmd) && mode_cmd.response.mode_sent) {
            ROS_INFO_STREAM(mode << " mode enabled");
            return true;
        }

        if (ros::Time::now() - start> ros::Duration(5.0)) {
            ROS_WARN_STREAM("Timeout setting " << mode << " mode");
            return false;
        }

        ros::spinOnce();
        rate.sleep();
    }

    return true;
}

/*
*
*   设置目标点
*   name:       setPosition
*   describe:   NONE
*   input:      setting_x,setting_y,setting_z
*   outpot:     NONE
*   describe:   NONE
*
*/
void AutoPilotControl::setPosition(float setting_x, float setting_y, float setting_z) {
    pose.pose.position.x = setting_x;
    pose.pose.position.y = setting_y;
    pose.pose.position.z = setting_z;

    //维持原姿态
    pose.pose.orientation = current_position.pose.orientation;
}

/*
*
*   到达检查
*   name:       hasReachedTarget
*   describe:   NONE
*   input:      check_x,check_y,check_z
*   outpot:     reached->1;not->0
*   describe:   NONE
*
*/
bool AutoPilotControl::hasReachedTarget(float check_x, float check_y, float check_z) {
    float check_tolence=0.07;
    float dx = std::abs(current_position.pose.position.x - check_x);
    float dy = std::abs(current_position.pose.position.y - check_y);
    float dz = std::abs(current_position.pose.position.z - check_z);
    float distance=std::sqrt(dx*dx + dy*dy + dz*dz);
    return  distance < check_tolence;
}

/*
*
*   飞到绝对坐标
*   name:       flyToPosition
*   describe:   NONE
*   input:      flyto_x,flyto_y,flyto_z
*   outpot:     reached->1;not->0
*   describe:   NONE
*
*/
bool AutoPilotControl::flyToPosition(float flyto_x, float flyto_y, float flyto_z) {
   /* ros::Time start = ros::Time::now();
    ros::Duration timeout(30.0);  // 超时限制

    // PID 参数（可调）
    float kp_xy = 0.7, ki_xy = 0.0, kd_xy = 0.22;
    float kp_z = 1.3, ki_z = 0.0, kd_z = 0.21;

    float integral_x = 0.0, integral_y = 0.0, integral_z = 0.0;
    float prev_error_x = 0.0, prev_error_y = 0.0, prev_error_z = 0.0;

    ros::Rate loop_rate(30);  // 控制频率
    float dt = 1.0 / 30.0;

    while (ros::ok()) {
        float current_x = current_position.pose.position.x;
        float current_y = current_position.pose.position.y;
        float current_z = current_position.pose.position.z;

        float error_x = flyto_x - current_x;
        float error_y = flyto_y - current_y;
        float error_z = flyto_z - current_z;

        // 是否到达目标位置
        if (hasReachedTarget(flyto_x, flyto_y, flyto_z)) {
            ROS_INFO("flyToPosition: Target reached.");
            return true;
        }

        // 超时退出
        if ((ros::Time::now() - start) > timeout) {
            ROS_WARN("flyToPosition timeout");
            return false;
        }

        // PID计算（XY）
        integral_x += error_x * dt;
        integral_y += error_y * dt;
        float derivative_x = (error_x - prev_error_x) / dt;
        float derivative_y = (error_y - prev_error_y) / dt;
        float output_x = kp_xy * error_x + ki_xy * integral_x + kd_xy * derivative_x;
        float output_y = kp_xy * error_y + ki_xy * integral_y + kd_xy * derivative_y;

        // PID计算（Z）
        integral_z += error_z * dt;
        float derivative_z = (error_z - prev_error_z) / dt;
        float output_z = kp_z * error_z + ki_z * integral_z + kd_z * derivative_z;

        // 构造目标位置（基于当前位置偏移）
        geometry_msgs::PoseStamped target_pose;
        target_pose.header.stamp = ros::Time::now();
        target_pose.header.frame_id = "map";
        target_pose.pose.position.x = current_x + output_x;
        target_pose.pose.position.y = current_y + output_y;
        target_pose.pose.position.z = current_z + output_z;

        // 保持当前姿态
        target_pose.pose.orientation = current_position.pose.orientation;

        local_pos_pub.publish(target_pose);

        // 保存前一次误差
        prev_error_x = error_x;
        prev_error_y = error_y;
        prev_error_z = error_z;

        ros::spinOnce();
        loop_rate.sleep();
    }

    return false;
    */
        
    // 设置目标位置
    setPosition(flyto_x, flyto_y, flyto_z);

    //超时处理
    ros::Time start_time = ros::Time::now();
    ros::Duration timeout(30.0);  // 超时时间30秒

    //检查是否到达目标位置
    while (ros::ok() && !hasReachedTarget(flyto_x, flyto_y, flyto_z)) {
            
        //超时退出
        if ((ros::Time::now() - start_time) > timeout) {
                
            ROS_WARN("Timeout flying to position");
            return false;
            
        }
        
        // 发布当前位置
        local_pos_pub.publish(pose);
            
        ros::spinOnce();
            
        rate.sleep();
        
    }
        
    return true;
    

}

/*
*
*   移动
*   name:      move
*   describe:   NONE
*   input:      flyto_x,flyto_y,flyto_z
*   outpot:     NONE
*   describe:   NONE
*
*/
void AutoPilotControl::move(float moveto_x, float moveto_y, float moveto_z) {
    float moveto_target_x = current_position.pose.position.x + moveto_x;
    float moveto_target_y = current_position.pose.position.y + moveto_y;
    float moveto_target_z = current_position.pose.position.z + moveto_z;
    flyToPosition(moveto_target_x, moveto_target_y, moveto_target_z);
}

/*
*
*   设定速度
*   name:       setVelocity
*   describe:   NONE
*   input:      setting_vx,setting_xy,setting_xz
*   outpot:     NONE
*   describe:   NONE
*
*/
void AutoPilotControl::setVelocity(float setting_vx, float setting_vy, float setting_vz) {
    geometry_msgs::TwistStamped vel_msg;
    vel_msg.header.stamp = ros::Time::now();
    vel_msg.header.frame_id = "map";
    vel_msg.twist.linear.x = setting_vx;
    vel_msg.twist.linear.y = setting_vy;
    vel_msg.twist.linear.z = setting_vz;
    local_vel_pub.publish(vel_msg);
}

/*
*
*   起飞
*   name:       takeoff
*   describe:   NONE
*   input:      altitude
*   outpot:     NONE
*   describe:   NONE
*
*/
void AutoPilotControl::takeoff(float altitude) {
    // 当前高度
    float current_altitude = current_position.pose.position.z;

    // 设置目标高度（相对）
    float target_altitude = current_altitude + altitude;

    // PID 控制器参数（可调）
    float kp_xy = 1.0, ki_xy = 0.0, kd_xy = 0.3;
    float kp_z = 1.3, ki_z = 0.0, kd_z = 0.21;

    // PID 状态变量
    float integral_x = 0.0, integral_y = 0.0, integral_z = 0.0;
    float prev_error_x = 0.0, prev_error_y = 0.0, prev_error_z = 0.0;

    ros::Rate loop_rate(20);
    ros::Time start = ros::Time::now();
    ros::Duration timeout(30.0);

    // 目标位置（起飞时保持初始 x/y 不动）
    float target_x = current_position.pose.position.x;
    float target_y = current_position.pose.position.y;

    ROS_INFO("PID takeoff start: target altitude = %.2f", target_altitude);

    while (ros::ok()) {
        ros::Time now = ros::Time::now();
        float dt = 1.0 / 20.0;

        float current_x = current_position.pose.position.x;
        float current_y = current_position.pose.position.y;
        float current_z = current_position.pose.position.z;

        // 误差计算
        float error_x = target_x - current_x;
        float error_y = target_y - current_y;
        float error_z = target_altitude - current_z;

        // 积分项累加
        integral_x += error_x * dt;
        integral_y += error_y * dt;
        integral_z += error_z * dt;

        // 微分项
        float derivative_x = (error_x - prev_error_x) / dt;
        float derivative_y = (error_y - prev_error_y) / dt;
        float derivative_z = (error_z - prev_error_z) / dt;

        // PID 输出（目标位置）
        float pid_output_x = kp_xy * error_x + ki_xy * integral_x + kd_xy * derivative_x;
        float pid_output_y = kp_xy * error_y + ki_xy * integral_y + kd_xy * derivative_y;
        float pid_output_z = kp_z  * error_z + ki_z  * integral_z + kd_z  * derivative_z;

        // 发布目标位置
        geometry_msgs::PoseStamped target_pose;
        target_pose.header.stamp = now;
        target_pose.header.frame_id = "map";
        target_pose.pose.position.x = current_x + pid_output_x;
        target_pose.pose.position.y = current_y + pid_output_y;
        target_pose.pose.position.z = current_z + pid_output_z;

        // 姿态不变
        target_pose.pose.orientation = current_position.pose.orientation;

        local_pos_pub.publish(target_pose);

        // 保存当前误差
        prev_error_x = error_x;
        prev_error_y = error_y;
        prev_error_z = error_z;

        // 是否到达目标高度
        if (fabs(error_z) < 0.05 && fabs(error_x) < 0.05 && fabs(error_y) < 0.05) {
            ROS_INFO("PID takeoff completed.");
            break;
        }

        // 超时退出
        if ((ros::Time::now() - start) > timeout) {
            ROS_WARN("PID takeoff timeout.");
            break;
        }

        ros::spinOnce();
        loop_rate.sleep();
    }
}


/*
*
*   悬停
*   name:       hover
*   describe:   NONE
*   input:      hover_time
*   outpot:     NONE
*   describe:   NONE
*
*/
void AutoPilotControl::hover(float hover_time) {
    ros::Time start = ros::Time::now();
    while (ros::ok() && (ros::Time::now() - start).toSec() < hover_time) {
        local_pos_pub.publish(current_position);
        ros::spinOnce();
        rate.sleep();
    }
}

void AutoPilotControl::rotation(double angle_deg, double angular_velocity) {
    /*
    // 获取当前位置和初始偏航角
    double roll, pitch, yaw;
    tf2::Quaternion q(
        current_position.pose.orientation.x,
        current_position.pose.orientation.y,
        current_position.pose.orientation.z,
        current_position.pose.orientation.w
    );
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);

    // 计算目标偏航角
    double delta_yaw = angle_deg * M_PI / 180.0;
    double target_yaw = yaw + delta_yaw;

    // 标准化到 [-pi, pi]
    if (target_yaw > M_PI) target_yaw -= 2 * M_PI;
    if (target_yaw < -M_PI) target_yaw += 2 * M_PI;

    ROS_INFO("Current yaw: %.2f rad (%.2f deg)", yaw, yaw * 180.0 / M_PI);
    ROS_INFO("Target  yaw: %.2f rad (%.2f deg)", target_yaw, target_yaw * 180.0 / M_PI);

    // 记录原始位置
    float fixed_x = current_position.pose.position.x;
    float fixed_y = current_position.pose.position.y;
    float fixed_z = current_position.pose.position.z;

    ros::Rate rate(30);  // 控制频率
    ros::Time start = ros::Time::now();
    ros::Duration timeout(20.0);

    while (ros::ok()) {
        // 当前姿态
        tf2::Quaternion q_cur(
            current_position.pose.orientation.x,
            current_position.pose.orientation.y,
            current_position.pose.orientation.z,
            current_position.pose.orientation.w
        );
        tf2::Matrix3x3(q_cur).getRPY(roll, pitch, yaw);

        // 误差
        double error = target_yaw - yaw;
        if (error > M_PI) error -= 2 * M_PI;
        if (error < -M_PI) error += 2 * M_PI;

        // 完成判定
        if (std::abs(error) < 0.01) {
            ROS_INFO("Rotation completed.");
            break;
        }

        // 超时
        if ((ros::Time::now() - start) > timeout) {
            ROS_WARN("Rotation timeout");
            break;
        }

        // 计算当前步的角度变化（根据角速度设定）
        double step_yaw = angular_velocity / rate.expectedCycleTime().toSec();
        if (fabs(step_yaw) > fabs(error)) step_yaw = fabs(error);  // 不超出目标

        // 方向
        double direction = (error > 0) ? 1.0 : -1.0;
        double new_yaw = yaw + direction * step_yaw;

        // 生成新的四元数
        tf2::Quaternion q_new;
        q_new.setRPY(0, 0, new_yaw);
        q_new.normalize();

        // 构造目标点：位置固定，姿态变化
        geometry_msgs::PoseStamped target_pose;
        target_pose.header.stamp = ros::Time::now();
        target_pose.header.frame_id = "map";
        target_pose.pose.position.x = fixed_x;
        target_pose.pose.position.y = fixed_y;
        target_pose.pose.position.z = fixed_z;
        target_pose.pose.orientation.x = q_new.x();
        target_pose.pose.orientation.y = q_new.y();
        target_pose.pose.orientation.z = q_new.z();
        target_pose.pose.orientation.w = q_new.w();

        // 发布目标点
        local_pos_pub.publish(target_pose);

        ros::spinOnce();
        rate.sleep();
    }

    ROS_INFO("Final yaw: %.2f rad (%.2f deg)", yaw, yaw * 180.0 / M_PI);
    */
    // 将角度转换为弧度
    float target_angle = angle_deg * M_PI / 180.0;
    float current_angle = 0.0;

    ROS_INFO("Starting rotation with target angle: %.2f degrees (%.2f radians)", angle_deg, target_angle);

    ros::Time start_time = ros::Time::now();

    while (ros::ok() && current_angle < target_angle) {
        // 计算当前的旋转角度
        current_angle = angular_velocity * (ros::Time::now() - start_time).toSec();

        // 将角度转换为四元数
        tf2::Quaternion quat;
        quat.setRPY(0, 0, current_angle);  // 绕Z轴旋转

        // 更新目标姿态
        pose.pose.position.x=current_position.pose.position.x;
        pose.pose.position.y=current_position.pose.position.y;
        pose.pose.position.z=current_position.pose.position.z;
        pose.pose.orientation.x = quat.x();
        pose.pose.orientation.y = quat.y();
        pose.pose.orientation.z = quat.z();
        pose.pose.orientation.w = quat.w();

        // 发布更新后的目标位置和姿态
        local_pos_pub.publish(pose);

        ros::spinOnce();
        rate.sleep();
    }

    // 确保目标角度准确达到
    if (current_angle >= target_angle) {
        ROS_INFO("Rotation completed.");
    } else {
        ROS_WARN("Rotation interrupted or incomplete.");
    }
}


/*
*
*   降落
*   name:       landing
*   describe:   NONE
*   input:      landing_x,landing_y
*   outpot:     NONE
*   describe:   NONE
*
*/
void AutoPilotControl::landing(float landing_x, float landing_y) {
    ROS_INFO("Initiating landing...");

    // 获取目标高度（home 的 Z 值，地面高度）
    float target_z = home_position.pose.position.z;

    // 创建目标 pose，使用定点位置控制
    geometry_msgs::PoseStamped target_pose;
    target_pose.header.frame_id = "map";
    target_pose.pose.position.x = landing_x;
    target_pose.pose.position.y = landing_y;
    target_pose.pose.orientation = current_position.pose.orientation;

    ros::Time start = ros::Time::now();
    ros::Duration timeout(60.0);  // 最长等待时间

    ros::Rate loop_rate(30);
    
    while (ros::ok()) {
        float current_z = current_position.pose.position.z;
        float error_z = current_z - target_z;

        // 超时强制退出
        if ((ros::Time::now() - start) > timeout) {
            ROS_WARN("Landing timeout! Forcing disarm.");
            arm(false);
            return;
        }

        // 若高度低于安全阈值，切换为自动降落模式
        if (error_z <= 0.05) {
            ROS_INFO("Switching to AUTO.LAND mode for final descent...");
            setMode("AUTO.LAND");
            return;
        }

        // 目标位置设为略高于地面（每次慢慢向地面靠近）
        target_pose.header.stamp = ros::Time::now();
        target_pose.pose.position.z = current_z - 0.1;  // 每次下降 10cm

        // 发布位置控制目标
        local_pos_pub.publish(target_pose);

        ros::spinOnce();
        loop_rate.sleep();
    }
}


/*
*
*   等待锁定
*   name:       waitForLanding
*   describe:   NONE
*   input:      NONE
*   outpot:     NONE
*   describe:   NONE
*
*/
void AutoPilotControl::waitForLanding() {
    // 等待飞机降落
    ros::Time start = ros::Time::now();
    while (ros::ok()) {
        // 检查是否到达目标高度，并且武装状态为解除
        if (current_position.pose.position.z < 0.05 || !current_state.armed) break;

        // 超时处理：超过10秒未完成降落，强制解除武装
        if ((ros::Time::now() - start).toSec() > 10.0) {
            ROS_WARN("Force disarm due to landing timeout.");
            arm(false);
            break;
        }

        ros::spinOnce();
        rate.sleep();
    }
    ROS_INFO("Landing process completed.");
}

/*
*
*   记录home位置
*   name:       recordingHomePoints
*   describe:   NONE
*   input:      NONE
*   outpot:     NONE
*   describe:   NONE
*
*/
bool AutoPilotControl::recordingHomePoints() {
    home_position = current_position;
    ROS_INFO_STREAM("Home set to: x=" << home_position.pose.position.x
                                      << ", y=" << home_position.pose.position.y
                                      << ", z=" << home_position.pose.position.z);
    return true;
}

/*
*
*   相对飞行
*   name:       targetPositionRelativeHome  
*   describe:   NONE
*   input:      NONE
*   outpot:     NONE
*   describe:   NONE
*
*/
void AutoPilotControl::targetPositionRelativeHome(float relative_home_x, float relative_home_y, float relative_home_z) {
    if (home_position.header.stamp == ros::Time(0)) {
        ROS_WARN("Home position not set.");
        return;
    }
    float tem_x = home_position.pose.position.x + relative_home_x;
    float tem_y = home_position.pose.position.y + relative_home_y;
    float tem_z = home_position.pose.position.z + relative_home_z;
    flyToPosition(tem_x, tem_y, tem_z);
}