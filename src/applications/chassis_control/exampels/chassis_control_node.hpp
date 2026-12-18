/**
 *************************(C) COPYRIGHT 2025 DragonBot*************************
 * @file       chassis_control_node.hpp
 * @brief      底盘控制节点 接收底盘控制指令并发布底盘控制信息
 * @version    V1.0
 * @note
 * @author     Shidong Wu
 * @history
 * Version        Date           Author          Modification
 * V1.0           2025.2.17      Shidong Wu      创建仓库

 @verbatim
 ==============================================================================

 ==============================================================================
 @endverbatim
 *************************(C) COPYRIGHT 2025 DragonBot*************************
 */
#ifndef CHASSIS_CONTROL_NODE_HPP
#define CHASSIS_CONTROL_NODE_HPP
#include <iostream>
#include <rclcpp/rclcpp.hpp>

#include "geometry_msgs/msg/twist.hpp"
#include "pid.hpp"
#include "user_lib.hpp"
#include "radio_control_node.hpp"
#include "robot_interfaces/msg/radio_control_info.hpp"
#include "robot_interfaces/msg/redu_bldc_motor_info.hpp"
#include "robot_interfaces/msg/redu_bldc_motor_command.hpp"
#include "yesense_interface/msg/attitude_min_vru.hpp"
#include "yesense_interface/msg/euler_only.hpp"
// 底盘任务控制间隔 1ms
#define CHASSIS_CONTROL_TIME_MS 1

/*-------底盘类型及其机械结构参数，需要根据机器人实际情况修改----------------*/
// 底盘电机到底盘中心的距离，单位m
#define MOTOR_DISTANCE_TO_CENTER 0.28f
//底盘电机转速到底盘速度的转换系数0.1525*pi*187/3591/60
#define CHASSIS_MOTOR_RPM_TO_VECTOR_SEN 0.0004158097489034f
#define CHASSIS_IMU_ANGLE_TO_RAD 0.017453292519943f  //pi/180
/*-------------------------运动性能与速度设置----------------------------*/
// 小陀螺XY轴补偿值
// #define CHASSIS_WZ_SET_SCALE 0.1f
#define CHASSIS_WZ_SET_SCALE_X 0.0f
#define CHASSIS_WZ_SET_SCALE_Y 0.0f
// 底盘最大前进速度(m/s)
// #define CHASSIS_MOVE_SPEED 2.5f
#define CHASSIS_MOVE_SPEED 0.5f
#define CHASSIS_MOVE_SPEED_HIGH 2.5f
#define CHASSIS_MOVE_SPEED_LOW 1.0f
// 底盘最大前进加速度(m/s^2)
#define CHASSIS_MOVE_ACCEL (CHASSIS_MOVE_SPEED / 20.0f)
#define CHASSIS_MOVE_ACCEL_HIGH (CHASSIS_MOVE_SPEED_HIGH / 20.0f)
#define CHASSIS_MOVE_ACCEL_LOW (CHASSIS_MOVE_SPEED_LOW / 20.0f)
// 底盘3508电机最大发送电流值
#define M3508_MAX_CURRENT 16000.0f
// 底盘3519电机最大发送电流值
#define S3519_MAX_CURRENT 16000.0f

#define WARNING_POWER 40.0f
#define WARNING_POWER_BUFF 40.0f

#define NO_JUDGE_TOTAL_CURRENT_LIMIT 64000.0f  // 16000 * 4,
#define BUFFER_TOTAL_CURRENT_LIMIT 16000.0f
#define POWER_TOTAL_CURRENT_LIMIT 20000.0f

// 3508底盘电机速度环PID
#define M3508_SPEED_PID_KP 15000.0f
#define M3508_SPEED_PID_KI 10.0f
#define M3508_SPEED_PID_MAX_OUT M3508_MAX_CURRENT
#define M3508_SPEED_PID_MAX_IOUT 2000.0f
#define M3508_SPEED_PID_D_LPF_RC 0.08f
// S3519底盘电机速度环PID
#define S3519_SPEED_PID_KP 15000.0f
#define S3519_SPEED_PID_KI 10.0f
#define S3519_SPEED_PID_MAX_OUT S3519_MAX_CURRENT
#define S3519_SPEED_PID_MAX_IOUT 2000.0f
#define S3519_SPEED_PID_D_LPF_RC 0.08f
// 底盘旋转跟随PID
#define CHASSIS_FOLLOW_GIMBAL_PID_KP 10.0f  // 40过大
#define CHASSIS_FOLLOW_GIMBAL_PID_KD 0.2f
#define CHASSIS_FOLLOW_GIMBAL_PID_MAX_OUT 9.0f
#define CHASSIS_FOLLOW_GIMBAL_PID_D_LPF_RC 0.08f

#define MAX_WHEEL_SPEED 6.0f  // 最大轮速

typedef enum {
  CHASSIS_INIT = 0,
  CHASSSIS_ZERO_FORCE,
  CHASSIS_INDENPENDENT,
  CHASSIS_FOLLOW_GIMBAL,
  CHASSIS_FOLLOW_IMU,
} chassis_state_e;
typedef struct
{
  robot_interfaces::msg::ReduBldcMotorInfo motor_measure;
  PIDInstance speed_pid;  // 底盘电机速度pid
  float speed;            // 获取轮速
  float speed_set;        // 轮速设定值
  float current_set;      // 电流设定值
} chassis_motor_t;

typedef struct
{
  chassis_state_e chassis_state;                            //底盘状态
  chassis_state_e last_chassis_state;                       //底盘上一次状态
  robot_interfaces::msg::RadioControlInfo chassis_rc_ctrl;  //底盘遥控器控制信息
  geometry_msgs::msg::Twist chassis_cmd_vel;                //底盘速度控制信息
  geometry_msgs::msg::Twist radio_get_cmd_vel;              //遥控器信息解算出来的底盘速度控制信息
  geometry_msgs::msg::Twist remote_get_cmd_vel;             //图传链路信息解算出来的底盘速度控制信息
  geometry_msgs::msg::Twist sub_get_cmd_vel;                //订阅获得的底盘控制信息
  geometry_msgs::msg::Twist chassis_vel;                    //底盘速度信息
  chassis_motor_t chassis_motor[4];                         //底盘电机信息
  yesense_interface::msg::AttitudeMinVru chassis_imu;       //底盘IMU信息
  float chassis_target_yaw;                                 //底盘目标Yaw角度
  float chassis_move_speed;                                  //底盘最大速度
  float chassis_move_accel;                                  //底盘最大加速度
  PIDInstance chassis_angle_pid;   //底盘跟随角度pid
  float delta_z;                   //底盘相对角度
  float vx_set;                    //底盘修正前后速度，向前为正 单位 m/s
  float vy_set;                    //底盘修正左右速度，向左为正 单位 m/s
  float wz_set;                    //底盘设定旋转角速度，逆时针为正 单位 rad/s
  int16_t chassis_current_set[4];  //底盘电机电流设定值
  /* 摇杆中间变量 */
  int16_t vx_channel, vy_channel, yaw_channel, pitch_channel;
} chassis_control_t;

class ChassisControlNode : public rclcpp::Node
{
private:
  /*-------------------------机器人信息------------------------*/

  chassis_control_t chassis_control;

  /*-------------------------信息交互和原始信息变量------------------------*/
  //遥控器信息订阅者
  rclcpp::Subscription<robot_interfaces::msg::RadioControlInfo>::SharedPtr radio_control_info_sub_;
  //遥控器信息变量
  robot_interfaces::msg::RadioControlInfo radio_control_info;
  uint8_t radio_control_info_init_flag;  //遥控器信息初始化标志

  //底盘控制信息订阅者
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  //底盘控制信息变量
  geometry_msgs::msg::Twist cmd_vel_sub_info;
  uint8_t cmd_vel_info_init_flag;  //底盘控制信息初始化标志

  //imu信息订阅者
  rclcpp::Subscription<yesense_interface::msg::AttitudeMinVru>::SharedPtr imu_info_sub_;
  //imu信息变量
  yesense_interface::msg::AttitudeMinVru imu_info;
  uint8_t imu_info_init_flag;  //imu信息初始化标志

  //底盘电机信息订阅者
  rclcpp::Subscription<robot_interfaces::msg::ReduBldcMotorInfo>::SharedPtr chassis_motor_info_sub_;
  //底盘电机信息变量
  robot_interfaces::msg::ReduBldcMotorInfo chassis_motor_info;
  uint8_t chassis_motor_info_init_flag;  //底盘电机信息初始化标志
  //底盘电机电流控制信息发布者
  rclcpp::Publisher<robot_interfaces::msg::ReduBldcMotorCommand>::SharedPtr chassis_motor_command_pub_;


  /*-------------------------系统------------------------*/
  rclcpp::TimerBase::SharedPtr timer_loop;  // 定时器
  /*-------------------------成员函数------------------------*/
  void chasssis_init();                 //底盘初始化
  void chassis_info_update();           //底盘信息更新
  void chassis_state_update();          //底盘状态更新
  void chassis_control_info_calc();     //底盘控制信息计算
  void chassis_control_info_print();    //底盘控制信息打印
  void chassis_control_info_publish();  //底盘控制信息发布
  void chassis_control_info_clear();    //清空底盘控制信息
  void chassis_motor_current_send(int16_t motor1 , int16_t motor2 , int16_t motor3 , int16_t motor4);  //底盘电机电流发送
  void radio_control_info_callback(
    const robot_interfaces::msg::RadioControlInfo::SharedPtr msg);  //遥控器信息回调函数
  void sub_get_cmd_vel_callback(
    const geometry_msgs::msg::Twist::SharedPtr msg);  //底盘控制信息回调函数
  void imu_info_callback(
    const yesense_interface::msg::AttitudeMinVru::SharedPtr msg);  //imu信息回调函数
  void chassis_motor_info_callback(
    const robot_interfaces::msg::ReduBldcMotorInfo::SharedPtr msg);  //底盘电机信息回调函数
  void timer_loop_callback();                                        //定时器回调函数

public:
  ChassisControlNode(const std::string & node_name);
  ~ChassisControlNode();
};
#endif  // !CHASSIS_CONTROL_NODE_HPP
