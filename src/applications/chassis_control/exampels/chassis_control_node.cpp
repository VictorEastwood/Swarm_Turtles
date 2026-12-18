/**
 *************************(C) COPYRIGHT 2025 DragonBot*************************
 * @file       chassis_control_node.cpp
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
#include "chassis_control_node.hpp"

ChassisControlNode::ChassisControlNode(const std::string & node_name) : Node(node_name)
{
  RCLCPP_INFO(this->get_logger(), "ChassisControlNode has been started.");
  // 遥控器信息订阅者初始化
  radio_control_info_sub_ = this->create_subscription<robot_interfaces::msg::RadioControlInfo>(
    RADIO_CONTROL_INFO_TOPIC_NAME, 1,
    std::bind(&ChassisControlNode::radio_control_info_callback, this, std::placeholders::_1));

  // 底盘控制信息订阅者初始化
  cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
    CHASSIS_CONTROL_TOPIC_NAME, 1,
    std::bind(&ChassisControlNode::sub_get_cmd_vel_callback, this, std::placeholders::_1));

  // imu信息订阅者初始化
  imu_info_sub_ = this->create_subscription<yesense_interface::msg::AttitudeMinVru>(
    ATTITUDE_MIN_VRU_TOPIC_NAME, 1,
    std::bind(&ChassisControlNode::imu_info_callback, this, std::placeholders::_1));

  // 底盘电机信息订阅者初始化
  chassis_motor_info_sub_ = this->create_subscription<robot_interfaces::msg::ReduBldcMotorInfo>(
    REDU_BLDC_MOTOR_INFO_TOPIC_NAME, 1,
    std::bind(&ChassisControlNode::chassis_motor_info_callback, this, std::placeholders::_1));
  // 底盘电机电流控制信息发布者初始化
  chassis_motor_command_pub_ = this->create_publisher<robot_interfaces::msg::ReduBldcMotorCommand>(
    REDU_BLDC_MOTOR_COMMAND_TOPIC_NAME, 1);

  //底盘初始化
  chasssis_init();

  // 定时器初始化
  timer_loop = this->create_wall_timer(
    std::chrono::milliseconds(CHASSIS_CONTROL_TIME_MS),
    std::bind(&ChassisControlNode::timer_loop_callback, this));
}
ChassisControlNode::~ChassisControlNode()
{
  RCLCPP_INFO(this->get_logger(), "ChassisControlNode has been terminated.");
  chassis_motor_current_send(0, 0, 0, 0);
}
void ChassisControlNode::chasssis_init()
{
  chassis_control.chassis_state = CHASSIS_INIT;       //底盘状态初始化
  chassis_control.last_chassis_state = CHASSIS_INIT;  //底盘上一次状态初始化

  // 初始化底盘电机PID
  PID_Init_Config_s motor_speed_config{
    S3519_SPEED_PID_KP,        // Kp
    S3519_SPEED_PID_KI,        // Ki
    0.0f,                      // Kd
    S3519_SPEED_PID_MAX_OUT,   // MaxOut
    0.0f,                      // DeadBand
    PID_DerivativeFilter,      // Improve
    S3519_SPEED_PID_MAX_IOUT,  // IntegralLimit
    0.0f,                      // CoefA
    0.0f,                      // CoefB
    0.0f,                      // Output_LPF_RC
    S3519_SPEED_PID_D_LPF_RC   // Derivative_LPF_RC
  };

  // 初始化底盘角度PID
  PID_Init_Config_s angle_config{
    CHASSIS_FOLLOW_GIMBAL_PID_KP,       // Kp
    0.0f,                               // Ki
    CHASSIS_FOLLOW_GIMBAL_PID_KD,       // Kd
    CHASSIS_FOLLOW_GIMBAL_PID_MAX_OUT,  // MaxOut
    0.0f,                               // DeadBand
    PID_DerivativeFilter,               // Improve
    0.0f,                               // IntegralLimit
    0.0f,                               // CoefA
    0.0f,                               // CoefB
    0.0f,                               // Output_LPF_RC
    CHASSIS_FOLLOW_GIMBAL_PID_D_LPF_RC  // Derivative_LPF_RC
  };

  for (int i = 0; i < 4; i++) {
    chassis_control.chassis_motor[i].speed_set = 0;    //底盘电机速度设定值初始化
    chassis_control.chassis_motor[i].current_set = 0;  //底盘电机电流设定值初始化
    chassis_control.chassis_motor[i].speed_pid.Init(&motor_speed_config);  //底盘电机速度PID初始化
  }

  chassis_control.chassis_angle_pid.Init(&angle_config);  //底盘角度PID初始化
  chassis_control_info_clear();                           //底盘控制信息清零
}
void ChassisControlNode::chassis_info_update()
{
  /*--------------------底盘IMU信息更新-----------------------*/
  //由于底盘IMU信息的俯仰角、横滚角、偏航角信息是以角度为单位的，所以需要转换为弧度
  chassis_control.chassis_imu = imu_info;
  chassis_control.chassis_imu.euler.pitch =
    imu_info.euler.pitch * CHASSIS_IMU_ANGLE_TO_RAD;  //底盘IMU俯仰角信息更新
  chassis_control.chassis_imu.euler.roll =
    imu_info.euler.roll * CHASSIS_IMU_ANGLE_TO_RAD;  //底盘IMU横滚角信息更新
  chassis_control.chassis_imu.euler.yaw =
    imu_info.euler.yaw * CHASSIS_IMU_ANGLE_TO_RAD;  //底盘IMU偏航角信息更新
  // RCLCPP_INFO(this->get_logger(), "yaw: %f", chassis_control.chassis_imu.euler.yaw);
  /*--------------------底盘电机信息更新-----------------------*/
  for (int i = 0; i < 4; i++) {
    chassis_control.chassis_motor[i].speed =
      chassis_control.chassis_motor[i].motor_measure.speed_rpm *
      CHASSIS_MOTOR_RPM_TO_VECTOR_SEN;  //底盘电机速度信息更新
  }
  // RCLCPP_INFO(
  //   this->get_logger(), "speed: %f, %f, %f, %f", chassis_control.chassis_motor[0].speed,
  //   chassis_control.chassis_motor[1].speed, chassis_control.chassis_motor[2].speed,
  //   chassis_control.chassis_motor[3].speed);
  /*---------------------控制信息更新---------------------------*/
  chassis_control.chassis_rc_ctrl = radio_control_info;  //底盘遥控器控制信息更新
  chassis_control.sub_get_cmd_vel = cmd_vel_sub_info;    //底盘速度控制信息更新
}  //底盘信息更新
void ChassisControlNode::chassis_state_update()  //底盘状态更新
{
  // if(rc_is_online)
  if (true) {
    if (switch_is_up(chassis_control.chassis_rc_ctrl.sc)) {
      chassis_control.chassis_state = CHASSIS_INDENPENDENT;
      chassis_control.chassis_move_speed = CHASSIS_MOVE_SPEED_HIGH;
      chassis_control.chassis_move_accel = CHASSIS_MOVE_ACCEL_HIGH;

    } else if (switch_is_mid(chassis_control.chassis_rc_ctrl.sc)) {
      chassis_control.chassis_state = CHASSIS_INDENPENDENT;
      chassis_control.chassis_move_speed = CHASSIS_MOVE_SPEED_LOW;
      chassis_control.chassis_move_accel = CHASSIS_MOVE_ACCEL_LOW;

    } else {
      chassis_control.chassis_state = CHASSSIS_ZERO_FORCE;
    }
  } else {
    chassis_control.chassis_state = CHASSSIS_ZERO_FORCE;
  }
  if (chassis_control.chassis_state != chassis_control.last_chassis_state) {
    chassis_control.last_chassis_state = chassis_control.chassis_state;
    switch (chassis_control.chassis_state) {
      case CHASSIS_INIT:  //底盘状态初始化
        break;
      case CHASSSIS_ZERO_FORCE:  //底盘状态切换到零力
        RCLCPP_INFO(this->get_logger(), "Chassis state switch to zero force.");
        chassis_control_info_clear();  //底盘控制信息清零
        break;
      case CHASSIS_INDENPENDENT:  //底盘状态切换到独立
        RCLCPP_INFO(this->get_logger(), "Chassis state switch to independent.");
        chassis_control_info_clear();  //底盘控制信息清零
        chassis_control.chassis_target_yaw =
          chassis_control.chassis_imu.euler.yaw;  //底盘目标Yaw角度更新
        break;
      case CHASSIS_FOLLOW_GIMBAL:  //底盘状态切换到跟随云台
        RCLCPP_INFO(this->get_logger(), "Chassis state switch to follow gimbal.");
        chassis_control_info_clear();  //底盘控制信息清零
        break;
      case CHASSIS_FOLLOW_IMU:  //底盘状态切换到跟随IMU
        RCLCPP_INFO(this->get_logger(), "Chassis state switch to follow imu.");
        chassis_control_info_clear();  //底盘控制信息清零
        break;
      default:
        break;
    }
    chassis_control.last_chassis_state = chassis_control.chassis_state;
  }
}
void ChassisControlNode::chassis_control_info_calc()
{
  /*-------------------------------死区限制-------------------------------------*/
  rc_deadband_limit(
    chassis_control.chassis_rc_ctrl.rocker_r1, chassis_control.vx_channel, RC_DEADBAND, VX_RC_DIR);
  rc_deadband_limit(
    chassis_control.chassis_rc_ctrl.rocker_r, chassis_control.vy_channel, RC_DEADBAND, VY_RC_DIR);
  rc_deadband_limit(
    chassis_control.chassis_rc_ctrl.rocker_l, chassis_control.yaw_channel, RC_DEADBAND, YAW_RC_DIR);
  rc_deadband_limit(
    chassis_control.chassis_rc_ctrl.rocker_l1, chassis_control.pitch_channel, RC_DEADBAND,
    PITCH_RC_DIR);

  /*-------------------------------计算Vx速度-------------------------------*/
  /* 速度临时设定值 */
  float vx_set_temp;
  float vy_set_temp;
  // float vx_ch_temp;
  // float vy_ch_temp;
  // float vx_ch_fabs_temp;
  // float vy_ch_fabs_temp;

  // 判断是否需要刹车或减速
  if (
    chassis_control.vx_channel == 0 ||
    (float)chassis_control.vx_channel * chassis_control.radio_get_cmd_vel.linear.x < 0.0f) {
    vx_set_temp = 0.0f;  // 速度设定值为0
  } else {
    // vx_ch_temp = (float)chassis_control.vx_channel / 680.0f;
    // vx_ch_fabs_temp = fabs(vx_ch_temp);
    // vx_set_temp = vx_ch_fabs_temp * vx_ch_temp * chassis_control.chassis_move_speed;
    vx_set_temp = (float)chassis_control.vx_channel / 670.0f * chassis_control.chassis_move_speed;
  }
  // 速度即将收敛
  if (fabs(vx_set_temp - chassis_control.radio_get_cmd_vel.linear.x) < 1.1f * chassis_control.chassis_move_accel)
    chassis_control.radio_get_cmd_vel.linear.x = vx_set_temp;
  else {  // 速度未收敛，用加速度设定值获取速度设定值
    if (vx_set_temp < chassis_control.radio_get_cmd_vel.linear.x)
      chassis_control.radio_get_cmd_vel.linear.x -= chassis_control.chassis_move_accel;
    else
      chassis_control.radio_get_cmd_vel.linear.x += chassis_control.chassis_move_accel;
  }
  /*-------------------------------计算Vy速度-------------------------------*/
  // 判断是否需要刹车或减速
  if (
    chassis_control.vy_channel == 0 ||
    (float)chassis_control.vy_channel * chassis_control.radio_get_cmd_vel.linear.y < 0.0f)
    vy_set_temp = 0.0f;  // 速度设定值为0
  else {
    // vy_ch_temp = (float)chassis_control.vy_channel / 680.0f;
    // vy_ch_fabs_temp = fabs(vy_ch_temp);
    // vy_set_temp = vy_ch_fabs_temp * vy_ch_temp * CHASSIS_MOVE_SPEED;
    vy_set_temp = (float)chassis_control.vy_channel / 670.0f * chassis_control.chassis_move_speed;
  }

  // 速度即将收敛
  if (fabs(vy_set_temp - chassis_control.radio_get_cmd_vel.linear.y) < 1.1f * chassis_control.chassis_move_accel)
    chassis_control.radio_get_cmd_vel.linear.y = vy_set_temp;
  else {  // 速度未收敛，用加速度设定值获取速度设定值
    if (vy_set_temp < chassis_control.radio_get_cmd_vel.linear.y)
      chassis_control.radio_get_cmd_vel.linear.y -= chassis_control.chassis_move_accel;
    else
      chassis_control.radio_get_cmd_vel.linear.y += chassis_control.chassis_move_accel;
  }
  chassis_control.radio_get_cmd_vel.angular.z = chassis_control.yaw_channel * YAW_VEL_RC_SEN;
  /*---------------------------计算底盘速度设定值----------------------------*/
  if (
    chassis_control.chassis_state != CHASSSIS_ZERO_FORCE &&
    chassis_control.chassis_state != CHASSIS_INIT) {
    chassis_control.chassis_cmd_vel.linear.x = chassis_control.radio_get_cmd_vel.linear.x +
                                               chassis_control.remote_get_cmd_vel.linear.x +
                                               chassis_control.sub_get_cmd_vel.linear.x;
    chassis_control.chassis_cmd_vel.linear.y = chassis_control.radio_get_cmd_vel.linear.y +
                                               chassis_control.remote_get_cmd_vel.linear.y +
                                               chassis_control.sub_get_cmd_vel.linear.y;
    chassis_control.chassis_cmd_vel.angular.z = chassis_control.radio_get_cmd_vel.angular.z +
                                                chassis_control.remote_get_cmd_vel.angular.z +
                                                chassis_control.sub_get_cmd_vel.angular.z;
    chassis_control.chassis_target_yaw =
      rad_format(chassis_control.chassis_target_yaw + chassis_control.yaw_channel * YAW_RAD_RC_SEN);
    // RCLCPP_INFO(
    //   this->get_logger(), "linear.x: %f, linear.y: %f, angular.z: %f ,target_yaw: %f",
    //   chassis_control.chassis_cmd_vel.linear.x, chassis_control.chassis_cmd_vel.linear.y,
    //   chassis_control.chassis_cmd_vel.angular.z, chassis_control.chassis_target_yaw);
  } else {
    chassis_control_info_clear();
  }
  /*---------------------------平移速度修正----------------------------*/
  float sin_z = 0.0f;
  float cos_z = 0.0f;

  switch (chassis_control.chassis_state) {
    case CHASSIS_INIT:  //底盘状态初始化
      break;

    case CHASSSIS_ZERO_FORCE:  //底盘状态切换到零力
      break;

    case CHASSIS_INDENPENDENT:  //底盘状态切换到独立
      chassis_control.vx_set = chassis_control.chassis_cmd_vel.linear.x;
      chassis_control.vy_set = chassis_control.chassis_cmd_vel.linear.y;
      LimitOutput(chassis_control.vx_set, -chassis_control.chassis_move_speed, chassis_control.chassis_move_speed);
      LimitOutput(chassis_control.vy_set, -chassis_control.chassis_move_speed, chassis_control.chassis_move_speed);
      chassis_control.wz_set = chassis_control.chassis_cmd_vel.angular.z;
      break;

    case CHASSIS_FOLLOW_GIMBAL:  //底盘状态切换到跟随云台
      break;

    case CHASSIS_FOLLOW_IMU:  //底盘状态切换到跟随IMU
      chassis_control.delta_z =
        rad_format(chassis_control.chassis_imu.euler.yaw - chassis_control.chassis_target_yaw);
      sin_z = sinf(chassis_control.delta_z);
      cos_z = cosf(chassis_control.delta_z);
      chassis_control.vx_set = cos_z * chassis_control.chassis_cmd_vel.linear.x +
                               sin_z * chassis_control.chassis_cmd_vel.linear.y;
      chassis_control.vy_set = -sin_z * chassis_control.chassis_cmd_vel.linear.x +
                               cos_z * chassis_control.chassis_cmd_vel.linear.y;
      LimitOutput(chassis_control.vx_set, -chassis_control.chassis_move_speed, chassis_control.chassis_move_speed);
      LimitOutput(chassis_control.vy_set, -chassis_control.chassis_move_speed, chassis_control.chassis_move_speed);
      chassis_control.wz_set =
        chassis_control.chassis_angle_pid.Calculate(0.0f, chassis_control.delta_z);
      break;
    default:
      break;
  }
  // RCLCPP_INFO(
  //   this->get_logger(), "vx_set: %f, vy_set: %f, wz_set: %f", chassis_control.vx_set,
  //   chassis_control.vy_set, chassis_control.wz_set);
  /*------------------------正解四个轮子的速度-------------------------*/
  static float max_vector = 0.0f, vector_rate = 0.0f;
  static float wheel_speed[4] = {0.0f, 0.0f, 0.0f, 0.0f};
  static float temp = 0.0f;

  // 目前全部反向，原因未知，现在所有输出都讲反向给出（加了-（））
  wheel_speed[0] =
    -(-chassis_control.vx_set - chassis_control.vy_set +
      (CHASSIS_WZ_SET_SCALE_Y - CHASSIS_WZ_SET_SCALE_X - 1.0f) * MOTOR_DISTANCE_TO_CENTER *
        chassis_control.wz_set);
  wheel_speed[1] =
    -(chassis_control.vx_set - chassis_control.vy_set +
      (CHASSIS_WZ_SET_SCALE_Y + CHASSIS_WZ_SET_SCALE_X - 1.0f) * MOTOR_DISTANCE_TO_CENTER *
        chassis_control.wz_set);
  wheel_speed[2] =
    -(chassis_control.vx_set + chassis_control.vy_set +
      (-CHASSIS_WZ_SET_SCALE_Y + CHASSIS_WZ_SET_SCALE_X - 1.0f) * MOTOR_DISTANCE_TO_CENTER *
        chassis_control.wz_set);
  wheel_speed[3] =
    -(-chassis_control.vx_set + chassis_control.vy_set +
      (-CHASSIS_WZ_SET_SCALE_Y - CHASSIS_WZ_SET_SCALE_X - 1.0f) * MOTOR_DISTANCE_TO_CENTER *
        chassis_control.wz_set);
  /*----------------------计算轮子最大角速度设定值----------------------*/
  for (uint8_t i = 0; i < 4; i++) {
    chassis_control.chassis_motor[i].speed_set = wheel_speed[i];
    temp = fabsf(chassis_control.chassis_motor[i].speed_set);
    if (max_vector < temp) {
      max_vector = temp;
    }
  }
  if (max_vector > MAX_WHEEL_SPEED) {
    vector_rate = MAX_WHEEL_SPEED / max_vector;
    for (uint8_t i = 0; i < 4; i++) {
      chassis_control.chassis_motor[i].speed_set *= vector_rate;
    }
  }
  // RCLCPP_INFO(this->get_logger(), "speed_set: %f, %f, %f, %f", chassis_control.chassis_motor[0].speed_set,
  //             chassis_control.chassis_motor[1].speed_set, chassis_control.chassis_motor[2].speed_set,
  //             chassis_control.chassis_motor[3].speed_set);
  /*----------------------计算底盘电机电流设定值----------------------*/
  if (
    chassis_control.chassis_state != CHASSSIS_ZERO_FORCE &&
    chassis_control.chassis_state != CHASSIS_INIT) {
    for (uint8_t i = 0; i < 4; i++) {
      chassis_control.chassis_motor[i].current_set =
        (int16_t)chassis_control.chassis_motor[i].speed_pid.Calculate(
          chassis_control.chassis_motor[i].speed_set, chassis_control.chassis_motor[i].speed);
    }
  } else {
    chassis_control.chassis_angle_pid.Clear();
    for (uint8_t i = 0; i < 4; i++) {
      chassis_control.chassis_motor[i].speed_pid.Clear();
      chassis_control.chassis_motor[i].current_set = 0;
    }
  }
}

void ChassisControlNode::chassis_control_info_publish()
{
  if (
    chassis_control.chassis_state != CHASSSIS_ZERO_FORCE &&
    chassis_control.chassis_state != CHASSIS_INIT) {
    chassis_motor_current_send(
      chassis_control.chassis_motor[0].current_set, chassis_control.chassis_motor[1].current_set,
      chassis_control.chassis_motor[2].current_set, chassis_control.chassis_motor[3].current_set);
  } else {
    chassis_motor_current_send(0, 0, 0, 0);
  }
}
void ChassisControlNode::chassis_control_info_clear()
{
  //底盘速度控制信息清零
  chassis_control.chassis_cmd_vel.linear.x = 0;
  chassis_control.chassis_cmd_vel.linear.y = 0;
  chassis_control.chassis_cmd_vel.angular.z = 0;
  //底盘电机电流设定值和PID清零
  for (int i = 0; i < 4; i++) {
    chassis_control.chassis_motor[i].speed_set = 0;
    chassis_control.chassis_motor[i].current_set = 0;
    chassis_control.chassis_motor[i].speed_pid.Clear();
  }
  //底盘角度PID清零
  chassis_control.chassis_angle_pid.Clear();
}
/**
 * @brief 遥控器信息回调函数
 * @param msg 遥控器信息指针
 */
void ChassisControlNode::radio_control_info_callback(
  const robot_interfaces::msg::RadioControlInfo::SharedPtr msg)
{
  static int8_t radio_control_info_init_cnt = 100;  // 遥控器信息初始化计数
  if (radio_control_info_init_cnt > 0) {
    radio_control_info_init_cnt--;
    if (radio_control_info_init_cnt == 0) {
      radio_control_info_init_flag = 1;  // 遥控器信息初始化标志
      radio_control_info_init_cnt--;
      RCLCPP_INFO(this->get_logger(), "Chassis radio control info init success.");
    }
  }
  radio_control_info = *msg;  // 复制消息到成员变量
  // 处理数据...
}
/**
 * @brief 底盘控制信息回调函数
 * @param msg 底盘控制信息指针
 */
void ChassisControlNode::sub_get_cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  cmd_vel_sub_info = *msg;  // 复制消息到成员变量
  // 处理数据...
}

/**
 * @brief imu信息回调函数
 * @param msg imu信息指针
 */
void ChassisControlNode::imu_info_callback(
  const yesense_interface::msg::AttitudeMinVru::SharedPtr msg)
{
  static int8_t imu_info_init_cnt = 100;  // imu信息初始化计数
  if (imu_info_init_cnt > 0) {
    imu_info_init_cnt--;
    if (imu_info_init_cnt == 0) {
      imu_info_init_flag = 1;  // imu信息初始化标志
      imu_info_init_cnt--;
      RCLCPP_INFO(this->get_logger(), "Chassis imu info init success.");
    }
  }
  imu_info = *msg;  // 复制消息到成员变量

  // 处理数据...
}

void ChassisControlNode::chassis_motor_info_callback(
  const robot_interfaces::msg::ReduBldcMotorInfo::SharedPtr msg)
{
  static int8_t chassis_motor_info_init_cnt = 100;  // 底盘电机信息初始化计数
  if (chassis_motor_info_init_cnt > 0) {
    chassis_motor_info_init_cnt--;
    if (chassis_motor_info_init_cnt == 0) {
      chassis_motor_info_init_flag = 1;  // 底盘电机信息初始化标志
      chassis_motor_info_init_cnt--;
      RCLCPP_INFO(this->get_logger(), "Chassis motor info init success.");
    }
  }
  chassis_motor_info = *msg;  // 复制消息到成员变量
  switch (chassis_motor_info.motor_id) {
    case 0x201:
      chassis_control.chassis_motor[0].motor_measure = chassis_motor_info;
      break;
    case 0x202:
      chassis_control.chassis_motor[1].motor_measure = chassis_motor_info;
      break;
    case 0x203:
      chassis_control.chassis_motor[2].motor_measure = chassis_motor_info;
      break;
    case 0x204:
      chassis_control.chassis_motor[3].motor_measure = chassis_motor_info;
      break;
    default:
      break;
  }
  // 处理数据...
}
void ChassisControlNode::chassis_motor_current_send(
  int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4)
{
  //底盘电机电流控制信息
  robot_interfaces::msg::ReduBldcMotorCommand chassis_motor_command;
  chassis_motor_command.command_id = 0x200;
  chassis_motor_command.motor_set_current.push_back(motor1);
  chassis_motor_command.motor_set_current.push_back(motor2);
  chassis_motor_command.motor_set_current.push_back(motor3);
  chassis_motor_command.motor_set_current.push_back(motor4);
  chassis_motor_command_pub_->publish(chassis_motor_command);
}

void ChassisControlNode::timer_loop_callback()
{
  if (radio_control_info_init_flag && imu_info_init_flag && chassis_motor_info_init_flag) {
    chassis_info_update();           // 底盘信息更新
    chassis_state_update();          // 底盘状态更新
    chassis_control_info_calc();     // 底盘控制信息计算
    chassis_control_info_publish();  // 底盘控制信息发布
  }
}
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto chassis_control_node =
    std::make_shared<ChassisControlNode>("chassis_control_node");  // 创建节点
  rclcpp::spin(chassis_control_node);                              // 运行节点
  rclcpp::shutdown();                                              // 关闭 ROS 2 客户端库
  return 0;
}