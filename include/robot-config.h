using namespace vex;
/*************************************

        game configurations

*************************************/
extern bool is_red;
/*************************************

        physical configurations

*************************************/
// 轮距
extern const double car_width;
// 车轮半径
extern const double r_wheel;
// 底盘电机-轮的齿轮传动比
extern const double gear_ratio;
// 电机转角-电机转周的换算比
extern const double r_motor;
// 一个地垫长度(inches)
extern const double cell;
// 里程计偏置（inches）----做垂线
extern const double hOffset;
extern const double vOffset;
// 编码轮周长
extern const double r_wheel_encoder;
// GPS的x轴方向偏置
extern double gps_offset_x;
// GPS的y轴方向偏置
extern double gps_offset_y;
// 编码轮旋转角度
extern const double encoder_rotate_degree;
extern double gps_x;
extern double gps_y;
extern double gps_heading;
extern const double re_pos_dis;
extern double lidar_dis;

extern double gps_x_small;
extern double gps_y_small;
extern bool manual;                          // 是否是手动
extern bool reinforce_stop;                  // 是否强制终止吸环
extern bool ring_convey_stuck;               // 是否卡环
extern bool ring_convey_spin;                // 是否开始进行吸环
extern bool photo_flag;                      // 是否需要进行拍照
extern int ring_color;                       // 对获取的环的颜色进行检查，0是没有环，1是保留，2是丢弃
extern bool half_ring_get;                   // 是否是半吸环
extern double set_convey_belt_spin_time;     // 用在自动函数convey_belt_spin_for_time中的参数,单位：秒
extern bool start_convey_belt_spin_for_time; // 用在自动函数convey_belt_spin_for_time中的参数

extern bool is_reverse;        // 传送带转动方向
extern bool Lidar_detect_open; // 是否开启Lidar检测

extern const double vertical_r;
extern const double horizon_r;
extern const double horizon_offset;  // 水平编码器偏置
extern const double vertical_offset; // 垂直编码器偏置

extern const double turn_minSpeed_with_stake;    // 转弯带桩最小速度
extern const double turn_minSpeed_without_stake; // 转弯不带桩最小速度
extern const double fwd_minSpeed_with_stake;     // 直行带桩最小速度
extern const double fwd_minSpeed_without_stake;  // 直行不带桩最小速度
extern const double ft_minSpeed_with_stake;      // 直行带桩转弯最小速度
extern const double ft_minSpeed_without_stake;   // 直行不带桩转弯最小速度

/*************************************

            VEX devices

*************************************/
extern brain Brain;

extern const int32_t Serialport;
extern motor L1;
extern motor L2;
extern motor L3;
extern motor L4;
extern motor R1;
extern motor R2;
extern motor R3;
extern motor R4;

extern motor_group lift_arm;
extern motor_group roller_group;

extern controller Controller1;
extern motor side_bar;

extern vex::message_link AllianceLink;

extern encoder encoderHorizonal;
extern encoder encoderVertical;

extern pwm_out gas_pull;
extern pwm_out gas_push;
extern pwm_out gas_lift;
extern pwm_out gas_hold;
// extern pwm_out gas_hold2;
// extern pwm_group gas_hold; // 尾夹
extern pwm_out gas_head;
extern pwm_out gas_up;
extern digital_out gas_tail; // 尾夹
extern digital_out gas_headLift;
extern digital_out gas_clutch;   // 离合
extern digital_out gas_upTheCar; // 抬车

extern inertial imu;

extern distance RING_DistanceSensor;
extern distance DistanceSensor;
extern optical RING_OpticalSensor;

extern rotation ArmRotationSensor;
extern rotation roller_group_rotation;
extern rotation encoder_rotation;

extern rotation vertical_encoder; // 垂直编码器
extern rotation horizon_encoder;  // 水平编码器

extern vex::gps GPS_;

extern vision Vision;
extern vision Vision_front;

extern motor convey_beltMotorA;
extern motor convey_beltMotorB;
extern motor_group convey_belt;

extern motor rollerMotorA;

extern std::vector<vision::signature *>
    Red;
extern std::vector<vision::signature *> Blue;

// 四角底盘电机组声明
extern std::vector<vex::motor *> _leftMotors;
extern std::vector<vex::motor *> _rightMotors;

// 八角底盘电机组声明
extern std::vector<vex::motor *> _lfMotors;
extern std::vector<vex::motor *> _lbMotors;
extern std::vector<vex::motor *> _rfMotors;
extern std::vector<vex::motor *> _rbMotors;
// vision signature
extern vision::signature Red1;
extern vision::signature Red2;
extern vision::signature Red3;
extern vision::signature Blue1;
extern vision::signature Blue2;
extern vision::signature Blue3;
extern vision::signature Stake_Red;
extern vision::signature Stake_Blue;
extern vision::signature Stake_Yellow;

extern std::vector<vision::signature *> Red;
extern std::vector<vision::signature *> Blue;

extern aivision::colordesc AIred;
extern aivision::colordesc AIgreen;
extern aivision::colordesc AIblue;

// Ai_vision

extern aivision::aiobjdesc stake;
extern aivision::aiobjdesc r_ring;
extern aivision::aiobjdesc b_ring;

extern aivision AV;
// extern pwm_out gas;

/**
 * Used to initialize code/tasks/devices added using tools in VEXcode Pro.
 *
 * This should be called at the start of your int main function.
 */
void vexcodeInit(void);