#include "vex.h"

using namespace vex;

/*************************************

        physical configurations
301  235
*************************************/
const double car_width = 30.13 / 2.54 * 2;           // 轮距
const double r_wheel = 2.75 / 2;                     // 车轮半径
const double gear_ratio = 1;                         // 底盘电机-轮的齿轮传动比（加速配比就大于1，减速配比就小于1）
const double r_motor = r_wheel * gear_ratio;         // 电机转角-电机转周的换算比
const double cell = 24;                              // 一个地垫长度(inches)
const double hOffset = 0;                            // 里程计偏置（inches）----从旋转中心向里程计轮延伸方向作垂线
const double vOffset = 7.6 / 2.54;  //-1.5/2.54;     // 里程计偏置（inches）----从旋转中心向里程计轮延伸方向作垂线
const double r_wheel_encoder = 3.1415926 / 180;      // 转一度实际走多少
double gps_offset_x = 4.65;                          // GPS的x轴方向偏置
double gps_offset_y = 6.21;                          // GPS的y轴方向偏置
const double encoder_rotate_degree = 0;              // 编码轮旋转角度
double set_convey_belt_spin_time = 0;                // 用在自动函数convey_belt_spin_for_time中的参数
bool start_convey_belt_spin_for_time = false;        // 用在自动函数convey_belt_spin_for_time中的参数
bool Lidar_detect_open = false;                      // 是否开启Lidar检测
double lidar_dis = 123;
/*************************************

            state flags

*************************************/
// gps坐标(带旋转中心偏置修正)
double gps_x = 0;
double gps_y = 0;
double gps_heading = 0;

double gps_x_small = 0;
double gps_y_small = 0;

bool manual = false;             // 是否是手动
bool reinforce_stop = false;     // 是否强制终止吸环
bool ring_convey_spin = false;   // 是否开始进行吸环
bool photo_flag = false;         // 是否需要进行拍照 
bool ring_convey_stuck = false;  // 是否卡环
int ring_color = 0;              // 对获取的环的颜色进行检查，0是没有环，1是要保留的环，2是要丢弃的环
bool half_ring_get = false;      // 半吸环


bool is_reverse = false;         //传送带转动方向
const double re_pos_dis = 5.565;
/*************************************

            minspeed config

*************************************/
const double turn_minSpeed_with_stake = 19.5;  //转弯带桩最小速度
const double turn_minSpeed_without_stake = 18; //转弯不带桩最小速度
const double fwd_minSpeed_with_stake = 8;      //直行带桩最小速度
const double fwd_minSpeed_without_stake = 7;   //直行不带桩最小速度
const double ft_minSpeed_with_stake = 6.5;     //直行带桩的转弯最小速度
const double ft_minSpeed_without_stake = 5;    //直行不带桩的转弯最小速度
/*************************************

            VEX devices

*************************************/
// A global instance of brain used for printing to the V5 Brain screen
brain  Brain;

motor L1 = motor(PORT15, ratio6_1, false);
motor L2 = motor(PORT14, ratio6_1, true);
motor L3 = motor(PORT19, ratio6_1, false);
motor L4 = motor(PORT17, ratio6_1, true);
motor L5 = motor(PORT22, ratio6_1, false);

motor R1 = motor(PORT6, ratio6_1, true);
motor R2 = motor(PORT4, ratio6_1, false);
motor R3 = motor(PORT7, ratio6_1, true);
motor R4 = motor(PORT20, ratio6_1, false);
motor R5 = motor(PORT22, ratio6_1, false);

std::vector<vex::motor*> _leftMotors = { &L1, &L2, &L3, &L4 , &L5 };
std::vector<vex::motor*> _rightMotors = { &R1, &R2, &R3, &R4 , &R5 };

const int32_t Serialport = vex::PORT22;
// 4  6  7 

// 底盘电机 - 八角底盘
// motor lf1 = motor(PORT1, ratio18_1, false);
// motor lf2 = motor(PORT2, ratio18_1, true);
// motor lb1 = motor(PORT3, ratio18_1, false);
// motor lb2 = motor(PORT4, ratio18_1, true);
// motor rf1 = motor(PORT10, ratio18_1, false);
// motor rf2 = motor(PORT9, ratio18_1, true);
// motor rb1 = motor(PORT11, ratio18_1, false);
// motor rb2 = motor(PORT12, ratio18_1, true);

// std::vector<vex::motor*> _lfMotors = {&lf1, &lf2};
// std::vector<vex::motor*> _lbMotors = {&lb1, &lb2};
// std::vector<vex::motor*> _rfMotors = {&rf1, &rf2};
// std::vector<vex::motor*> _rbMotors = {&rb1, &rb2};

// 抬升臂
// motor lift_armMotorA = motor(PORT22, ratio36_1, true); //红电机
// motor lift_armMotorB = motor(PORT22, ratio36_1, false);
// motor_group lift_arm = motor_group(lift_armMotorA, lift_armMotorB);

// motor FrontMotor1 = motor(PORT22, ratio6_1, false);
// motor FrontMotor2 = motor(PORT22, ratio6_1, true);
// motor FrontMotor3 = motor(PORT22, ratio6_1, true);
// motor FrontMotor4 = motor(PORT22, ratio6_1, true);
// motor BackMotor1 = motor(PORT22, ratio6_1, false);
// motor BackMotor2 = motor(PORT22, ratio6_1, false);
// motor BackMotor3 = motor(PORT22, ratio6_1, false);

motor convey_A = motor(Serialport, ratio18_1, false);
motor convey_B = motor(Serialport, ratio18_1, false);
motor convey_C = motor(Serialport, ratio18_1, false);
motor convey_D = motor(Serialport, ratio18_1, false);
motor convey_E = motor(Serialport, ratio18_1, false);
motor convey_F = motor(Serialport, ratio18_1, false);
// motor_group convey_belt = motor_group(convey_beltMotorA, convey_beltMotorB);

// 吸球
// motor rollerMotorA = motor(PORT17, ratio6_1, false);
// motor rollerMotorB = motor(PORT22, ratio18_1, false);
// motor_group roller_group = motor_group(rollerMotorA, rollerMotorB);
// 遥控器
controller Controller1 = controller(primary);
// 通信天线
vex::message_link AllianceLink(PORT22, "tju1", linkType::worker);
// 里程计
encoder encoderHorizonal = encoder(Brain.ThreeWirePort.H);
encoder encoderVertical = encoder(Brain.ThreeWirePort.H);
// 导入杆
motor side_bar = motor(PORT22, ratio18_1, false);
// imu惯性传感器
inertial imu = inertial(PORT22);  // 第二个参数要写right

// 气动件
pwm_out gas_pull = pwm_out(Brain.ThreeWirePort.E);//left 夹子 pull 
pwm_out gas_push = pwm_out(Brain.ThreeWirePort.E);//right    进攻钩 push 
pwm_out gas_lift = pwm_out(Brain.ThreeWirePort.E);//Down  挂
pwm_out gas_hold = pwm_out(Brain.ThreeWirePort.E);//B     尾夹 
pwm_out gas_head = pwm_out(Brain.ThreeWirePort.E);//A     莱茵敲头
pwm_out gas_up = pwm_out(Brain.ThreeWirePort.E);//up     抬头

pwm_out gas_input_A = pwm_out(Brain.ThreeWirePort.A);
pwm_out gas_input_B = pwm_out(Brain.ThreeWirePort.D);

// 距离传感器
distance RING_DistanceSensor = distance(PORT22);
distance DistanceSensor = distance(PORT22);
// 光学传感器
optical RING_OpticalSensor = optical(PORT22);
// gps
gps GPS_ = gps(PORT22, 0, 0, inches, 0);

// 旋转传感器
rotation ArmRotationSensor = rotation(PORT22, false);
rotation roller_group_rotation = rotation(PORT22,false);
rotation encoder_rotation = rotation(PORT22,false);

// vision signature
vision::signature Red1 = vision::signature(1, 9051, 11375, 10213, -1977, -833, -1405, 1.6711680, 0);
vision::signature Red2 = vision::signature(1,  5461, 8761, 7111, -1457, -167, -812, 0.8144962, 0);
vision::signature Red3 = vision::signature(1,  8191, 9637, 8914, -1831, -735, -1283, 0.6828844, 0);

vision::signature Blue1 = vision::signature(2, -5461, -3919,  -4690, 7721, 11045, 9383, 1.123142, 0);
vision::signature Blue2 = vision::signature(2, -5461, -3919,  -4690, 7721, 11045, 9383, 1.123142, 0);
vision::signature Blue3 = vision::signature(2,  -4177, -3545, -3861, 6099, 7047, 6573, 1.2, 0);

std::vector<vision::signature*>Red = {&Red1, &Red2, &Red3};
std::vector<vision::signature*>Blue = {&Blue1, &Blue2, &Blue3};

vision::signature Stake_Red = vision::signature(1,  6889, 10071, 8480, -1219, -343, -781, 0.7551798, 0);
vision::signature Stake_Blue = vision::signature(2,  -5461, -3919,  -4690, 7721, 11045, 9383, 1.123142, 0);
vision::signature Stake_Yellow = vision::signature(3,   -3313, -1611, -2462, -6767, -5311, -6039, 0.9483626, 0);
// vision
vision Vision = vision(PORT22, 50, Red1, Blue2);
// vision Vision_front = vision(PORT5, 50, Stake_Red, Stake_Blue, Stake_Yellow);

aivision::colordesc AIred(1,     204,      62,     84,   10.00,    0.51);
aivision::colordesc AIgreen(2,      139,     155,     85,   18.00,    0.5);
aivision::colordesc AIblue(3,      72,     169,     196,   18.00,    0.5);

//Ai_vision

aivision::aiobjdesc stake = aivision::aiobjdesc(0);
aivision::aiobjdesc r_ring = aivision::aiobjdesc(1);
aivision::aiobjdesc b_ring = aivision::aiobjdesc(2);


aivision AV = aivision(PORT22,AIred,AIgreen,AIblue,stake,r_ring,b_ring);

bool RemoteControlCodeEnabled = true;

/*************************************

            axis defination

*************************************/
/*

robot_local : 

                  ^ y   Head  ^    ^--->
                  |           |    |<-- imu  
                  |
                  |
(rotation_center) |——————————> x


robot_global : 

                  ^ y
                  |           
                  |
                  |
         (middle) |——————————> x

*/

/**
 * Used to initialize code/tasks/devices added using tools in VEXcode Pro.
 * 
 * This should be called at the start of your int main function.
 */
void vexcodeInit( void ) {
  // nothing to initialize
}