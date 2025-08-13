/*----------------------------------------------------------------------------*/
/*                                                                            */
/*    Author:       TJU-CodeWeavers                                           */
/*    Created:      2023/11/1 23:12:20                                        */
/*    Description:  tjulib for V5 project                                     */
/*                                                                            */
/*----------------------------------------------------------------------------*/
#include "vex.h"
#include "tjulib.h"
#include <random>
#include <string>
#include <memory>

using namespace vex;
using namespace tjulib;

enum AUTO_MODE
{
    RED_minus_attack,
    RED_minus_defense,
    RED_minus_mid,
    BLUE_minus_attack,
    BLUE_minus_defense,
    BLUE_minus_mid
};
/*---------------  模式选择  ---------------*/
// 如果进行技能赛就def，否则注释，进行自动
#define SKILL
// 如果用里程计就def，否则注释，用雷达
#define ODOM
// 如果要开启远程调试就def，否则就注释

// 定义自动类型

/********RED**********/
// #define RED_MINUS_ATTACK
// #define RED_MINUS_DEFENSE
// #define RED_MINUS_MID
// #define BLUE_MINUS_ATTACK
// #define BLUE_MINUS_DEFENSE
// #define BLUE_MINUS_MID

/*-------------------------------------------*/
#ifdef SKILL
#define RED
#endif

#ifdef RED_MINUS_ATTACK
#define RED
#endif
#ifdef RED_MINUS_DEFENSE
#define RED
#endif
#ifdef RED_MINUS_MID
#define RED
#endif

// #define LIDAR
/**************************电机定义***********************************/
// ordinary chassis define
std::vector<std::vector<vex::motor *> *> _chassisMotors = {&_leftMotors, &_rightMotors};
// oct chassis define
// std::vector<std::vector<vex::motor *> *> _chassisMotors = {&_lfMotors, &_lbMotors, &_rfMotors, &_rbMotors};
/**************************调参区域***********************************/

// Definition of const variables
const double PI = 3.1415926535;

// imu零漂误差修正
double zero_drift_error = 0; // 零漂误差修正，程序执行时不断增大
double correct_rate = 0.0000;

// 全局计时器
static timer global_time;
// 竞赛模板类
competition Competition;

// 红方标志
#ifdef RED
bool is_red = true;
#else
bool is_red = false;
#endif
/*************************************

        pid configurations

*************************************/

/*configure meanings：
    ki, kp, kd,
    integral's active zone (either inches or degrees),
    error's thredhold      (either inches or degrees),
    minSpeed               (in voltage),
    stop_num               (int_type)
*/

pidParams fwd_pid(5, 0.0, 10, 10, 0.1, fwd_minSpeed_with_stake * 12 / 8.0, 1), // fwd_pid(3.7, 0.05, 9, 3, 0.08, 25, 3)turn_pid(1.5, 0, 13, 15, 0.5, 16, 3)
    turn_pid(1.6, 0, 13, 15, 0.5, 20, 3),                                      // turn_pid(1.5, 0, 11.5, 15, 0.35, 10, 5)ft_minSpeed_with_staketurn_pid(5, 0.01, 30, 15, 0.5, 0, 3)
    cur_pid_2(3.2, 0.05, 1, 3, 1, 10, 15),                                     // 抢桩时候的参 cur_pid(3, 0.05, 0.05, 3, 1, 60, 15),   // 抢桩时候的参数  //
    cur_pid(1, 0.05, 0.05, 3, 1, 15, 15),                                      // 其他时候的参数
    straightline_pid(1, 0.00, 0.5, 0.5, 0.5, 0, 0),
    wheelmotor_pid(0.23, 0.01, 0.02, 50, 5, 0, 10),
    purepursuit_pid(1.5, 0.05, 0.15, 3, 1, 20, 15),
    pixel_turn_pid(0.2, 0, 0, 3, 1, 0, 15), // 空转15.75
    pixel_fwd_pid(0.4, 0, 0, 3, 1, 0, 15);

/*************************************

        Instance for position

*************************************/
Dif_Odom diff_odom(_leftMotors, _rightMotors, PI *r_motor * 2, r_motor, imu);
Enc_Odom enc_odom(_leftMotors, _rightMotors, r_wheel_encoder, r_motor, hOffset, vOffset, imu, encoder_rotation);
//
// gps correction
tjulib::GPS gps_(GPS_, gps_offset_x, gps_offset_y);
// odom(of 45 degree) strategy
// Odom odom(hOffset, vOffset, r_wheel_encoder, encoder_rotate_degree, encoderVertical, encoderHorizonal, imu);
// diff-odom strategy ----- diff_odom default
Context *PosTrack = new Context(&diff_odom);
// Context *PosTrack = new Context(&enc_odom);
//  vector for all position strategy
std::vector<Position *> _PositionStrategy = {&diff_odom};
// std::vector<Position *> _PositionStrategy = {&enc_odom};

/*************************************

        Instance for map

*************************************/

HighStakeMap map(PosTrack->position);

/*************************************

        Instance for control

*************************************/

// ====Declaration of PID parameters and PID controllers ====
pidControl curControl(&cur_pid);
pidControl fwdControl(&fwd_pid);
pidControl turnControl(&turn_pid);
pidControl straightlineControl(&straightline_pid);
pidControl motorControl(&wheelmotor_pid);
pidControl pixel_turn_Control(&pixel_turn_pid);
pidControl pixel_fwd_Control(&pixel_fwd_pid);
// ====Declaration of Path Planner and Controller ====
// Declaration of rrt planner
RRT rrtPlanner_short(map.obstacleList, -72, 72, 2, 25, 20000, 4);
RRT rrtPlanner_long(map.obstacleList, -72, 72, 3, 20, 20000, 12);
// Declaration of PurPursuit Controller
PurePursuit purepursuitControl(PosTrack->position);

// ====Declaration of Chassis Controller ====
// 底盘控制
Ordi_SmartChassis FDrive(_chassisMotors, &straightlineControl, PosTrack->position, r_motor, &curControl, &fwdControl, &turnControl, car_width, &purepursuitControl, &pixel_turn_Control, &pixel_fwd_Control);
// Oct_SmartChassis ODrive(_chassisMotors, &motorControl, PosTrack->position, r_motor, &curControl, &fwdControl, &turnControl, car_width, &purepursuitControl, &map, &rrtPlanner_short, &rrtPlanner_long);

/*********************************

    ring_detect Thread

 ***********************************/

enum COLORSET
{
    RED_COLOR,
    BLUE_COLOR,
    NONE
};

COLORSET pre_color = NONE;

int color_detect()
{
    RING_OpticalSensor.setLightPower(100);
    //   RING_OpticalSensor.objectDetectThreshold(1);
    while (1)
    {
        if (RING_OpticalSensor.isNearObject())
        {
            double hue_value = RING_OpticalSensor.hue();
            // printf("color hue_value: %lf\n", hue_value);
            if (hue_value < 90 || hue_value > 300)
            {
                pre_color = RED_COLOR;
                // printf("red\n");
                // printf("hue_value: %lf\n", hue_value);
            }
            else if (hue_value > 100 && hue_value < 250)
            {
                pre_color = BLUE_COLOR;
                // printf("blue\n");
                // printf("hue_value: %lf\n", hue_value);
            }
        }
        task::sleep(0);
    }
    return 0;
}

int Lidar_receiveTask()
{
    // 启用11号端口作为通用串行端口
    vexGenericSerialEnable(Serialport, 0);
    // 改变波特率，默认为230k
    vexGenericSerialBaudrate(Serialport, 115200);
    vexGenericSerialFlush(Serialport);
    // 该端口将保持为普通串行端口，直到主控断电为止
    this_thread::sleep_for(10);

    // 用于接收数据的缓冲器
    uint8_t rxbuf[1024] = {0};

    double a = 11.2511586;
    double b = 10.0799011;
    double new_x, new_y;
    double x, y;
    while (1)
    {
        int nRead = vexGenericSerialReceive(Serialport, rxbuf, sizeof(rxbuf));
        // printf("nRead: %d \n", nRead);
        if (nRead != 0)
        {
            // printf("nRead: %d \n", nRead);
            char tag0[10];
            char tag1[10];
            int ret = sscanf((const char *)rxbuf, "%s %lf %s %lf", tag0, &x, tag1, &y);
            if (ret == 4 && nRead > 110)
            {
                // printf("nRead: %d \n", nRead);
                // printf("origin:%s\n", rxbuf);
                tjulib::Point p(x, y);
                // transform_point(p);

                new_x = p.x + a * cos(imu.angle(deg) / 180 * PI) / 2 - b * sin(imu.angle(deg) / 180 * PI) / 2;
                new_y = p.y - a * sin(imu.angle(deg) / 180 * PI) / 2 - b * cos(imu.angle(deg) / 180 * PI) / 2;
                if (Lidar_detect_open == true)
                {
                    PosTrack->setPosition({new_x, new_y, imu.angle(deg)});
                    printf("in\n");
                }

                printf("origin(%lf, %lf)\n", p.x, p.y);
            }
        }

        this_thread::sleep_for(100); // 60
    }

    return (0);
}

double start_time = 0;
int Lidar_transmitTaks()
{
    vexGenericSerialEnable(Serialport, 0);
    // 改变波特率，默认为230k
    vexGenericSerialBaudrate(Serialport, 115200);
    vexGenericSerialFlush(Serialport);
    while (1)
    {
        double angle = imu.angle(deg) / 180.0 * M_PI;
        double time = imu.timestamp() - start_time;
        char msg[100] = "Imu";

        sprintf(msg, "Imu %.6lf %.6lf\t", angle, time);
        int msglen = strlen(msg);
        int msgCount = vexGenericSerialTransmit(Serialport, (uint8_t *)msg, msglen);
        this_thread::sleep_for(1); // 100
    }
}
static bool detect_open = true;
int ring_detect()
{
    RING_OpticalSensor.setLightPower(100);
    COLORSET CONDITION = NONE;
#ifndef RED
    CONDITION = RED_COLOR;
#else
    CONDITION = BLUE_COLOR;
#endif

    while (1)
    {

        if (RING_DistanceSensor.isObjectDetected())
        {
            double dist = RING_DistanceSensor.objectDistance(mm);
            if (dist < 40 && detect_open)
            {

                if (pre_color == CONDITION)
                {
                    wait(30, msec);
                    ring_convey_spin = false;
                    convey_belt.stop(brake);
                    wait(300, msec);
                    is_reverse = false;
                    ring_convey_spin = true;
                }
            }
        }
        task::sleep(0);
    }
    return 0;
}

static bool is_high_speed = true;
static bool stuck_open = false;

int convey_convey_controller()
{
    int speed = 100;
    while (1)
    {
        speed = is_high_speed ? 100 : 50;
        if (convey_beltMotorA.voltage() > 5 && convey_beltMotorA.velocity(pct) < 10 && stuck_open)
        {
            double init_pos = convey_belt.position(deg);
            convey_belt.spin(reverse, 100, pct);
            wait(200, msec);
        }
        if (ring_convey_spin)
        {
            if (is_reverse)
            {

                vexMotorVoltageSet(convey_beltMotorA.index(), -speed * 12700.0 / 100.0);
                vexMotorVoltageSet(convey_beltMotorB.index(), -speed * 12700.0 / 100.0);
            }
            else
            {
                vexMotorVoltageSet(convey_beltMotorA.index(), speed * 12700.0 / 100.0);
                vexMotorVoltageSet(convey_beltMotorB.index(), speed * 12700.0 / 100.0);
            }
        }
        else
        {

            convey_belt.spin(forward, 0, pct);
        }
        wait(4, msec);
    }
    return 0;
}

/***************************

      initial pos set

 **************************/
// PosTrack 定位线程，在这里选择定位策略
int PositionTrack()
{

    // _PositionStrategy has {&diff_odom, &odom}
    PosTrack = new Context(_PositionStrategy[0]);
    PosTrack->startPosition();
    return 0;
}
void Get_SmallCar_GPS(const char *message, const char *linkname, double nums)
{

    sscanf(message, "%lf,%lf", &gps_x_small, &gps_y_small);
    printf("%lf,%lf\n", gps_x_small, gps_y_small);

    Brain.Screen.print("successfully received\n");
}
int receivedTask()
{

    while (!AllianceLink.isLinked())
        this_thread::sleep_for(8);

    gps_x_small = 0;
    gps_y_small = 0;
    while (1)
    {
        AllianceLink.received(Get_SmallCar_GPS);
        task::sleep(20);
    }
    return 0;
}

int auto_pre()
{
    Arm2getring();
    wait(400, msec);
    ring_convey_spin = true;
    wait(300, msec);
    ring_convey_spin = false;
    lift_arm.spin(forward, 100, pct);
    wait(150, msec);
    lift_arm.stop(hold);
    ring_convey_spin = true;
    is_high_speed = false;
    while (1)
    {
        if (RING_OpticalSensor.isNearObject())
        {
            break;
        }
    }
    is_high_speed = true;
    ring_convey_spin = false;
    wait(800, msec);
    // roller_group.spin(reverse,100,pct);

    // wait(400,msec);
    return 0;
}

// Lidar更新线程
int Lidar_update()
{
    // int msgCount = 0;
    // 启动rx线程
    // pre_auton();
    printf("1\n");
    vex::thread rxThread(Lidar_receiveTask);
    printf("2\n");
    vex::thread txThread(Lidar_transmitTaks);
    printf("3\n");
    // 启用20号端口作为通用串行端口
    vexGenericSerialEnable(Serialport, 0);
    printf("4\n");
    // 改变波特率，默认为230k
    vexGenericSerialBaudrate(Serialport, 115200);
    printf("5\n");
    // 允许 vexos 重新配置该端口
    // 该端口将保持为普通串行端口，直到大脑断电。
    // this_thread::sleep_for(10);

    // uint8_t msg[] = {159,15,111};
    // char msg[1024] = "";
    // int msglen = strlen(msg);

    // while (1)
    // {
    //     // 发送消息
    //     // msgCount = vexGenericSerialTransmit(Serialport, (uint8_t *)msg, msglen);
    //     //
    //     Brain.Screen.setCursor(3, 2);
    //     Brain.Screen.print("Number sent %d", msgCount);

    //     // 允许其他任务的运行
    //     // 每隔100mS发送一次信息
    //     this_thread::sleep_for(100);
    // }
    return 0;
}

// GPS更新线程(是否启用GPS要在这里修改)
int GPS_update()
{

    timer time;
    time.clear();
    int flag = 1;
    imu.setHeading(GPS_.heading(deg), deg);
    while (1)
    {

        // imu.setHeading(GPS_.heading(deg), deg);

        gps_x = gps_.gpsX();
        gps_y = gps_.gpsY();
        gps_heading = GPS_.heading(deg);
        // 每2秒更新一下
        if ((fabs((int)time.time(msec) % 100 - 0) < 100) && !flag)
        {
            //  PosTrack->setPosition({gps_x, gps_y, GPS_.heading(deg) / 180 * 3.1415926535});
        }

        if ((time.time(msec) - 3000) <= 50 && flag)
        {
            //  imu.setHeading(GPS_.heading(deg), deg);
            //  imu.setRotation(GPS_.heading(deg), deg);
            // // // 第4秒的时候会更新一下坐标
            //  PosTrack->setPosition({gps_x, gps_y, GPS_.heading(deg) / 180 * 3.1415926535});

            printf("position initialization finish\n");

            flag = 0;
        }
        task::sleep(20);
    }
}

/***************************

    pre-autonomous run

 **************************/
// 设置初始位置、角度
#ifdef SKILL
double init_pos_x = -58; // -60
double init_pos_y = 0;
double init_angle = 90;
// double init_pos_x = 0; // -60
// double init_pos_y = 0;

// // 逆时针角度，范围在0 ~ 360°之间
// double init_angle = 0;

#else
// 初始位置，单位为inches
// RED_BONUS_AWP
#endif

#ifdef AUTO_RED_BONUS_AWP
double init_pos_x = -61.73;
double init_pos_y = -17.833;
double init_angle = 318;
#endif
// BLUE_BONUS_AWP
#ifdef AUTO_BLUE_BONUS_AWP
double init_pos_x = 61.73;
double init_pos_y = -13.833;
double init_angle = 48;
#endif
// RED_BONUS_FULL_STAKE
#ifdef AUTO_RED_BONUS_FULL_STAKE
double init_pos_x = -61.73;
double init_pos_y = -14.833;
double init_angle = 321;
#endif
// RED_BONUS_GRAB_STAKE
#ifdef AUTO_RED_BONUS_GRAB_STAKE
double init_pos_x = -53.5;
double init_pos_y = -27.5;
double init_angle = 90;
#endif
// RED_MINUS
#ifdef AUTO_RED_MINUS
// double init_pos_x = -61.73;
// double init_pos_y = -14.833;
// double init_angle = 321;

// double init_pos_x = 50.49;
// double init_pos_y = 62.31;
// double init_angle = 246.25;
#endif

#ifdef AUTO_BLUE_MINUS
// double init_pos_x = 50.49;
// double init_pos_y = 62.31;
// double init_angle = 246.25; // 246.25
double init_pos_x = 52;
double init_pos_y = 34;
double init_angle = 273.8; // 246.25
#endif

#ifdef RED_MINUS_ATTACK
double init_pos_x = -50;
double init_pos_y = 64;
double init_angle = 95;
#endif

#ifdef RED_MINUS_DEFENSE
double init_pos_x = -60;
double init_pos_y = 12;
double init_angle = 213.32;
#endif

#ifdef RED_MINUS_MID
double init_pos_x = -51;
double init_pos_y = 33;
double init_angle = 113;
#endif

#ifdef BLUE_MINUS_ATTACK
double init_pos_x = 52;
double init_pos_y = 24;
double init_angle = 286.5;
#endif

#ifdef BLUE_MINUS_DEFENSE
double init_pos_x = 60;
double init_pos_y = 12;
double init_angle = 141.9;
#endif

#ifdef BLUE_MINUS_MID
double init_pos_x = 54;
double init_pos_y = 36;
double init_angle = 270;
#endif

void pre_auton()
{
#ifdef RED
    is_red = true;
#else
    is_red = false;
#endif
    thread PosTrack_(PositionTrack);
/***********是否开启远程调试************/
#ifdef Remotedeubug
    thread Remotedebug(RemoteDubug);
#endif

/***********是否采用双雷达定位 **********/
#ifdef LIDAR
    bool lidar_flag = true;
#else
    bool lidar_flag = false;
#endif

    /***********imu、gps、distancesensor、vision等设备初始化************/
    FDrive.setBrakeType(coast);
    gas_head.state(100, pct);
    printf("pre-auton start\n");
    if (GPS_.installed())
    {
        GPS_.calibrate();
        while (GPS_.isCalibrating())
            task::sleep(8);
    }

    // 这里考虑到只使用imu而不使用gps的情况
    imu.calibrate();
    while (imu.isCalibrating())
    {
        task::sleep(8);
    }
    if (imu.installed())
    {
        // 设置初始位置
        printf("imu is installed\n");
        imu.setHeading(init_angle, deg);
        PosTrack->setPosition({init_pos_x, init_pos_y, init_angle});
    }
    else
    {
        printf("imu is not installed\n");
    }
    if (AV.installed())
    {
        printf("AV is installed\n");
        printf("2025/07/14\n");
        AV.modelDetection(true);
    }
    else
    {
        printf("AV is not installed\n");
    }

    int motor_cnt = 0;
    for (motor *m : _leftMotors)
    {
        if (m->installed())
        {
            motor_cnt++;
            std::cout << m->index() << std::endl;
        }
    }
    for (motor *m : _rightMotors)
    {
        if (m->installed())
        {
            motor_cnt++;
            std::cout << m->index() << std::endl;
        }
    }
    printf("motor cnt: %d\n", motor_cnt);
    // if (motor_cnt != 10)
    // {
    //     FDrive.VRUN(50, -50);
    //     wait(5000, msec);
    // }

    printf("lidar flag: %d", lidar_flag);
    if (lidar_flag)
    {
        printf("in");
        timer my_clock;
        vexGenericSerialEnable(Serialport, 0);
        // 改变波特率，默认为230k
        vexGenericSerialBaudrate(Serialport, 115200);
        start_time = my_clock.system();
        // start_time = imu.timestamp();
        printf("%d", start_time);
        char msg[1024];
        sprintf(msg, "%.6lf\t", start_time);
        int msglen = strlen(msg);
        for (int i = 0; i <= 2; i++)
        {
            int msgCount = vexGenericSerialTransmit(Serialport, (uint8_t *)msg, msglen);
            Brain.Screen.setCursor(3, 2);
            // Brain.Screen.print("Number sent %d", msgCount);
            // 允许其他任务的运行
            // 每隔100mS发送一次信息
            this_thread::sleep_for(50);
        }

        // uint8_t rxbuf[1024] = {0};
        // while(true)
        // {
        //     int nRead = vexGenericSerialReceive(Serialport, rxbuf, sizeof(rxbuf));
        //     for(int i=0;i<nRead;i++)
        //     {
        //     if(int(rxbuf[i])=='1'){return;}
        //     }
        // }
    }

    Lidar_detect_open = true;

    if (lidar_flag)
    {

        thread Lidar_update_(Lidar_update);
    }
    lift_arm.stop(hold);
    ring_convey_spin = false;
    // ArmRotationSensor.setPosition(0, deg);
    is_high_speed = true;
    // GPS更新线程
    printf("pre-auton finish\n");
    task::sleep(300);
    // thread print_motor_state_(print_motor_state);
}

void print_pos()
{
    printf("x = %lf, y = %lf, angle = %lf\n", PosTrack->position->globalPoint.x, PosTrack->position->globalPoint.y, imu.angle());
}

void dragon_head()
{
    gas_up.state(100, pct);
}

thread color_detect_(color_detect);
thread ring_detect_(ring_detect);
thread convey_convey_controller_(convey_convey_controller);
thread receive(receivedTask);
thread dragon_head_(dragon_head);

void re_postrack(Point tar_pos)
{
    double newx;
    double newy;
    double newangle;
    double oldx = tar_pos.x;
    double oldy = tar_pos.y;
    double oldangle = imu.angle() / 360.0 * 2.0 * 3.1415926;

    newx = oldx - re_pos_dis * sin(oldangle);
    newy = oldy - re_pos_dis * cos(oldangle);

    printf("ori_x = %lf, ori_y = %lf, oldangle = %lf\n, newx= %lf, newy = %lf\n", PosTrack->position->globalPoint.x, PosTrack->position->globalPoint.y, imu.angle(), newx, newy);
    PosTrack->setPosition({newx, newy, oldangle});
}

/*********************************

    Dual-Communication Thread

 ***********************************/
static int received_flag = 0;

/***************************

      autonomous run

 **************************/

void wait_for_press()
{
    while (1)
    {
        if (Controller1.ButtonUp.pressing())
        {
            break;
        }
    }
}

void lift_arm_reset()
{
    lift_arm.spin(reverse, 100, pct);
    wait(800, msec);

    // 恢复机械臂后开始传送带
    ring_convey_spin = true;
}

void clear_corner_ring()
{
    ring_convey_spin = true;
    is_reverse = false;
    roller_group.spin(reverse, 100, pct);
    gas_head.state(0, pct);
    FDrive.moveInches(30, 40, 2000, 1); // 40
    gas_head.state(100, pct);
    roller_group.spin(forward, 100, pct);
    task::sleep(500);
    FDrive.moveInches(4, 40, 1000, 0);

    for (int i = 0; i < 4; i++)
    {
        FDrive.moveInches(10, 70, 1000, 1);
        task::sleep(300);
        FDrive.moveInches(4, 40, 1000, 0);
    }
}

int half_in_convey()
{
    timer mytime;
    mytime.clear();
    is_high_speed = false;
    while (1)
    {
        if (mytime.time() > 3000)
        {
            break;
        }
        ring_convey_spin = true;
        is_reverse = false;
        if (RING_OpticalSensor.isNearObject())
        {
            ring_convey_spin = false;
            roller_group.spin(reverse, 100, pct);
            break;
        }
    }
    is_high_speed = true;

    return 0;
}

int Arm2degreeWrapper(void *arg)
{
    double angle = *static_cast<double *>(arg);
    delete static_cast<double *>(arg);
    return Arm2degree(angle);
}

void autonomous()
{
    timer mytime;
    mytime.clear();
    /******************************************* */
    int mode;
    bool minus_stake = false;
    bool middle_stake = false;
    Lidar_detect_open = false;
    FDrive.setStop(brake);
    Point minus_pos(0, 0);
    printf("init_pos\n");
    print_pos();

#ifdef RED_MINUS_ATTACK
    mode = RED_minus_attack;
#endif

#ifdef RED_MINUS_DEFENSE
    mode = RED_minus_defense;
#endif

#ifdef RED_MINUS_MID
    mode = RED_minus_mid;
#endif

#ifdef BLUE_MINUS_ATTACK
    mode = BLUE_minus_attack;
#endif

#ifdef BLUE_MINUS_DEFENSE
    mode = BLUE_minus_defense;
#endif

#ifdef BLUE_MINUS_MID
    mode = BLUE_minus_mid;
#endif

    if (mode == RED_minus_attack)
    {

        /*********************抢庄**********************/
        gas_pull.state(100, pct);
        FDrive.moveInches_wopid(38, 100, 750, 7, 1, 1);
        gas_hold.state(100, pct);
        FDrive.VRUN(0, 0);
        printf("After catch the stake\n");
        print_pos();
        wait(900, msec);

        FDrive.moveInches_wopid(20, 80, 1000, 5, 1, 0);
        gas_hold.state(0, pct);
        FDrive.simpleMove(100, 0.2);
        FDrive.simpleMove(-100, 0.4);
        wait(200, msec);
        gas_pull.state(0, pct);
        wait(800, msec);

        /*********************夹取**********************/
        FDrive.turnToAngle(180 + imu.angle(deg), 70, 2000, 1);
        FDrive.moveInches(20, 60, 2000, 0);
        // FDrive.moveInches_wopid(30, 30, 2000, 5,1,0);
        FDrive.simpleMove(-30, 0.6);
        gas_hold.state(100, pct);
        wait(800, msec);

        /*********************吸球（-24，48）**********************/
        FDrive.turnToTarget({-24, 48}, 70, 1500, 1, 1);
        gas_head.state(0, pct);
        ring_convey_spin = true;
        roller_group.spin(forward, 100, pct);
        FDrive.moveInches(20, 40, 2000, 1);
        FDrive.moveInches(5, 40, 1000, 0);
        gas_head.state(100, pct); // 翘头落下
        wait(1000, msec);

        /*******************吸球（-48，48）************************/
        FDrive.turnToAngle(270, 80, 2000, 1);
        FDrive.moveInches(30, 50, 2000, 1);

        /********************* 转向清角 **********************/
        FDrive.turnToAngle(315, 70, 2000, 1);
        clear_corner_ring();

        /*********************** (选择) *************************/

        // a.) 挂塔
        ring_convey_spin = false;
        FDrive.turnToAngle(135, 70, 2000, 1);
        gas_lift.state(100, pct);
        FDrive.moveInches(68, 90, 3000, 1);
        gas_lift.state(0, pct);
    }

    if (mode == RED_minus_defense)
    {

        /*********************** 联队 *********************/
        lift_arm.spin(forward, 90, pct);
        wait(600, msec);
        lift_arm.stop(coast);

        // lift_arm.spin(reverse, 100, pct);
        // wait(500, msec);
        // lift_arm.stop(coast);

        /***********************后退+转向+夹桩 *********************/
        FDrive.moveInches(26, 80, 2000, 0);
        FDrive.turnToAngle(0, 70, 2000, 1);
        FDrive.moveInches(40, 70, 2000, 0);
        FDrive.simpleMove(-30, 0.4);
        gas_hold.state(100, pct);
        wait(500, msec);

        /***********************环（-60，0）************************/
        FDrive.turnToTarget({-54, 0}, 70, 2000, 1, 1);
        ring_convey_spin = true;
        roller_group.spin(forward, 100, pct);
        FDrive.moveInches(10, 50, 1500, 1);

        /***********************环（-48，48）收臂************************/
        FDrive.turnToAngle(0, 70, 1000, 1);
        lift_arm.spin(reverse, 70, pct);
        FDrive.moveInches(42, 80, 2500, 1);
        FDrive.moveInches(15, 50, 2000, 1);
        lift_arm.stop(coast);

        /***********************环（-24,48）****************************/
        FDrive.turnToAngle(90, 70, 1500, 1);
        gas_head.state(0, pct);
        FDrive.moveInches(24, 60, 2000, 1);
        gas_head.state(100, pct);
        wait(500, msec);
        FDrive.moveInches(24, 40, 2000, 0);

        /*************************清角**************************/
        FDrive.turnToAngle(315, 70, 2000, 1);
        clear_corner_ring();

        /*********************** (选择) *************************/

        // a.) 挂塔
        ring_convey_spin = false;
        FDrive.turnToAngle(135, 70, 2000, 1);
        gas_lift.state(100, pct);
        FDrive.moveInches(68, 90, 3000, 1);
        gas_lift.state(0, pct);
    }

    if (mode == RED_minus_mid)
    {
        /*********************抢庄**********************/
        gas_pull.state(100, pct);
        FDrive.moveInches_wopid(43, 100, 800, 7, 1, 1);
        gas_hold.state(100, pct);
        FDrive.VRUN(0, 0);
        printf("After catch the stake\n");
        print_pos();
        wait(900, msec);

        FDrive.moveInches_wopid(43, 80, 2000, 5, 1, 0);
        gas_hold.state(0, pct);
        FDrive.simpleMove(100, 0.2);
        FDrive.simpleMove(-100, 0.4);
        wait(200, msec);
        gas_pull.state(0, pct);
        wait(800, msec);

        /*********************夹取**********************/
        // FDrive.pixel_trun_move_color(AV, 40, 30, 1500, AIgreen, 1);
        // FDrive.turncenter_color(AV, 30, 1500, AIgreen, 1);
        FDrive.turnToAngle(180 + imu.angle(deg), 70, 2000, 1);
        FDrive.moveInches(15, 60, 2000, 0);
        // FDrive.moveInches_wopid(30, 30, 2000, 5,1,0);
        FDrive.simpleMove(-30, 0.6);
        gas_hold.state(100, pct);
        wait(800, msec);

        /*********************球（-48,48）***************/
        ring_convey_spin = true;
        roller_group.spin(forward, 100, pct);
        FDrive.turnToTarget({-48, 48}, 70, 1500, 1);
        FDrive.moveInches(38, 50, 2000, 1);

        /***********************环（-24,48）****************************/
        FDrive.turnToAngle(90, 70, 1500, 1);
        gas_head.state(0, pct);
        FDrive.moveInches(24, 60, 2000, 1);
        gas_head.state(100, pct);
        wait(500, msec);
        FDrive.moveInches(30, 40, 2000, 0);

        /*************************清角**************************/
        FDrive.turnToAngle(315, 70, 2000, 1);
        clear_corner_ring();

        /*********************** (选择) *************************/

        // a.) 直挂塔
        // ring_convey_spin = false;
        // FDrive.turnToAngle(135, 70, 2000, 1);
        // gas_lift.state(100, pct);
        // FDrive.moveInches(68, 90, 3000, 1);
        // gas_lift.state(0, pct);

        // b.) 曲线挂塔
        ring_convey_spin = false;
        FDrive.turnToAngle(120, 70, 2000, 1);
        PosTrack->setPosition({-64, 64, imu.angle(deg)});
        gas_lift.state(100, pct);
        FDrive.BmrMoveToPose(PosTrack, {-12, 12, 135}, 60, 3000, 0.5, 5, 1, 1);
        gas_lift.state(0, pct);
    }

    if (mode == BLUE_minus_attack)
    {
        /*********************抢庄**********************/
        gas_pull.state(100, pct);
        FDrive.moveInches_wopid(45, 100, 750, 7, 1, 1);
        gas_hold.state(100, pct);
        FDrive.VRUN(0, 0);
        printf("After catch the stake\n");
        print_pos();
        wait(900, msec);

        FDrive.moveInches_wopid(25, 80, 1000, 5, 1, 0);
        gas_hold.state(0, pct);
        FDrive.simpleMove(100, 0.2);
        FDrive.simpleMove(-100, 0.4);
        wait(200, msec);
        gas_pull.state(0, pct);
        wait(800, msec);

        /*********************夹取**********************/
        FDrive.turnToAngle(180 + imu.angle(deg), 70, 2000, 1);
        FDrive.moveInches(20, 60, 2000, 0);
        // FDrive.moveInches_wopid(30, 30, 2000, 5,1,0);
        FDrive.simpleMove(-30, 0.6);
        gas_hold.state(100, pct);
        wait(800, msec);

        /*********************吸球（24，48）**********************/
        FDrive.turnToTarget({24, 48}, 70, 1500, 1, 1);
        gas_head.state(0, pct);
        ring_convey_spin = true;
        roller_group.spin(forward, 100, pct);
        FDrive.moveInches(20, 40, 2000, 1);
        FDrive.moveInches(5, 40, 1000, 0);
        gas_head.state(100, pct); // 翘头落下
        wait(1000, msec);

        /*******************吸球（48，48）************************/
        FDrive.turnToAngle(90, 80, 2000, 1);
        FDrive.moveInches(30, 50, 2000, 1);

        /********************* 转向清角 **********************/
        FDrive.turnToAngle(45, 70, 2000, 1);
        clear_corner_ring();

        /*********************** (选择) *************************/

        // a.) 直挂塔
        // ring_convey_spin = false;
        // FDrive.turnToAngle(135, 70, 2000, 1);
        // gas_lift.state(100, pct);
        // FDrive.moveInches(68, 90, 3000, 1);
        // gas_lift.state(0, pct);

        // b.) 曲线挂塔
        ring_convey_spin = false;
        FDrive.turnToAngle(210, 70, 2000, 1);
        PosTrack->setPosition({64, 64, imu.angle(deg)});
        gas_lift.state(100, pct);
        FDrive.BmrMoveToPose(PosTrack, {12, 12, 225}, 60, 3000, 0.5, 10, 1, 1);
        gas_lift.state(0, pct);
    }

    if (mode == BLUE_minus_defense)
    {

        /*********************** 联队 *********************/
        lift_arm.spin(forward, 90, pct);
        wait(600, msec);
        lift_arm.stop(coast);

        // lift_arm.spin(reverse, 100, pct);
        // wait(500, msec);
        // lift_arm.stop(coast);

        /***********************后退+转向+夹桩 *********************/
        FDrive.moveInches(22, 80, 2000, 0);
        FDrive.turnToAngle(0, 70, 2000, 1);
        FDrive.moveInches(35, 70, 2000, 0);
        FDrive.simpleMove(-30, 0.4);
        gas_hold.state(100, pct);
        wait(500, msec);

        /***********************环（-60，0）************************/
        FDrive.turnToTarget({54, 0}, 70, 2000, 1, 1);
        ring_convey_spin = true;
        roller_group.spin(forward, 100, pct);
        FDrive.moveInches(10, 50, 1500, 1);
        FDrive.moveInches(5, 70, 1000, 0);

        /***********************环（-48，48）收臂************************/
        FDrive.turnToAngle(0, 70, 1000, 1);
        lift_arm.spin(reverse, 70, pct);
        FDrive.moveInches(42, 80, 2500, 1);
        FDrive.moveInches(15, 50, 2000, 1);
        lift_arm.stop(coast);

        /***********************环（-24,48）****************************/
        FDrive.turnToAngle(270, 70, 1500, 1);
        gas_head.state(0, pct);
        FDrive.moveInches(24, 60, 2000, 1);
        gas_head.state(100, pct);
        wait(300, msec);
        FDrive.moveInches(24, 40, 2500, 0);

        /*************************清角**************************/
        FDrive.turnToAngle(45, 70, 2000, 1);
        clear_corner_ring();

        /*********************** (选择) *************************/

        // a.) 直挂塔
        // ring_convey_spin = false;
        // FDrive.turnToAngle(135, 70, 2000, 1);
        // gas_lift.state(100, pct);
        // FDrive.moveInches(68, 90, 3000, 1);
        // gas_lift.state(0, pct);

        // b.) 曲线挂塔
        ring_convey_spin = false;
        FDrive.turnToAngle(210, 70, 2000, 1);
        PosTrack->setPosition({64, 64, imu.angle(deg)});
        gas_lift.state(100, pct);
        FDrive.BmrMoveToPose(PosTrack, {12, 12, 225}, 60, 3000, 0.5, 10, 1, 1);
        gas_lift.state(0, pct);
    }

    if (mode == BLUE_minus_mid)
    {

        // That's what I can not do.

        // /*********************抢庄**********************/
        // gas_pull.state(100, pct);
        // // FDrive.moveInches_wopid(48,100,800,7,1,1);
        // FDrive.BmrMoveToPose(PosTrack, {12, 12, 200}, 100, 3000, 0.5, 10, 1, 1);
        // gas_hold.state(100, pct);
        // FDrive.VRUN(0, 0);
        // printf("After catch the stake\n");
        // print_pos();
        // wait(900,msec);

        // FDrive.moveInches_wopid(43,80,2000,5,1,0);
        // gas_hold.state(0, pct);
        // FDrive.simpleMove(100,0.2);
        // FDrive.simpleMove(-100, 0.4);
        // wait(200,msec);
        // gas_pull.state(0, pct);
        // wait(800, msec);
    }

    printf("auto_time = %.2lf\n", mytime.time(sec));
}

#define stage1

void skillautonoumous()
{
    timer mytime;
    mytime.clear();

    // FDrive.turnToAngle(180, 70, 2000, 1);
    // return;
    // 一：打联队桩
    roller_group.spin(forward, 100, pct);
    FDrive.moveInches(10, 70, 800, 1);
    task::sleep(200);
    FDrive.moveInches(14.5, 70, 800, 0);
    roller_group.stop(hold);
    FDrive.simpleMove(20, 0.01);
    ring_convey_spin = true;
    task::sleep(1000);

    /**************** checkpoint ****************/
    // FDrive.moveInches(10, 70, 800, 1);
    // return;
    /********************************************/

    // 二：持桩
    ring_convey_spin = false; // 做准备吃半环
    FDrive.moveInches(10, 70, 800, 1);
    FDrive.turnToTarget({-25, -48}, 70, 2500, 1, 0);
    FDrive.moveInches(40, 70, 2000, 0);
    FDrive.moveInches(14.3, 30, 1000, 0);
    gas_hold.state(100, pct);
    task::sleep(200);

    // 三：转向，走直线吃环
    roller_group.spin(forward, 100, pct);
    ring_convey_spin = true;
    FDrive.turnToAngle(90, 70, 2000, 1);
    // FDrive.moveInches(78, 50, 10000, 1);
    FDrive.moveInches(24, 50, 2000, 1);
    FDrive.moveInches(24, 50, 2000, 1);
    FDrive.moveInches(30, 50, 2000, 1);

    // FDrive.moveInches(74, 40, 5000, 1);
    task::sleep(600);

    // 四：转向角，清理角环
    // 吃第一个环
    FDrive.turnToAngle(135, 70, 1000, 1);
    roller_group.spin(reverse, 100, pct);
    FDrive.moveInches(35, 90, 1000, 1);
    roller_group.spin(forward, 100, pct);
    task::sleep(200);
    FDrive.moveInches(10, 70, 1000, 0);

    // 放桩到角落
    FDrive.turnToAngle(315, 70, 1000, 1);
    ring_convey_spin = false;
    gas_hold.state(0, pct);
    FDrive.moveInches(5, 70, 1000, 1);
    FDrive.moveInches(20, 100, 1000, 0);
    task::sleep(200);
    FDrive.moveInches(10, 40, 1000, 1);

    // FDrive.moveInches(20, 70, 1000, 1);
    // FDrive.turnToAngle(135, 70, 1000, 1);
    // FDrive.moveInches(30, 70, 1000, 1);
    // FDrive.moveInches(20, 70, 1000, 0);

    // 五：吃第二个桩
    FDrive.turnToAngle(315, 70, 1200, 1);
    FDrive.moveInches(15, 70, 1000, 1);
    ring_convey_spin = false;
    FDrive.turnToAngle(135, 70, 1200, 1);
    FDrive.moveInches(50, 50, 3000, 0);
    gas_hold.state(100, pct);
    task::sleep(200);

    // 六：转向，走直线吃环，一路冲到对面
    FDrive.turnToAngle(315, 70, 2000, 1);
    ring_convey_spin = true;
    // FDrive.moveInches(20, 70, 2000, 1); // 20
    FDrive.moveInches(10, 70, 2000, 1);
    task::sleep(300); // 800

    // 出塔
    FDrive.moveInches(35, 70, 2000, 1);
    ring_convey_spin = true;
    // FDrive.moveInches(80, 70, 2500, 1);
    FDrive.moveInches(24, 50, 2000, 1);
    FDrive.turnToAngle(305, 70, 2000, 1);
    FDrive.moveInches(24, 50, 2000, 1);
    FDrive.moveInches(24, 50, 2000, 1);
    // FDrive.moveInches(24, 50, 2000, 1);

    // 七：转向，把桩放角落里
    FDrive.moveInches(10, 70, 2000, 0);
    FDrive.turnToAngle(135, 70, 2000, 1);
    ring_convey_spin = false;
    gas_hold.state(0, pct);
    FDrive.moveInches(20, 70, 1000, 0);

    // 八：吃第三个桩
    FDrive.moveInches(11.5, 70, 2000, 1);
    FDrive.turnToAngle(270, 70, 2000, 1);
    FDrive.moveInches(31, 30, 2000, 0);
    gas_hold.state(100, pct);
    task::sleep(200);

    // 九：转向，走直线吃环，一路冲到对面
    FDrive.turnToAngle(85, 70, 4000, 1);
    printf("here!\n");
    // FDrive.moveInches(65, 40, 3500, 1); // 70
    ring_convey_spin = true;
    FDrive.moveInches(24, 50, 2000, 1);
    FDrive.moveInches(24, 50, 2000, 1);
    FDrive.turnToAngle(90, 70, 2000, 1);
    FDrive.moveInches(24, 50, 2000, 1);
    task::sleep(400);

    // FDrive.moveInches(74, 40, 5000, 1
    // task::sleep(400);

    // 十：转向，吃角落的环
    // FDrive.turnToAngle(45, 70, 2000, 1);
    // FDrive.moveInches(25, 90, 1000, 1);
    // task::sleep(500);
    // FDrive.moveInches(10, 70, 1000, 0);
    // // 循环两次吃环
    // FDrive.moveInches(10, 90, 1000, 1);
    // task::sleep(500);
    // FDrive.moveInches(10, 70, 1000, 0);

    // 吃角

    FDrive.turnToAngle(40, 70, 1000, 1);
    gas_hold.state(100, pct);
    task::sleep(300);
    roller_group.spin(reverse, 100, pct);
    FDrive.moveInches(35, 90, 1200, 1);
    roller_group.spin(forward, 100, pct);
    ring_convey_spin = true;
    task::sleep(200);
    FDrive.moveInches(10, 70, 1000, 0);

    // 放桩到角落
    FDrive.turnToAngle(225, 70, 1000, 1);
    ring_convey_spin = false;
    gas_hold.state(0, pct);
    FDrive.moveInches(5, 70, 1000, 1);
    FDrive.moveInches(20, 100, 1000, 0);
    task::sleep(200);
    FDrive.moveInches(10, 40, 1000, 1);
    // FDrive.moveInches(20, 80, 1000, 1);
    // FDrive.turnToAngle(45, 70, 1000, 1);
    // FDrive.moveInches(30, 70, 1000, 1);
    // FDrive.moveInches(20, 70, 1000, 0);

    // 十一：吃第四个桩
    FDrive.turnToAngle(216, 70, 1200, 1);
    FDrive.moveInches(30, 70, 1000, 1);
    FDrive.moveInches(10, 70, 1000, 0);
    FDrive.turnToAngle(45, 70, 1200, 1);
    ring_convey_spin = false;
    FDrive.moveInches(45, 30, 1500, 0);
    gas_hold.state(100, pct);
    task::sleep(200);

    // 十二：转向，走直线吃环，一路冲到对面
    ring_convey_spin = true;
    FDrive.turnToAngle(217, 70, 2000, 1);
    FDrive.moveInches(70, 70, 2500, 1);
    // 出塔
    FDrive.turnToAngle(225, 70, 2000, 1);
    FDrive.moveInches(50, 70, 2000, 1);
    FDrive.turnToAngle(45, 70, 2000, 1);
    gas_hold.state(0, pct);
    FDrive.moveInches(10, 70, 1000, 0);
    FDrive.moveInches(20, 70, 1000, 1);

    // 挂
    FDrive.turnToAngle(40, 70, 1000, 1);
    gas_lift.state(100, pct);
    FDrive.moveInches(60, 70, 1000, 1);
    gas_lift.state(0, pct);

    // 十三：吃第五个桩
    // ring_convey_spin = false;
    // FDrive.turnToAngle(90, 70, 1000, 1);
    // FDrive.moveInches(90, 100, 3000, 1);
    // FDrive.turnToAngle(0, 70, 1000, 1);
    // gas_head.state(100, pct);
    // FDrive.moveInches(30, 100, 1500, 1);
    // wait(100, msec);
    // gas_head.state(0, pct);
    // wait(1000, msec);
    // FDrive.turnToAngle(180, 70, 1000, 1);
    // FDrive.moveInches(40, 30, 1500, 0);
    // gas_hold.state(100, pct);
    // ring_convey_spin = true;

    printf("auto_time = %.2lf\n", mytime.time(sec));
}

void testcontrol()
{
    ring_convey_spin = true;
    gas_hold.state(100, pct);
    task::sleep(300);
    roller_group.spin(reverse, 100, pct);
    FDrive.moveInches(35, 90, 1000, 1);
    roller_group.spin(forward, 100, pct);
    task::sleep(200);
    FDrive.moveInches(10, 70, 1000, 0);

    // 放桩到角落
    FDrive.turnToAngle(270, 70, 1000, 1);
    ring_convey_spin = false;
    gas_hold.state(0, pct);
    FDrive.moveInches(5, 70, 1000, 1);
    FDrive.moveInches(20, 100, 1000, 0);
    task::sleep(200);
    FDrive.moveInches(10, 40, 1000, 1);
}
/***************************

      usercontrol run

 **************************/
void test()
{
    static bool status_hold = false;
    if (!status_hold)
    {
        gas_hold.state(100, pct);
    }
    else
    {
        gas_hold.state(0, pct);
    }
    status_hold = !status_hold;
}

void usercontrol()
{

    Controller1.ButtonL1.pressed([]()
                                 { 
                                    lift_arm.spin(forward, 100, pct); 
                                    wait(10,msec); });
    Controller1.ButtonL1.released([]()
                                  {                              
                                    lift_arm.spin(forward, 0, pct); 
                                    lift_arm.stop(hold);
                                    wait(10,msec); });

    Controller1.ButtonL2.pressed([]()
                                 { lift_arm.spin(reverse, 100, pct); });
    Controller1.ButtonL2.released([]()
                                  {
                                      lift_arm.spin(forward, 0, pct);
                                      // lift_arm.stop(hold);
                                  });

    Controller1.ButtonY.pressed([]()
                                {
                                    stuck_open = false;
                                     thread liftring(Arm2getring); });
    Controller1.ButtonRight.pressed([]()
                                    { 
                                    FDrive.hat_color_edge(AV,40,20,1500,AIred,0,0);
                                    lift_arm.spin(forward, 100, pct);
                                    wait(800, msec);
                                    lift_arm.spin(forward, 0, pct);
                                    lift_arm.spin(reverse, 100, pct);
                                    wait(800, msec); });

    bool status_all_forward = false;
    bool status_all_reverse = false;
    bool status_hold = false;
    bool status_head = false;
    bool status_lift = false;
    bool status_pull = false;

    static bool buttonBpressed = false;
    static bool buttonApressed = false;
    static bool buttonR1pressed = false;
    static bool buttonR2pressed = false;
    static bool buttonDownpressed = false;
    static bool buttonLeftpressed = false;

    while (true)
    {
        FDrive.ManualDrive_nonPID();

        if (Controller1.ButtonB.pressing())
        {
            if (buttonBpressed)
            {
            }
            else
            {
                buttonBpressed = true;
                if (!status_hold)
                {
                    gas_hold.state(100, pct);
                }
                else
                {
                    gas_hold.state(0, pct);
                }
                status_hold = !status_hold; // 切换状态
            }
        }
        else
        {
            buttonBpressed = false;
        }

        if (Controller1.ButtonA.pressing())
        {
            if (buttonApressed)
            {
            }
            else
            {
                buttonApressed = true;
                if (!status_head)
                {
                    gas_head.state(100, pct);
                }
                else
                {
                    gas_head.state(0, pct);
                }
                status_head = !status_head; // 切换状态
            }
        }
        else
        {
            buttonApressed = false;
        }

        if (Controller1.ButtonR1.pressing())
        {
            if (buttonR1pressed)
            {
            }
            else
            {
                buttonR1pressed = true;
                status_all_reverse = false;
                if (!status_all_forward)
                {
                    manual = true;
                    ring_convey_spin = true;
                    reinforce_stop = false;
                    roller_group.spin(forward, 100, pct);
                    is_reverse = false;
                }
                else
                {
                    manual = true;
                    reinforce_stop = true;
                    ring_convey_spin = false;
                    roller_group.spin(forward, 0, pct); // 停止电机旋转
                    is_reverse = false;
                }
                status_all_forward = !status_all_forward;
            }
        }
        else
        {
            buttonR1pressed = false;
        }

        if (Controller1.ButtonR2.pressing())
        {
            if (buttonR2pressed)
            {
            }
            else
            {
                buttonR2pressed = true;
                status_all_forward = false;
                if (!status_all_reverse)
                {
                    manual = true;
                    ring_convey_spin = true;
                    reinforce_stop = false;
                    roller_group.spin(reverse, 100, pct);
                    is_reverse = true;
                }
                else
                {
                    manual = true;
                    reinforce_stop = true;
                    ring_convey_spin = false;
                    roller_group.spin(reverse, 0, pct); // 停止电机旋转
                    // convey_belt.spin(reverse,0,pct);
                    is_reverse = true;
                }
                status_all_reverse = !status_all_reverse;
            }
        }
        else
        {
            buttonR2pressed = false;
        }

        if (Controller1.ButtonDown.pressing())
        {
            if (buttonDownpressed)
            {
            }
            else
            {
                buttonDownpressed = true;
                if (!status_lift)
                {
                    gas_lift.state(100, pct);
                }
                else
                {
                    gas_lift.state(0, pct);
                }
                status_lift = !status_lift; // 切换状态
            }
        }
        else
        {
            buttonDownpressed = false;
        }

        if (Controller1.ButtonLeft.pressing())
        {
            if (buttonLeftpressed)
            {
            }
            else
            {
                buttonLeftpressed = true;
                if (!status_pull)
                {
                    gas_pull.state(100, pct);
                }
                else
                {
                    gas_pull.state(0, pct);
                }
                status_pull = !status_pull; // 切换状态
            }
        }
        else
        {
            buttonLeftpressed = false;
        }

        if (Controller1.ButtonX.pressing())
        {
            // autonomous();
            skillautonoumous();
            // testcontrol();
        }
    }
}

int main()
{

#ifdef SKILL
    Competition.autonomous(skillautonoumous);
#else
    Competition.autonomous(autonomous);

#endif
    Competition.drivercontrol(usercontrol);
    pre_auton();

    return 0;
}
