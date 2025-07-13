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

/*---------------  模式选择  ---------------*/
// 如果进行技能赛就def，否则注释，进行自动
// #define SKILL
// 如果用里程计就def，否则注释，用雷达
#define ODOM

enum mode {
    skill,
    red_without_allian,
    red_first_allian,
    blue_first_allian
};

// 如果要开启远程调试就def，否则就注释
// #define RED_WITHOUT_ALLIAN
// # define RED_FIRST_ALLIAN
# define BLUE_FIRST_ALLIAN
// 定义自动类型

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

#ifdef RED_WITHOUT_ALLIAN
#define RED
#endif
#ifdef RED_FIRST_ALLIAN
#define RED
#endif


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

pidParams fwd_pid(5, 0.0, 10, 10, 0.1, fwd_minSpeed_with_stake * 12 / 8.0, 1), // fwd_pid(3.7, 0.05, 9, 3, 0.08, 25, 3)
    turn_pid(1.5, 0.01, 13, 15, 0.5, ft_minSpeed_with_stake, 3),               // turn_pid(1.5, 0, 11.5, 15, 0.35, 10, 5)ft_minSpeed_with_stake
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

Rota_Odom rota_odom(horizon_r, vertical_r, horizon_offset, vertical_offset, imu, vertical_encoder, horizon_encoder);
// gps correction
tjulib::GPS gps_(GPS_, gps_offset_x, gps_offset_y);
// odom(of 45 degree) strategy
// Odom odom(hOffset, vOffset, r_wheel_encoder, encoder_rotate_degree, encoderVertical, encoderHorizonal, imu);
// diff-odom strategy ----- diff_odom default
// Context *PosTrack = new Context(&diff_odom);
// Context *PosTrack = new Context(&enc_odom);
Context *PosTrack = new Context(&rota_odom);
// vector for all position strategy
// std::vector<Position *> _PositionStrategy = {&diff_odom};
// std::vector<Position *> _PositionStrategy = {&enc_odom};
std::vector<Position *> _PositionStrategy = {&rota_odom};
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
/*
Ordi_SmartChassis(std::vector<std::vector<vex::motor*>*> &_chassisMotors, pidControl *_motorpidControl, Position*_position, const T _r_motor,
         pidControl *curpid, pidControl *fwdpid, pidControl *turnpid,T car_width, PurePursuit *ppcontrol,
         pidControl *pixel_turn_Control = NULL, pidControl *pixel_fwd_Control = NULL)*/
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

static bool roller_stuck_open = true; // 滚筒卡住开关

int roller_stuck()
{
    while (true)
    {
        if (rollerMotorA.voltage() > 5 && rollerMotorA.velocity(pct) < 10 && roller_stuck_open)
        {
            rollerMotorA.spin(reverse, 100, pct);
            wait(200, msec); // 等待200ms
            rollerMotorA.spin(forward, 100, pct);
        }
    }
    return 0;
}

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
            if (hue_value < 60 || hue_value > 320)
            {
                pre_color = RED_COLOR;
                // printf("red\n");
                // printf("hue_value: %lf\n", hue_value);
            }
            else if (hue_value > 160 && hue_value < 270)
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
                    // ring_convey_spin = true;
                    // is_reverse = false;
                    // wait(140, msec);
                    // is_reverse = true;
                    // wait(110, msec);
                    // is_reverse = false;
                    // wait(110, msec);

                    // ring_convey_spin = false;
                    // wait(300, msec);
                    // ring_convey_spin = true;

                    ring_convey_spin = true;
                    wait(190, msec);
                    ring_convey_spin = false;
                    convey_belt.stop(brake);
                    wait(350, msec);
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
        speed = is_high_speed ? 100 : 100;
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
                // vexMotorVoltageSet(convey_beltMotorA.index(), speed * 12700.0 / 100.0);
                // vexMotorVoltageSet(convey_beltMotorB.index(), speed * 12700.0 / 100.0);
                convey_belt.spin(forward, speed * 2, rpm);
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
// 初始位置，单位为inches
double init_pos_x = -60; // -60
double init_pos_y = 24;

// 逆时针角度，范围在0 ~ 360°之间
double init_angle = 270;
// double init_pos_x = 0; // -60
// double init_pos_y = 0;

// // 逆时针角度，范围在0 ~ 360°之间
// double init_angle = 0;

#else
// 初始位置，单位为inches
// RED_BONUS_AWP
#endif
#ifdef RED_WITHOUT_ALLIAN
double init_pos_x = -50;
double init_pos_y = 21;
double init_angle = 250; // 270
#endif

#ifdef RED_FIRST_ALLIAN
double init_pos_x = -57.78;
double init_pos_y = 13.81;
double init_angle = 213.22; // 270
#endif

#ifdef BLUE_FIRST_ALLIAN
double init_pos_x = 60;
double init_pos_y = 14.6;
double init_angle = 142.73; // 270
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
    vertical_encoder.resetPosition();
    horizon_encoder.resetPosition();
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
        printf("2025/04/19\n");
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
            motor_cnt++;
    }
    for (motor *m : _rightMotors)
    {
        if (m->installed())
            motor_cnt++;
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
    lift_arm.resetPosition();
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

thread roller_stuck_(roller_stuck);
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

void clear_corner_ring(double out_angle = 135)
{
    ring_convey_spin = true;
    is_reverse = false;
    roller_group.spin(forward, 100, pct);

    for (int i = 0; i < 5; i++)
    {
        // gas_head.state(100, pct);
        FDrive.moveInches(10, 80, 1000, 1);
        // gas_head.state(0, pct);
        FDrive.moveInches(7.5, 45, 1000, 0);
    }

    // FDrive.turnToAngle(out_angle, 65, 1500, 1);
    //  FDrive.moveInches(20, 100, 1000, 0);
    //  gas_hold.state(0, pct);
    //  FDrive.moveInches(20, 65, 1500, 1);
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

// int Arm2degreeWrapper(void *arg){
//     double angle = *static_cast<double*>(arg);
//     delete static_cast<double*>(arg);
//     return Arm2degree(angle);
// }

void autonomous()
{
    timer mytime;
    mytime.clear();
    /******************************************* */
    int mode;

#ifdef RED_WITHOUT_ALLIAN
    mode = red_without_allian;
#endif
#ifdef RED_FIRST_ALLIAN
    mode = red_first_allian;
#endif
#ifdef BLUE_FIRST_ALLIAN
    mode = blue_first_allian;
#endif
    /***************************
     * RED_MINUS*
     ***************************/

    stuck_open = false;
    // FDrive.turnToAngle(180, 70, 10000);

    // FDrive.moveInches(24, 100, 5000, 1);

    // FDrive.RotMoveToTarget({-24, 24}, 30, 7000, 1, 0);
    // printf("RotMoveToTarget finish\n");

    // 0.7s 抢桩

    if (mode == red_without_allian){
        FDrive.VRUN(-100, -100);
        wait(650, msec);
        gas_pull.state(100, pct);
        wait(50, msec);
        FDrive.setStop(brake);
        wait(100, msec);
        FDrive.moveInches(24, 100, 1500, 1);
        printf("moveInches finish\n");

        // 起钩夹桩
        gas_pull.state(0, pct);
        wait(200, msec);
        FDrive.moveInches(30, 50, 2000, 0);
        wait(100, msec);
        gas_tail.set(true);
        wait(200, msec);
        // FDrive.BmrMoveToPose(PosTrack, {-60, 12, 225}, 60, 2000, 0.9, 5);

        // 吃环清角
        FDrive.moveInches(13, 100, 2000, 1);
        FDrive.MoveForRing({-48 - 2, 48 + 2}, 60, 80, 2000, 300, 1, 0);
        // FDrive.moveInches(10, 100, 500, 1);
        // FDrive.moveInches(10, 100, 500, 0);
        task::sleep(300);
        FDrive.turnToAngle(270, 70, 1000, 1);
        FDrive.moveInches(13, 100, 1000, 1);
        FDrive.turnToTarget({-72, 72}, 70, 1500, 0, 1);
        FDrive.moveInches(20, 100, 1000, 1);

        roller_group.spin(forward, 200, rpm);
        clear_corner_ring();
        // gas_headLift.set(true);

        FDrive.moveInches(20, 100, 1000, 0);
        FDrive.RotMoveToTarget({-27, 55}, 60, 2000, 1, 0);
        FDrive.MoveForRing({-27, 55}, 60, 60, 1000, 300, 1, 0);

        // // FDrive.RotMoveToTarget({-24, 48}, 60, 2000, 1, 0);
        // FDrive.turnToAngle(135, 70, 1000, 1);
        // FDrive.moveInches(12, 100, 1000, 1);
        // // FDrive.turnToTarget({-24, 48}, 60, 2000, 0, 1);
        // FDrive.turnToAngle(90, 70, 1000, 1);
        // FDrive.RotMoveToTarget({-30, 65}, 60, 2000, 1, 0);

        // FDrive.MoveForRing({-24, 48}, 60, 60, 1500, 300, 1, 0);
        gas_headLift.set(false);
        FDrive.turnToTarget({-24, 48}, 70, 1000, 0, 1);
        ring_convey_spin = true;
        is_reverse = true;
        wait(200, msec);
        is_reverse = false;
        FDrive.moveInches(10, 70, 1500, 1);
    }

    if (mode == red_first_allian){

        // 初始联队边桩
        lift_arm.spin(forward, 90, pct);
        wait(600, msec);
        lift_arm.stop(coast);
        // FDrive.moveInches(12, 70, 1500, 0);
        // lift_arm.spin(reverse, 70, pct);
        // wait(100, msec);
        lift_arm.spin(reverse, 100, pct);
        wait(500, msec);
        lift_arm.stop(coast);

        // 后退夹桩
        FDrive.RotMoveToTarget({-48, 24}, 60, 2000, 0, 0);

        FDrive.turnToTarget({-48, 0}, 70, 3000, 0, 0);
        FDrive.moveInches(36, 100, 1500, 0);
        lift_arm.resetPosition();
        
        gas_tail.set(true);
        wait(500, msec);

        // 回头吃联队桩下红环
        FDrive.turnToTarget({-60, 0}, 70, 1000, 1, 1);
        roller_group.spin(forward, 100, pct);
        // gas_headLift.set(true);
        ring_convey_spin = true;
        is_reverse = false;
        FDrive.moveInches(12, 60, 1500, 1);

        // 吃环（-24， 48）
        gas_headLift.set(true);
        FDrive.MoveForRing({-24, 48}, 1000, 70, 3000, 10, 1, 0);
        gas_headLift.set(false);
        wait(500, msec);
        FDrive.moveInches(10, 70, 1500, 0);
        FDrive.moveInches(5, 100, 1500, 1);

        // 吃环（-48， 48）
        FDrive.turnToTarget({-48, 48}, 70, 1000, 0, 1);
        // FDrive.moveInches(12, 70, 1500, 1);
        FDrive.RotMoveToTarget({-48, 48}, 60, 2000, 1, 0);

        // 清角
        FDrive.turnToAngle(270, 70, 1000, 1);
        FDrive.moveInches(13, 100, 1000, 1);
        FDrive.turnToTarget({-100, 100}, 70, 1500, 0, 1);
        FDrive.moveInches(20, 100, 1000, 1);
        clear_corner_ring();
    }

    if (mode == blue_first_allian){
        // 初始联队边桩
        lift_arm.spin(forward, 80, pct);
        wait(800, msec);
        lift_arm.stop(coast);
        lift_arm.spin(reverse, 100, pct);
        wait(500, msec);
        lift_arm.stop(coast);

        // 后退旋转夹桩
        FDrive.moveInches(20, 100, 1000,0);
        // FDrive.turnToTarget({54, 0}, 70, 1500, 1, 0);
        FDrive.turnToAngle(0, 80, 1000, 1);
        FDrive.moveInches(30, 70, 1500, 0);
        gas_tail.set(true);
        wait(200, msec);
        
        // 舔环
        ring_convey_spin = true;
        roller_group.spin(forward, 200, rpm);
        FDrive.turnToTarget({54, 0}, 70, 1500, 1, 1);
        FDrive.moveInches(12, 70, 1500, 1);
        wait(1000, msec);
        
        // 外走取环 
        gas_headLift.set(true);
        // FDrive.MoveForRing({24, 48}, 100, 70, 2500, 10, 1, 0);
        FDrive.RotMoveToTarget({36, 36}, 70, 2000, 1, 0);
        FDrive.moveInches(14, 60, 1500, 1);
        wait(200, msec);
        gas_headLift.set(false);
        // FDrive.moveInches(5, 80, 1000, 0);

        // 回头吃环
        wait(1200, msec);
        FDrive.turnToTarget({48, 48}, 60, 1500, 0, 1);
        // FDrive.RotMoveToTarget({48, 48}, 70, 2000, 1, 0);
        // FDrive.MoveForRing({48, 48}, 100, 70, 2500, 10, 1, 0); 
        FDrive.RotMoveToTarget({48, 48}, 60, 2000, 1, 0);


        // 清角
        wait(600, msec);
        FDrive.turnToAngle(90, 70, 1000, 1);
        FDrive.moveInches(13, 100, 1000, 1);
        FDrive.turnToTarget({100, 100}, 70, 1500, 0, 1);
        FDrive.moveInches(20, 100, 1000, 1);
        clear_corner_ring();
    }
    // FDrive.RotMoveToTarget({-48, 24}, 60, 2000, 1, 0);
    // FDrive.turnToTarget({-70, 0}, 70, 1000, 0, 1);

    // FDrive.VRUN(-100, -100);
    // wait(100, msec);

    printf("auto_time = %.2lf\n", mytime.time(sec));
}

/***************************

      skillautonomous run

 **************************/
void skillautonoumous()
{
}

void testcontrol()
{
    // FDrive.hat_color_edge(AV,40,20,1500,AIred,0,0);
    // lift_arm.spin(forward, 100, pct);
    // wait(800, msec);
    // lift_arm.spin(forward, 0, pct);
    // lift_arm.spin(reverse, 100, pct);
    // wait(800, msec);
    // ring_convey_spin = true;
    // gas_head.state(0,pct);
    // roller_group.spin(forward,100,pct);
    // gas_hold.state(100,pct);
    // wait(500,msec);
    //  //FDrive.pixel_trun_move_color(AV,50,25,1500,AIred,1,0);
    // //  return;
    //     FDrive.turnToAngle(315,70,1000);
    //             clear_corner_ring();
    // FDrive.turnToAngle(180, 70, 5000, 1);
    FDrive.MoveForRing({-48, 48}, 60, 60, 2000, 300, 1, 0);

    // gas_pull.state(100, pct);
    // wait(1000, msec);
    // FDrive.clip_stake(AV,40,25,1500,0);
    // gas_pull.state(0, pct);

    // FDrive.turnToTarget({48,0},70,1200,0,0);
    // print_pos();

    // thread Lidar(Lidar_update);
    // FDrive.clip_check(AV,20,1000,0);
    // FDrive.clip_stake(AV,40,25,1500,0);
    // gas_hold.state(100,pct);
}
/***************************

      usercontrol run

 **************************/
// void test(){
//     static bool status_hold = false;
//     if(!status_hold){
//         gas_hold.state(100,pct);
//     }else{
//         gas_hold.state(0,pct);
//     }
//     status_hold = !status_hold;
// }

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
                                        // FDrive.hat_color_edge(AV,40,20,1500,AIred,0,0);
                                        // lift_arm.spin(forward, 100, pct);
                                        // wait(800, msec);
                                        // lift_arm.spin(forward, 0, pct);
                                        // lift_arm.spin(reverse, 100, pct);
                                        // wait(800, msec);
                                    });

    bool status_all_forward = false;
    bool status_all_reverse = false;
    bool status_hold = false;
    bool status_head = false;
    bool status_lift = false;
    bool status_pull = false;
    bool status_up = false;

    static bool buttonBpressed = false;
    static bool buttonApressed = false;
    static bool buttonR1pressed = false;
    static bool buttonR2pressed = false;
    static bool buttonDownpressed = false;
    static bool buttonLeftpressed = false;
    static bool buttonUppressed = false;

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
                    // gas_hold.state(100, pct);
                    gas_tail.set(true);
                }
                else
                {
                    gas_tail.set(false);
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
                    gas_headLift.set(true);
                }
                else
                {
                    gas_headLift.set(false);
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
                    gas_clutch.set(true);
                }
                else
                {
                    gas_clutch.set(false);
                }
                status_lift = !status_lift; // 切换状态
            }
        }
        else
        {
            buttonDownpressed = false;
        }

        if (Controller1.ButtonUp.pressing())
        {
            if (buttonUppressed)
            {
            }
            else
            {
                buttonUppressed = true;
                if (!status_up)
                {
                    gas_upTheCar.set(true);
                }
                else
                {
                    gas_upTheCar.set(false);
                }
                status_up = !status_up; // 切换状态
            }
        }
        else
        {
            buttonUppressed = false;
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
            autonomous();
            // skillautonoumous();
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
