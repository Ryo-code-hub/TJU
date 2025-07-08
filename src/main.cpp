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

using namespace vex;
using namespace tjulib;

/*---------------  模式选择  ---------------*/
// 如果进行技能赛就def，否则注释，进行自动
// #define SKILL
// 如果用里程计就def，否则注释，用雷达
#define ODOM
// 如果要开启远程调试就def，否则就注释
#define Remotedeubug
// 如果是红方就def，否则就注释
#define RED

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
// vex-ai jeson nano comms
ai::jetson jetson_comms;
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

pidParams fwd_pid(3.9, 0.01, 8.5, 10, 0.1, 2*fwd_minSpeed_with_stake, 1), // fwd_pid(3.7, 0.05, 9, 3, 0.08, 25, 3)
    turn_pid(1.5, 0, 12.5, 15, 0.5,ft_minSpeed_with_stake, 3),  // turn_pid(1.5, 0, 11.5, 15, 0.35, 10, 5)
    cur_pid(3, 0.05, 0.05, 3, 1, 60, 15),   // 抢桩时候的参数
    cur_pid_2(1, 0.05, 0.05, 3, 1, 30, 15), // 其他时候的参数
    // straightline_pid(0.0655, 0.009, 0.5, 0.5, 0.5, 0, 2000),
    straightline_pid(0.075, 0.00, 0.5, 0.5, 0.5, 0, 0),
    wheelmotor_pid(0.23, 0.01, 0.02, 50, 5, 0, 10),
    // wheelmotor_pid(15, 0.1, 0.12, 5, 4, 1, 10),
    purepursuit_pid(1.5, 0.05, 0.15, 3, 1, 20, 15),
    pixel_turn_pid(0.071, 0, 0.4, 3, 1, 0, 15), //空转15.75
    pixel_fwd_pid(0.2, 0, 0, 3, 1, 0, 15);

/*************************************

        Instance for position

*************************************/
Dif_Odom diff_odom(_leftMotors, _rightMotors, PI *r_motor * 2, r_motor, imu);
Enc_Odom enc_odom(_leftMotors, _rightMotors, r_wheel_encoder, r_motor, hOffset, vOffset,imu, encoder_rotation);

Rota_Odom rota_odom(horizon_r,vertical_r, horizon_offset, vertical_offset, imu, vertical_encoder, horizon_encoder);
// gps correction
tjulib::GPS gps_(GPS_, gps_offset_x, gps_offset_y);
// odom(of 45 degree) strategy
// Odom odom(hOffset, vOffset, r_wheel_encoder, encoder_rotate_degree, encoderVertical, encoderHorizonal, imu);
// diff-odom strategy ----- diff_odom default
//Context *PosTrack = new Context(&diff_odom);
//Context *PosTrack = new Context(&enc_odom);
Context *PosTrack = new Context(&rota_odom);
// vector for all position strategy
//std::vector<Position *> _PositionStrategy = {&diff_odom};
//std::vector<Position *> _PositionStrategy = {&enc_odom};
std::vector<Position *> _PositionStrategy = {&rota_odom};

/*************************************

        Instance for map

*************************************/
// local storage for latest data from the Jetson Nano
AI_RECORD local_map;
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
Ordi_SmartChassis FDrive(_chassisMotors, &straightlineControl, PosTrack->position, r_motor, &curControl, &fwdControl, &turnControl,car_width, &purepursuitControl, &pixel_turn_Control, &pixel_fwd_Control);
// Oct_SmartChassis ODrive(_chassisMotors, &motorControl, PosTrack->position, r_motor, &curControl, &fwdControl, &turnControl, car_width, &purepursuitControl, &map, &rrtPlanner_short, &rrtPlanner_long);

/*********************************

    ring_detect Thread

 ***********************************/
enum RING_STATE
{
    NORING,
    RING_COMING_IN,
    RING_GOING_OUT
};
#ifdef RED
vision::signature our_ring = vision::signature(2, 9403, 11891, 10647, -1903, -1413, -1658, 2.5, 0);
vision::signature enemy_ring = vision::signature(1, -4063, -3125, -3594, 3633, 5729, 4681, 2.5, 0);
#else
vision::signature our_ring = vision::signature(1, -4063, -3125, -3594, 3633, 5729, 4681, 2.5, 0);
vision::signature enemy_ring = vision::signature(2, 9403, 11891, 10647, -1903, -1413, -1658, 2.5, 0);
#endif
vision Vision1 = vision(PORT22, 50, our_ring, enemy_ring);

#ifdef VISION
int ring_detect()
{
    while (1)
    {
        Vision1.takeSnapshot(enemy_ring);
        if (Vision1.largestObject.width > 250 && convey_belt.direction() == forward)
        {
            if (is_red)
                this_thread::sleep_for(125);
            else
                this_thread::sleep_for(120);
            convey_belt.spin(forward, 0, pct);
            this_thread::sleep_for(250);
            convey_belt.spin(forward, 100, pct);
        }
        this_thread::sleep_for(4);
    }

    return 0;
}
#endif

enum COLORSET {
    RED_COLOR,
    BLUE_COLOR,
    NONE
};

COLORSET pre_color = NONE;

int color_detect(){
    RING_OpticalSensor.setLightPower(100);
    RING_OpticalSensor.objectDetectThreshold(1);
    while(1){
        if(RING_OpticalSensor.isNearObject()){
            double hue_value = RING_OpticalSensor.hue();
            printf("color hue_value: %lf\n", hue_value);
            if(hue_value < 100 || hue_value > 300){
                pre_color = RED_COLOR;
            }else if(hue_value > 120 && hue_value < 250){
                pre_color = BLUE_COLOR;
            }
            else{
                pre_color = NONE;
            }
        }else{
            pre_color = NONE;
        }
        wait(10,msec);
    }
    return 0;
}

static bool detect_open = true;
int ring_detect(){
    RING_OpticalSensor.setLightPower(100);
    RING_OpticalSensor.objectDetectThreshold(50);
    while (1){

        if(RING_OpticalSensor.isNearObject()){
            double dist = RING_DistanceSensor.objectDistance(mm);
    
            if(dist < 20 ){

            
                #ifndef RED
                if(pre_color ==COLORSET::RED_COLOR){
                    ring_convey_spin = true;
                    is_reverse = false;
                    wait(70,msec);
                    ring_convey_spin = false;
                    wait(200,msec);
                    ring_convey_spin = true;
                }
                // if(hue_value < 100 || hue_value > 300){
                //     ring_convey_spin = true;
                //     is_reverse = false;
                //     wait(70,msec);
                //     ring_convey_spin = false;
                //     wait(200,msec);
                //     ring_convey_spin = true;
                // }
                #endif

                #ifdef RED
                if(pre_color == COLORSET::BLUE_COLOR){
                    ring_convey_spin = true;
                    is_reverse = false;
                    wait(70,msec);
                    ring_convey_spin = false;
                    wait(200,msec);
                    ring_convey_spin = true;
                }
                // if( hue_value < 120||hue_value > 260){
                // }
                // else
                // {
                //     ring_convey_spin = true;
                //     is_reverse = false;
                //     wait(75,msec);
                //     ring_convey_spin = false;
                //     wait(200,msec);
                //     ring_convey_spin = true;
                // }
                #endif
            }
        }
        wait(4,msec);
    }
    return 0;
}

static bool is_high_speed = true;


int convey_convey_controller(){
    int speed = 100;
    while (1)
    {
        speed = is_high_speed ? 100 : 50;
        if(ring_convey_spin){
            if(is_reverse){

                vexMotorVoltageSet(convey_beltMotorA.index(), -speed * 12000.0 / 100.0);
                vexMotorVoltageSet(convey_beltMotorB.index(), -speed * 12000.0 / 100.0);
            }else{
                vexMotorVoltageSet(convey_beltMotorA.index(), speed * 12000.0 / 100.0);
                vexMotorVoltageSet(convey_beltMotorB.index(), speed * 12000.0 / 100.0);
            }
        }else{

            convey_belt.spin(forward, 0, pct);
        }
        wait(4,msec);
    }
    return 0;
}


/***************************

      thread define

 **************************/
// 远程调试
RemoteDebug remotedebug(PosTrack->position);
// 远程调试
int RemoteDubug()
{

#ifdef DashBoard
    remotedebug.PositionDebugSerial();
#else

#endif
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

void VisionTest()
{
    while (1)
    {
        Vision_front.takeSnapshot(Stake_Red);
        if (Vision_front.largestObject.exists)
        {
            int x = Vision_front.largestObject.centerX;
            printf("Red : center_x : %d\n", x);
        }
        Vision_front.takeSnapshot(Stake_Blue);
        if (Vision_front.largestObject.exists)
        {
            int x = Vision_front.largestObject.centerX;
            printf("Blue : center_x : %d\n", x);
        }
        Vision_front.takeSnapshot(Stake_Yellow);
        if (Vision_front.largestObject.exists)
        {
            int x = Vision_front.largestObject.centerX;
            printf("Yellow : center_x : %d\n", x);
        }
        task::sleep(30);
    }
}



/***************************

    pre-autonomous run

 **************************/
// 设置初始位置、角度
#ifdef SKILL
// 初始位置，单位为inches
double init_pos_x = -65.3;
double init_pos_y = 48;

// 逆时针角度，范围在0 ~ 360°之间
double init_angle = 0;

#else
// 初始位置，单位为inches
double init_pos_x = 0;
double init_pos_y = 0;

// 逆时针角度，范围在0 ~ 360°之间
// double init_angle = 321;
double init_angle = 0;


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
    /***********imu、gps、distancesensor、vision等设备初始化************/

    printf("pre-auton start\n");
    if (GPS_.installed())
    {
        GPS_.calibrate();
        while (GPS_.isCalibrating())
            task::sleep(8);
    }
    thread receive(receivedTask);

    // 这里考虑到只使用imu而不使用gps的情况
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
    else{
        printf("imu is not installed\n");
    }
    if(AV.installed())
    {
        printf("AV is installed\n");
        printf("2025/04/08\n");
        AV.modelDetection(true);
    }
    else
    {
        printf("AV is not installed\n");
    }
    // GPS更新线程
    if (GPS_.installed())
    {

    }
    int motor_cnt = 0;
    for(motor* m : _leftMotors){
        if(m->installed())
            motor_cnt++;
    }
    for(motor* m : _rightMotors){
        if(m->installed())
            motor_cnt++;
    }
    printf("motor cnt: %d\n", motor_cnt);

    thread color_detect_(color_detect);
    thread ring_detect_(ring_detect);
    thread convey_convey_controller_(convey_convey_controller);
    printf("pre-auton finish\n");
    task::sleep(300);
}

/*********************************

    Dual-Communication Thread

 ***********************************/
static int received_flag = 0;

// Dual-Communication Demo

int openstick()
{
    this_thread::sleep_for(600);
    gas_pull.state(100, pct);
    this_thread::sleep_for(500);
    gas_pull.state(0, pct);
    return 0;
}
/***************************

      autonomous run

 **************************/

int open_arm(){
    lift_arm.spin(forward, 30, pct);
    wait(900,msec);
    lift_arm.stop(hold);
    return 0;
} 

void wait_for_press()
{
    while(1)
    {
        if(Controller1.ButtonY.pressing())
        {
            break;
        }
    }

}


void clear_corner_ring(){
    ring_convey_spin = true;
    is_reverse = false;
    roller_group.spin(forward,100,pct);

    for(int i=0;i< 3; i++)
    {
        gas_head.state(100, pct);
        FDrive.moveInches(15,60,1000,1);
        gas_head.state(0, pct);
        FDrive.moveInches(10,50,1000,0);
    }

    FDrive.turnToAngle(45, 65, 1500, 1);
    FDrive.moveInches(15,100,1000,0);
    gas_hold.state(0,pct);
    FDrive.moveInches(20, 65, 1500, 1);
}

void catch_the_ring()
{
    this_thread::sleep_for(600);
    gas_push.state(100,pct);
    this_thread::sleep_for(450);
    gas_push.state(0,pct);
}

int half_in_convey()
{
    timer mytime;
    mytime.clear();
    is_high_speed = false;
    while(1){
    if (mytime > 1500){
        break;
    }
    ring_convey_spin = true;
    is_reverse = false;
    if (RING_OpticalSensor.isNearObject()){
        ring_convey_spin = false;
        break;
    }
    }
    is_high_speed = true;

    return 0;
}


double f_imu = init_angle;
double n_imu;
void print_imu()
{
    n_imu = imu.angle();
    if(fabs(n_imu-f_imu)>0.1)
    {    
        printf("imu :%lf\n",n_imu);
        f_imu = n_imu;
    }
}
void autonomous()
{
    gas_hold.state(100, pct);
    // FDrive.VRUN(turn_minSpeed_without_stake,-turn_minSpeed_with_stake);
    // vex::task::sleep(1000);
    // FDrive.VRUN(0,0);

    return ;



    //step 1 使用机械臂打平扣联队桩
   // lift_arm.spinTo(145,deg);
    lift_arm.spin(forward, 80, pct);
    wait(300,msec);
    lift_arm.spin(forward,0,pct);
    wait(300,msec);

    //step 2 移动到桩位
    FDrive.moveInches(18,60,5000,0);
    //lift_arm.spinTo(10,deg);
    lift_arm.spin(reverse,100,pct);//收机械臂
    wait(300,msec);
    lift_arm.stop(coast);
    lift_arm.setPosition(0,deg);
    FDrive.turnToAngle(180,70,2000,1);
    FDrive.moveInches(40, 65, 2000, 0);
    wait(100,msec);
    gas_hold.state(100, pct);

    //step 3 拿第一个环
    FDrive.turnToTarget({-60,0},70,1000,1);
    roller_group.spin(forward, 100, pct);
    ring_convey_spin = true;
    FDrive.moveInches(12.5,100,2000,1);
    FDrive.moveInches(4,100,800,0);
    
    //step 4 吸第二个环
    gas_head.state(100, pct);
    FDrive.ActionChoose(0,{-25,-48},60,100,2000,10,1,0);
    //FDrive.moveToTarget({-24,-48},50,100,3000,1);
    //gas_head.state(0, pct);
    //task::sleep(300);
    wait(200,msec);
    ring_convey_spin = true;

    //step 5 吸第三个环
    //FDrive.ActionChoose(0,{-48,-48},100,60,1500,10,1,0);
    gas_head.state(0, pct);
    FDrive.moveToTarget({-48,-48},60,100,1500,1);

    //step 6 移动到指定位置冲角
    FDrive.moveInches(8,65,500,1);
    //FDrive.turnToTarget({-72,-72}, 65, 1500, 1, 1);
    FDrive.turnToAngle(225, 65, 1500, 1);
    FDrive.moveInches(16, 65, 2000, 1);

    //step 7 清角环
    clear_corner_ring();

    //step 8 摸塔
    lift_arm.spinTo(105,deg,30,velocityUnits::pct,false);
    FDrive.moveInches(37, 100, 1500, 1);
    ring_convey_spin = false;
    lift_arm.stop(coast);
    roller_group.spin(forward, 0, pct);
    
    // FDrive.turnToAngle(90, 65, 50000, 1);
    // FDrive.moveInches(1*cell, 100, 50000, 1);
    // roller_group.spin(forward,100,pct);
    // ring_convey_spin = false;
    // FDrive.moveInches(22, 60, 3000, 1);
    // FDrive.moveInches(36, 65, 2000, 0);
    // gas_hold.state(100, pct);
    // FDrive.turnToTarget({-60,0},100,1000,1);
    // roller_group.spin(forward, 100, pct);
    // ring_convey_spin = true;
    // FDrive.moveInches(12.5,100,2000,1);
    // FDrive.turnToTarget({-72,0},100,1000,1);
}

/***************************

      skillautonomous run

 **************************/
double offset_Y = 0;
double offset_X = 0;
void skillautonoumous(){
}
/***************************

      usercontrol run

 **************************/


void usercontrol()
{
    Controller1.ButtonL1.pressed([]()
                                  { 
                                    lift_arm.spin(forward, 100, pct); 
                                    wait(10,msec);
                                    });
    Controller1.ButtonL1.released([]()
                                  {                              
                                    lift_arm.spin(forward, 0, pct); 
                                    lift_arm.stop(hold);
                                    wait(10,msec);
                                    });

    Controller1.ButtonL2.pressed([]()
                                  { 
                                    lift_arm.spin(reverse, 100, pct); 
                                    });
    Controller1.ButtonL2.released([]()
                                  { 
                                    lift_arm.spin(forward, 0, pct);
                                    //lift_arm.stop(hold);
                                 });

                                 static bool status_all_forward =  false;
                                 static bool status_all_reverse = false;
    Controller1.ButtonR1.pressed([]()
                                 {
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
                                         roller_group.spin(forward,0,pct); // 停止电机旋转
                                         is_reverse  =false;
                                     }
                                     status_all_forward = !status_all_forward;
                                 });

    Controller1.ButtonR2.pressed([]()
                                 {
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
                                        roller_group.spin(reverse,0,pct); // 停止电机旋转
                                        //convey_belt.spin(reverse,0,pct);
                                        is_reverse = true;
                                    }
                                    status_all_reverse = !status_all_reverse; // 切换电机状态}
                                 });

    Controller1.ButtonY.pressed([]()
                                { 
                                    thread liftring(liftarm_position); 
                                });

    Controller1.ButtonB.pressed([]()
                                {
                                    static bool status_hold = false; // 用于追踪电机状态

                                    if (!status_hold)
                                     {
                                        gas_hold.state(100, pct);
                                    }
                                    else
                                    {
                                        gas_hold.state(0, pct);
                                    }
                                    status_hold = !status_hold; // 切换状态
                                });
    Controller1.ButtonA.pressed([]()
                                {
                                    static bool status_head = false; // 用于追踪电机状态

                                    if (!status_head)
                                    {
                                        gas_head.state(100, pct);
                                    }
                                    else
                                    {
                                        gas_head.state(0, pct);
                                    }
                                    status_head = !status_head; // 切换状态
                                
                                });
    Controller1.ButtonDown.pressed([]()
                                   {
                                    static bool status_lift = false; // 用于追踪电机状态

                                    if (!status_lift)
                                    {
                                        gas_lift.state(100, pct);
                                    }
                                    else
                                    {
                                        gas_lift.state(0, pct);
                                    }
                                    status_lift = !status_lift; // 切换状态
                                   });
    Controller1.ButtonDown.pressed([]()
                                   {
                                    static bool status_lift = false; // 用于追踪电机状态

                                    if (!status_lift)
                                    {
                                        gas_lift.state(100, pct);
                                    }
                                    else
                                    {
                                        gas_lift.state(0, pct);
                                    }
                                    status_lift = !status_lift; // 切换状态
                                   });
    Controller1.ButtonLeft.pressed([]()
                                {
                                    static bool status_pull = false; // 用于追踪电机状态

                                    if (!status_pull)
                                    {
                                        gas_pull.state(100, pct);
                                    }
                                    else
                                    {
                                        gas_pull.state(0, pct);
                                    }
                                    status_pull = !status_pull; // 切换状态
                                });
    Controller1.ButtonRight.pressed([]()
                                {
                                    static bool status_push = false; // 用于追踪电机状态

                                    if (!status_push)
                                    {
                                        gas_push.state(100, pct);
                                    }
                                    else
                                    {
                                        gas_push.state(0, pct);
                                    }
                                    status_push = !status_push; // 切换状态

                                });
    
    while (true)
    {
        FDrive.ManualDrive_nonPID();
        // 调试时通过按键进入自动
        if (Controller1.ButtonX.pressing())
        {
            autonomous();
        }

    }
}

int main()
{

    // local storage for latest data from the Jetson Nano
    static AI_RECORD local_map;

    // Run at about 15Hz
    int32_t loop_time = 33;

    // start the status update display
    //thread t1(dashboardTask);

    // print through the controller to the terminal (vexos 1.0.12 is needed)
    // As USB is tied up with Jetson communications we cannot use
    // printf for debug.  If the controller is connected
    // then this can be used as a direct connection to USB on the controller
    // when using VEXcode.
    //
    FILE *fp = fopen("/dev/serial2", "wb");
    this_thread::sleep_for(loop_time);

#ifdef SKILL
    Competition.autonomous(skillautonoumous);
#else

    Competition.autonomous(autonomous);

#endif

    //  Competition.drivercontrol(usercontrol);

    // Run the pre-autonomous function.
    pre_auton();

    // Prevent main from exiting with an infinite loop.
    while (true)
    {
        // get last map data
        jetson_comms.get_data(&local_map);

        // set our location to be sent to partner robot
        link.set_remote_location(local_map.pos.x, local_map.pos.y, local_map.pos.az, local_map.pos.status);

        // printf("%.2f %.2f %.2f\n", local_map.pos.x, local_map.pos.y, local_map.pos.az);
        
        // request new data
        // NOTE: This request should only happen in a single task.
        jetson_comms.request_map();

        // Allow other tasks to run
        this_thread::sleep_for(loop_time);
    }
}
