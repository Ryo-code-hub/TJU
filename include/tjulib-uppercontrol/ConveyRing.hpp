#pragma once
#include "vex.h"
#include <string>
#include <iostream>
#include <climits>
#include "Math-Functions.h"
using namespace vex;
typedef double T;

namespace tjulib
{
    enum RingColor
    {
        RED_RING = 1,
        BLUE_RING = 2
    };
    timer begin_time;
    // 检查卡环
    int CheckStuck(){
        // while(1){
        //     /*  
        //         只有在发出吸环信号(转动)的时候才开始检查
        //         但是由于ring_convey_spin在一开始转动的时候就立马置0了
        //         所以这里直接使用photo_flag
        //                                                        */
        //     if(photo_flag && begin_time.time(msec) > 500 ){
        //         if(fabs(roller_group.velocity(pct)) < 2 || fabs(convey_belt.velocity(pct)) < 2){
        //             ring_convey_stuck = true;
        //         }
        //     }
        //     this_thread::sleep_for(10);
        // }
        // return 0;
    }

    // 检查环的颜色
    int CheckRing(){
        // while(1){
        //     int ring_color = 0;

        //     // if((ring_color == BLUE_RING && is_red==true) || (ring_color == RED_RING && is_red==false))
        //     // {
        //         // 丢弃
        //         if(RING_DistanceSensor.objectDistance(inches) < 1.5)
        //         {
        //             wait(0.025, seconds);
        //             convey_belt.stop(hold);
        //             wait(0.4, seconds);
        //             convey_belt.spin(forward, 100, pct);    
        //         }
        //     // }
        //     this_thread::sleep_for(10);
        // }
        // return 0;
    }

    // 将环扣上去
    int GetRing(){
        
        // timer time;
        // T whole_time = INT_MIN;
        // const T throw_time = 340;   // 要丢弃时候运环的时间
        // T save_time = 1000;    // 要保留时候运环的时间 
        // if(half_ring_get){
        //     save_time = 0;
        // }
        // while(1){
        //     bool has_seen_ring = false;
        //     if(ring_convey_spin){       // 接到吸环信号
        //         ring_convey_spin = false;
        //         photo_flag = true;
        //         whole_time = INT_MIN;
        //         time.clear();
        //         begin_time.clear();
        //         roller_group.spin(forward, -100, pct);
        //         convey_belt.spin(forward, 100, pct);
        //         has_seen_ring = false;
                
        //         // 进入抛环的线程
        //         while(1){
        //           // printf("has_seen_ring : %d\n", has_seen_ring);
        //             // 首先先要等待环上来，直到看到新的环做出新的反应
        //             if(ring_color == 1 && !has_seen_ring){        // 看到要保留的环
        //                 time.clear();
        //                 //printf("save\n");
        //                 whole_time = save_time;
        //                 convey_belt.setPosition(0, deg);
        //                 has_seen_ring = true;
        //             }else if(ring_color == 2 && !has_seen_ring){   // 看到要丢弃的环
        //                 time.clear();
        //                 //printf("throw\n");
        //                 has_seen_ring = true;
        //                 convey_belt.setPosition(0, deg);
        //                 whole_time = throw_time;
        //             }else;

        //             // 遇到卡环
        //             if(ring_convey_stuck){
                        
        //                 roller_group.spin(reverse, -40, pct);
        //                 convey_belt.spin(reverse, 40, pct);
        //                 this_thread::sleep_for(200);
        //                 roller_group.spin(forward, -100, pct);
        //                 convey_belt.spin(forward, 100, pct);
        //                 ring_convey_stuck = false;
        //             }
                   
        //             // 遇到强制终止
        //             if(reinforce_stop){

        //                 time.clear();
                       
        //                 roller_group.stop();
        //                 convey_belt.stop();
        //                 photo_flag = false;
        //                 reinforce_stop = false;
        //                 break;

        //             }
        //             //printf("%lf \n", convey_belt.position(deg));
        //             // 当已经达到既定时间，停止(如果是手动自动进行到下一轮)
        //             if(fabs(time.time(msec) - whole_time) < 20 && !reinforce_stop){
                    
        //             //if(fabs(convey_belt.position(degrees) - 185) < 6 && !reinforce_stop){
                        
        //                 time.clear();
        //                 roller_group.stop();
        //                 convey_belt.stop();
        //                 // 准备要丢弃的时候则停顿一下甩出去
        //                 if(ring_color == 2){
        //                     this_thread::sleep_for(350);
        //                 }

        //                 photo_flag = false;   
        //                 // 如果是手动，则抛完环之后还要继续进行
        //                 if(manual){
        //                     ring_convey_spin = true;
        //                 }
        //                 break;
        //             }
        //         }
        //     }
        //     this_thread::sleep_for(10);
        // }
        // return 0;
    }
    

    // 滚筒牛子控制器（使得牛子转动到初始位置，因此具体怎么样取决于初始化的放置）
    int reset_roller_position(){
        // Math math(r_motor);
        // if(fabs(math.optimalTurnAngle(0, math.getWrap360(roller_group_rotation.position(deg)))) < 5){
        //     return 0;
        // }
        // /*configure meanings：
        //     ki, kp, kd,
        //     integral's active zone (either inches or degrees),
        //     error's thredhold      (either inches or degrees),
        //     minSpeed               (in voltage),
        //     stop_num               (int_type)
        // */
        // pidParams  roller_pid       (0.7, 0.0001, 0.0001, 45, 5, 3, 10);
        // pidControl rollerControl    (&roller_pid);
        
        // timer mytime;
        // mytime.clear();

        // T finalFwdSpeed = 10;
        // T error         = math.optimalTurnAngle(0, math.getWrap360(roller_group_rotation.position(deg)));

        // T maxSpeed      = 80;
        // T maxtime_ms    = 5000;

        // rollerControl.resetpid();

        // // 执行控制
        // while (!rollerControl.overflag()) {
        //     error = math.optimalTurnAngle(0, math.getWrap360(roller_group_rotation.position(deg)));
        //     // printf("error:%lf\n", error); 
        //     // printf("position:%d\n", (int)roller_group_rotation.position(deg)); 
        //     if(fabs(error) <= rollerControl.params->errorThreshold ){
        //         rollerControl.cnt++;
        //     }
                
        //     if(mytime.time(msec)>=maxtime_ms) {
        //         break;
        //     }
        //     finalFwdSpeed = rollerControl.pidCalcu(error, maxSpeed); // Plug angle into turning PID and get the resultant speed 
                
        //     if(!finalFwdSpeed) finalFwdSpeed = 2;

        //     roller_group.spin(reverse, finalFwdSpeed, pct);

        //     this_thread::sleep_for(15);
        // }

        // roller_group.stop();
        // rollerControl.resetpid();

        // return 0;
    }

    // 机械臂位置一键宏
    
    int GetRingHalf_(){

        // roller_group.spin(forward,100,pct);
        // is_reverse = false;
        // ring_convey_spin = true;
        // this_thread::sleep_for(500);

        // roller_group.spin(forward, 0, pct);
        // ring_convey_spin = false;
        // return 0;
    }
    int sensor_getringhalf()
    {
        // mutex convey_belt_mutex;
        // timer time;
        // convey_belt_mutex.lock();
        // time.clear();
        // while(time<2000)
        // {
        //     roller_group.spin(forward, 100, pct);
        //     convey_belt.spin(forward, 30, pct);
        //     if(RING_OpticalSensor.isNearObject())
        //     {
        //         wait(500,msec);
        //         convey_belt.spin(forward, 0, pct);
        //         break;
        //     }
        //     task::sleep(10);
        // }
        // convey_belt_mutex.unlock();
        // return 0;
    }
    int sidestake_getring()
    {
        // mutex convey_belt_mutex;
        // timer time;
        // convey_belt_mutex.lock();
        // time.clear();
        // while(time<3000){
        //     convey_belt.spin(forward, 50, pct);
        //     if(RING_OpticalSensor.isNearObject())
        //     {
        //         convey_belt.spin(forward, 100, pct);
        //         wait(1000,msec);
        //         convey_belt.spin(reverse, 20, pct);
        //         wait(300,msec);
        //         convey_belt.spin(forward, 0, pct);  
        //         break;
        //     }
        //     task::sleep(20);
        // }
        // convey_belt_mutex.unlock();
        // return 0;
    }
}