#pragma once
/*==========================================================

        目前四角库是一个简单版的实现，不包含路径规划

=============================================================*/
#include "vex.h"
#include "tjulib-uppercontrol/ConveyRing.hpp"
#include "tjulib-uppercontrol/LiftArm.hpp"
#include "tjulib-chassis/ordinary-chassis/ordi-cur.hpp"
#include "tjulib-motionplanner/tjulib-pathplanner/rrt.hpp"
#include "tjulib-map/HighStakeMap.hpp"
#include <string>
#include <iostream>
using namespace vex;
typedef double T;

namespace tjulib
{
    


    class Ordi_Action : virtual public Ordi_CurChassis{
    private:
        const double PI = 3.14159265358979323846;
        
    public:
        Ordi_Action(std::vector<std::vector<vex::motor*>*> &_chassisMotors, pidControl *_motorpidControl, Position*_position, const T _r_motor,
         pidControl *curpid, pidControl *fwdpid, pidControl *turnpid,T car_width, PurePursuit *ppcontrol) :
            Ordi_BaseChassis(_chassisMotors, _motorpidControl, _position, _r_motor), 
            Ordi_CurChassis(_chassisMotors, _motorpidControl, _position, _r_motor, fwdpid, turnpid, curpid, car_width, ppcontrol),
            Ordi_StraChassis(_chassisMotors, _motorpidControl, _position, _r_motor, fwdpid, turnpid)
            {}
        

        void ActionChoose(int action_index, Point target, T goal_pt_track_time = 100, T maxSpeed = 100, T maxtime_ms = 15000, T move_gaptime = 10 ,int fwd = 1, int back = 0){
            switch(action_index){
             case 0:
                back = 0;   // 正着取环
                MoveForRing(target, goal_pt_track_time, maxSpeed, maxtime_ms, move_gaptime ,fwd, back);
                break;
            case 1:
                back = 1;   // 倒着取桩
                MoveForStake(target, goal_pt_track_time, maxSpeed, maxtime_ms, move_gaptime ,fwd, back);
                break;
            case 2:         // 正着取环(取一半)
                back = 1;
                MoveForRingHalf(target, goal_pt_track_time, maxSpeed, maxtime_ms, move_gaptime ,fwd, back);
                break;
            case 3:        //倒着放桩到得分区域
                back = 1;
                LayDownStake(target, goal_pt_track_time, maxSpeed, maxtime_ms, move_gaptime ,fwd, back);
                break;
            case 4:       //联队边桩
                back = 1;
                allianceStake(target, goal_pt_track_time, maxSpeed, maxtime_ms, move_gaptime ,fwd, back);
                break;
            case 5:        //爬塔
                back = 1;
                LastGoToTower(target, goal_pt_track_time, maxSpeed, maxtime_ms, move_gaptime ,fwd, back);
                break; 
            default:
                break;
            }
        }


        // 取环
        void MoveForRing(Point target, T goal_pt_track_time = 100, T maxSpeed = 100, T maxtime_ms = 15000, T move_gaptime = 10 ,int fwd = 1, int back = 0){
        
            /*= Step1 : 如果机器人在操作半径外则需要先到达可执行的操作半径范围内 =*/
            const T radius = 10; 
            if(fabs(GetDistance(position->globalPoint, target)) >= radius){  

                /*= Step1.1 : 计算轨迹与圆的交点 =*/
                Point target_pt = CalcuTargetPoint(position->globalPoint, target, radius)[0];
                printf("point_x = %.2lf,point_y = %.2lf\n",target_pt.x, target_pt.y);
            
                /*= Step1.2 : 到达外圈 =*/
                RotMoveToTarget(target_pt, maxSpeed, maxtime_ms, 1, 0);
                printf("1");
                //wait_for_press();
            }
            
            /*= Step2 :对齐，冲环 =*/
            turnToTarget(target,  maxSpeed, 0.7*maxtime_ms, 1, 1);
            printf("2");
            //wait_for_press();
            // 开启吸环
            // roller_group.spin(forward, 100, pct);
            ring_convey_spin = true;
            is_reverse = false;
            // moveInches(8,100,400,1);
            //simpleMove(40, 0.4);

        }

        // 取半环
        void MoveForRingHalf(Point target, T goal_pt_track_time = 100, T maxSpeed = 100, T maxtime_ms = 15000, T move_gaptime = 10 ,int fwd = 1, int back = 0){
            
                        
            /*= Step1 : 如果机器人在操作半径外则需要先到达可执行的操作半径范围内 =*/
            const T radius = 15; 
            if(fabs(GetDistance(position->globalPoint, target)) >= radius){  

                /*= Step1.1 : 计算轨迹与圆的交点 =*/
                Point target_pt = CalcuTargetPoint(position->globalPoint, target, radius)[0];
            
                /*= Step1.2 : 到达外圈 =*/
                RotMoveToTarget(target_pt, maxSpeed, maxtime_ms, 1, 0);
            }
            
            /*= Step2 :对齐，冲环 =*/
            turnToTarget(target,  maxSpeed, maxtime_ms, 1, 1);
            // 开启吸环线程
            thread getringhalf(GetRingHalf_);
            ring_convey_spin = false;
            simpleMove(40, 0.4);
        }

        // 取桩
        void MoveForStake(Point target, T goal_pt_track_time = 100, T maxSpeed = 100, T maxtime_ms = 15000, T move_gaptime = 10 ,int fwd = 1, int back = 1){
            // turnToTarget(target,  maxSpeed, maxtime_ms, 0, 0);
            /*= Step1 : 如果机器人在操作半径外则需要先到达可执行的操作半径范围内 =*/
            const T radius = 15; 
            if(fabs(GetDistance(position->globalPoint, target)) >= radius){  

                /*= Step1.1 : 计算轨迹与圆的交点 =*/
                Point target_pt = CalcuTargetPoint(position->globalPoint, target, radius)[0];
            
                /*= Step1.2 : 到达外圈 =*/
                RotMoveToTarget(target_pt, maxSpeed, maxtime_ms, 0, 0);
            }

            /*= Step2 :执行最后一步动作 =*/
            turnToTarget(target,  maxSpeed, 0.5 * maxtime_ms, 0, 0);
            moveInches(15,50,1000, 0);
            gas_hold.state(100, pct);
        }

        //放桩到得分区
        void LayDownStake(Point target,T goal_pt_track_time = 100, T maxSpeed = 100, T maxtime_ms = 15000, T move_gaptime = 10 ,int fwd = 1, int back = 1){
            turnToTarget(target,  maxSpeed, maxtime_ms, 0, 0);
            /*= Step1 : 如果机器人在操作半径外则需要先到达可执行的操作半径范围内 =*/
            const T radius = 20; 
            if(fabs(GetDistance(position->globalPoint, target)) >= radius){  

                /*= Step1.1 : 计算轨迹与圆的交点 =*/
                Point target_pt = CalcuTargetPoint(position->globalPoint, target, radius)[0];
            
                /*= Step1.2 : 到达外圈 =*/
                RotMoveToTarget(target_pt, maxSpeed, maxtime_ms, 0, 0);
            }

            /*= Step2 :执行最后一步动作 =*/
            turnToTarget({0,0},  maxSpeed, maxtime_ms, 1, 1);
            simpleMove(-45, 0.8);
            gas_hold.state(0, pct);
        }

        //套联队边桩
        void allianceStake(Point target,T goal_pt_track_time = 100, T maxSpeed = 100, T maxtime_ms = 15000, T move_gaptime = 10 ,int fwd = 1, int back = 1){
            /*= Step1 : 如果机器人在操作半径外则需要先到达可执行的操作半径范围内 =*/
            const T radius = 15; 
            if(fabs(GetDistance(position->globalPoint, target)) >= radius){  

                /*= Step1.1 : 计算轨迹与圆的交点 =*/
                Point target_pt = CalcuTargetPoint(position->globalPoint, target, radius)[0];
            
                /*= Step1.2 : 到达外圈 =*/
                RotMoveToTarget(target_pt, maxSpeed, maxtime_ms, 1, 0);
            }
            
            /*= Step2 :对齐，套边桩 =*/
            turnToTarget({-100,0},  maxSpeed, maxtime_ms, 1, 0);
            //turnToAngle(90,maxSpeed,maxtime_ms,1);
            // 开启吸环
        
            ring_convey_spin = true;
            is_reverse = false;
            wait(1000,msec);
            ring_convey_spin = false;

        }

        //最后去冲塔
        void LastGoToTower(Point target,T goal_pt_track_time = 100, T maxSpeed = 100, T maxtime_ms = 15000, T move_gaptime = 10 ,int fwd = 1, int back = 1){
            turnToTarget(target,  maxSpeed, maxtime_ms,1,0);
            /*= Step1 : 如果机器人在操作半径外则需要先到达可执行的操作半径范围内 =*/
            const T radius = 20; 
            if(fabs(GetDistance(position->globalPoint, target)) >= radius){  

                /*= Step1.1 : 计算轨迹与圆的交点 =*/
                Point target_pt = CalcuTargetPoint(position->globalPoint, target, radius)[0];
            
                /*= Step1.2 : 到达外圈 =*/
                RotMoveToTarget(target_pt, maxSpeed, maxtime_ms, 0,0);
            }

            /*= Step2 :执行最后一步动作 =*/

            lift_arm.spin(forward, 100, percent);
            wait(2000,msec);

            simpleMove(-30,3);
            simpleMove(50,0.3);// 往后溜一下，防止被卡住

        }

        // void AVMoveForRing(aivision& AV,aivision::aiobjdesc b_ring, Point target, T move_maxSpeed, T pixel_maxSpeed, double maxtime_ms, bool stake = 1,int fwd = 1, int back = 0){
        
        //     /*= Step1 : 如果机器人在操作半径外则需要先到达可执行的操作半径范围内 =*/
        //     const T radius = 15; 
        //     if(fabs(GetDistance(position->globalPoint, target)) >= radius){  

        //         /*= Step1.1 : 计算轨迹与圆的交点 =*/
        //         Point target_pt = CalcuTargetPoint(position->globalPoint, target, radius)[0];
        //         printf("point_x = %.2lf,point_y = %.2lf\n",target_pt.x, target_pt.y);
            
        //         /*= Step1.2 : 到达外圈 =*/
        //         RotMoveToTarget(target_pt, move_maxSpeed, maxtime_ms, 1, 0);
        //         printf("1");
        //         //wait_for_press();
        //     }
            
        //     /*= Step2 :对齐，冲环 =*/
        //     //turnToTarget(target,  maxSpeed, 0.7*maxtime_ms, 1, 1);
        //     turncenter(AV, pixel_maxSpeed, maxtime_ms, b_ring, stake);
        //     printf("2");
        //     //wait_for_press();
        //     // 开启吸环
        //     roller_group.spin(forward, 100, pct);
        //     ring_convey_spin = true;
        //     is_reverse = false;
        //     moveInches(8,100,400,1);
        //     //simpleMove(40, 0.4);

        // }

        std::vector<Point> CalcuTargetPoint(const Point& origin, const Point& dest, double radius) {
            // 计算从 origin 到 dest 的向量
            Point vector = {dest.x - origin.x, dest.y - origin.y};
            // 计算向量的长度
            double length = std::sqrt(vector.x * vector.x + vector.y * vector.y);
            // 检查线段是否与圆相交
            if (length < radius) {
                // 线段长度小于半径，没有交点
                return {};
            } else if (length == radius) {
                // 线段长度等于半径，只有一个交点，即 dest
                return {dest};
            } else {
                // 线段长度大于半径，有两个交点
                // 计算单位向量
                Point unitVector = {vector.x / length, vector.y / length};
                // 计算交点
                Point intersection1 = {dest.x - unitVector.x * radius, dest.y - unitVector.y * radius};
                Point intersection2 = {dest.x + unitVector.x * radius, dest.y + unitVector.y * radius};
                return {intersection1, intersection2};
            }
        }

    };

}