#pragma once
#include "Math-Functions.h"
#include "vex.h"
#include "Position.hpp"

namespace tjulib{

    using namespace vex;
    typedef double T;

    class Enc_Odom : public Position{

    private:
        Math OMath;
        inertial& imu;
        rotation& encoder_rotation;
        std::vector<vex::motor*> &_leftMotors;
        std::vector<vex::motor*> &_rightMotors;

        Point localDeltaPoint{0,0,0};

        T horizon_r_motor = 0;
        T vertical_r_motor = 0;

        T horizon_offset = 0;
        T vertical_offset = 0;

        void resetTotalDistance(){
            for(motor* m : _leftMotors)
                m->resetPosition();
            for(motor* m : _rightMotors)
                m->resetPosition();
            encoder_rotation.setPosition(0, vex::rotationUnits::deg);
        }

    public:
        Enc_Odom(std::vector<vex::motor*> &leftMotors, std::vector<vex::motor*> &rightMotors, T horizon_r_motor, T vertical_r_motor,                 
                T horizon_offset, T vertical_offset, inertial& imu, rotation& encoder_rotation
                ) : _leftMotors(leftMotors), _rightMotors(rightMotors),horizon_r_motor(horizon_r_motor), vertical_r_motor(vertical_r_motor), horizon_offset(horizon_offset), vertical_offset(vertical_offset), imu(imu),  encoder_rotation(encoder_rotation), OMath(vertical_r_motor) {
        
            resetTotalDistance();
        }


        void EncOdomRun(){
            T LeftSideMotorPosition=0, RightSideMotorPosition = 0;
            T HorizonPosition = 0, VerticalPosition = 0;
            T LastHorizonPosition = 0, LastVerticalPosition = 0;
            T deltaHorizonPosition = 0, deltaVerticalPosition = 0;
            T DeltaHeading = 0;
            T localx = 0;
            T localy = 0;
            
            while(true) {

                LeftSideMotorPosition = 0;
                RightSideMotorPosition = 0;
                for(motor* m : _leftMotors) LeftSideMotorPosition += OMath.getRadians(m->position(deg)) / _leftMotors.size() * vertical_r_motor;
                for(motor* m : _rightMotors) RightSideMotorPosition += OMath.getRadians(m->position(deg)) / _rightMotors.size()* vertical_r_motor;
                VerticalPosition = (LeftSideMotorPosition + RightSideMotorPosition) / 2;

                HorizonPosition =  encoder_rotation.position(rotationUnits::deg) * horizon_r_motor;

                deltaHorizonPosition = HorizonPosition - LastHorizonPosition;
                deltaVerticalPosition = VerticalPosition - LastVerticalPosition;

                LastHorizonPosition = HorizonPosition;
                LastVerticalPosition = VerticalPosition;

                globalPoint.angle = OMath.getRadians(imu.angle());
                DeltaHeading = globalPoint.angle - prevGlobalPoint.angle;
                prevGlobalPoint.angle = globalPoint.angle;

                localx = 0;
                localy = 0;

                if(DeltaHeading < 0.001 && DeltaHeading > -0.001){
                    localx = deltaHorizonPosition;
                    localy = deltaVerticalPosition;
                }
                else
                {

                    localx = 2 * sin(DeltaHeading / 2) * (deltaHorizonPosition / (DeltaHeading + vertical_offset));
                    localy = 2 * sin(DeltaHeading / 2) * (deltaVerticalPosition / (DeltaHeading + horizon_offset));
                }

                globalPoint.x  = prevGlobalPoint.x + localy * sin(globalPoint.angle) + localx * cos(globalPoint.angle);
                globalPoint.y  = prevGlobalPoint.y + localy * cos(globalPoint.angle) - localx * sin(globalPoint.angle);
                prevGlobalPoint.x = globalPoint.x;
                prevGlobalPoint.y = globalPoint.y;
               
                // 调试信息打印
                //printf("x : %lf , y : %lf  , heading : %lf imu : %lf\n",globalPoint.x  ,globalPoint.y  , globalPoint.angle, imu.angle());
                // printf("GPS x : %lf cell , y : %lf cell , angle : %lf , rotation : %lf\n", GPS_.xPosition()/cell , GPS_.yPosition()/cell, GPS_.heading(),Math::getWrap360( imu.rotation()));
                this_thread::sleep_for(5);
            }

        }
        void setPosition(float newX, float newY, float newAngle = 114514) override{

            prevGlobalPoint.x = newX;
            prevGlobalPoint.y = newY;
            
            globalPoint.x = newX;
            globalPoint.y = newY;
            if(fabs(newAngle - 114514)>1){
                globalPoint.angle = newAngle;
                prevGlobalPoint.angle = newAngle;
            }
            
        }
        void executePosition() override{
            EncOdomRun();
        }
    };

}