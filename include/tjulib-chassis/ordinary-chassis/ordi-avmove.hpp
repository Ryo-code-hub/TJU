#pragma once
#include "tjulib-chassis/ordinary-chassis/ordi-base.hpp"



namespace tjulib
{
    using namespace vex;

    class Ordi_AVmove : virtual public Ordi_Action
    {
        protected:
        pidControl *pixel_turn_Control = NULL;
        pidControl *pixel_fwd_Control = NULL;

        public:
        Ordi_AVmove(std::vector<std::vector<vex::motor *> *> &_chassisMotors, pidControl *_motorpidControl, Position *_position, 
            const T _r_motor,  pidControl *curpid, pidControl *fwdpid, pidControl *turnpid, T car_width, PurePursuit *ppcontrol, 
            pidControl *_pixel_turn_Control, pidControl* _pixel_fwd_Control) : 
            Ordi_BaseChassis(_chassisMotors, _motorpidControl, _position, _r_motor), 
            Ordi_CurChassis(_chassisMotors, _motorpidControl, _position, _r_motor, fwdpid, turnpid, curpid, car_width, ppcontrol),
            Ordi_StraChassis(_chassisMotors, _motorpidControl, _position, _r_motor, fwdpid, turnpid),
            Ordi_Action(_chassisMotors, _motorpidControl, _position, _r_motor, curpid, fwdpid, turnpid, car_width,  ppcontrol),
            pixel_turn_Control(_pixel_turn_Control), pixel_fwd_Control(_pixel_fwd_Control) {}

        void turncenter(aivision& AV, T maxSpeed, double maxtime_ms, aivision::aiobjdesc b_ring, bool stake = 0)
        {
            timer mytime;
            mytime.clear();
            T finalTurnSpeed = b;
            T error = 160 - AV.objects[0].centerX;
            pixel_turn_Control->resetpid();
            int cnt = 0;
            int no_object_cnt = 0;
            T k = pixel_turn_Control->params->kp;
            T minSpeed = stake == 0 ? turn_minSpeed_without_stake : turn_minSpeed_with_stake;
            T b = minSpeed - k * 30;
            printf("k = %f, b = %f, minSpeed = %f, maxSpeed = %f\n", k, b, minSpeed, maxSpeed);
            while ( !pixel_turn_Control->overflag()||fabs(error) > 5)
            {
                if (mytime.time(msec) >= maxtime_ms)
                {
                    printf("TLE\n");
                    break;
                }

                if (std::fabs(error) < pixel_turn_Control->params->errorThreshold && std::fabs(finalTurnSpeed) <=minSpeed)
                {
                    pixel_turn_Control->cnt++;
                }
                AV.takeSnapshot(b_ring);
                if(AV.objectCount)
                {
                    T cx = AV.objects[0].centerX;
                    T cy = AV.objects[0].centerY;
                    error = (160 - AV.objects[0].centerX);
                    printf("cx = %f, cy = %f, error = %f\n", cx, cy, error);
                }
                else
                {
                    printf("No object, cbt = %d\n",++no_object_cnt);
                    error = 30;
                    VRUN(minSpeed, -minSpeed);
                    if(no_object_cnt>=5)
                    {
                        break;
                    }
                }
                finalTurnSpeed = - pixel_turn_Control->pidCalcu(error, maxSpeed); // Plug angle into turning PID and get the resultant speed
                printf("finalTurnSpeed = %f\n", finalTurnSpeed);
                if(finalTurnSpeed > 0)//正向
                {
                    if(std::fabs(error) >= 30) 
                    {
                        finalTurnSpeed += b;
                        if
                        (
                            finalTurnSpeed > maxSpeed
                        )
                        {
                            finalTurnSpeed = maxSpeed;
                        }
                    }
                    else
                    {
                        finalTurnSpeed = minSpeed * (std::fabs(error)/30.0) * (std::fabs(error)/30.0) * (std::fabs(error)/30.0);
                    }
                }
                else
                {
                    if(std::fabs(error) >= 30) 
                    {
                        finalTurnSpeed -= b;
                        if
                        (
                            finalTurnSpeed < -maxSpeed
                        )
                        {
                            finalTurnSpeed = -maxSpeed;
                        }
                    }
                    else
                    {
                        finalTurnSpeed = - minSpeed * (std::fabs(error) >= 30) * (std::fabs(error)/30.0) * (std::fabs(error)/30.0);
                    }
                }
                printf("finalTurnSpeed = %f\n", finalTurnSpeed);
                VRUN(finalTurnSpeed, -finalTurnSpeed);
                task::sleep(50);
            }
            printf("jump\n");
            VRUN(0, 0);
            setStop(vex::brakeType::brake);
        }

        void turnaround(aivision& AV,aivision::aiobjdesc b_ring,T Speed, double maxtime_ms)
        {
            timer mytime;
            mytime.clear();
            while(mytime.time(msec) <= maxtime_ms)
            {
                AV.takeSnapshot(b_ring);
                if(AV.objectCount)
                {
                    printf("already find\n");
                    break;
                }
                VRUN(Speed,-Speed);
                task::sleep(50);
            }
            VRUN(0, 0);
            setStop(vex::brakeType::brake);
        }

        
        void pixel_move(aivision& AV, T maxSpeed, double maxtime_ms,aivision::aiobjdesc b_ring, bool stake = 0)
        {
            timer mytime;
            mytime.clear();
            T finalFwdSpeed;
            T error = 150 - AV.objects[0].centerY;
            T minSpeed = stake == 0 ? fwd_minSpeed_without_stake : fwd_minSpeed_with_stake;
            pixel_fwd_Control->resetpid();
            int no_object_cnt = 0;
            while ( !pixel_fwd_Control->overflag()||fabs(error) > 5)// If within acceptable distance, PID output is zero.
            {

                if (mytime.time(msec) >= maxtime_ms)
                {
                    printf("TLE\n");
                    break;
                }
                if (std::fabs(error) < pixel_fwd_Control->params->errorThreshold && std::fabs(finalFwdSpeed) <= minSpeed)
                {
                    pixel_fwd_Control->cnt++;
                }
                AV.takeSnapshot(b_ring);
                if(AV.objectCount)
                {
                    T cy = AV.objects[0].centerY;
                    error = 150 - AV.objects[0].centerY;
                    printf("centerY: %.2lf\n", cy);
                }
                else
                {
                    printf("No object, cnt = %d\n",++no_object_cnt);
                    error = error * 0.1;
                    if(no_object_cnt>=3)
                    {
                        break;
                    }
                }
                finalFwdSpeed = pixel_fwd_Control->pidCalcu(error, maxSpeed);
                printf("finalFwdSpeed = %f\n", finalFwdSpeed);
                finalFwdSpeed += minSpeed;
                if(finalFwdSpeed > maxSpeed)
                {
                    finalFwdSpeed = maxSpeed;
                }
                printf("finalFwdSpeed = %f\n", finalFwdSpeed);
                VRUN(finalFwdSpeed, finalFwdSpeed);
                task::sleep(50);
            }
            VRUN(0, 0);
            setStop(vex::brakeType::brake);
        }

        void pixel_trun_move(aivision& AV, T maxfwdSpeed, T maxturnSpeed, double maxtime_ms,aivision::aiobjdesc b_ring, bool stake = 0)
        {
            timer mytime;
            mytime.clear();
            T finalFwdSpeed;

            T finalTurnSpeed;

            T fwd_error = 150 - AV.objects[0].centerY;
            T turn_error = 160 - AV.objects[0].centerX;

            pixel_turn_Control->resetpid();
            pixel_fwd_Control->resetpid();
            int no_object_cnt = 0;

            T fwd_minSpeed = stake == 0 ? fwd_minSpeed_without_stake : fwd_minSpeed_with_stake;
            T turn_minSpeed = stake == 0 ? ft_minSpeed_without_stake : ft_minSpeed_with_stake;

            T k = pixel_turn_Control->params->kp;
            T b = turn_minSpeed - k * 30;

            while(1)
            {
                if (mytime.time(msec) >= maxtime_ms)
                {
                    printf("TLE\n");
                    break;
                }
                if (std::fabs(fwd_error) < pixel_fwd_Control->params->errorThreshold && std::fabs(finalFwdSpeed) <= fwd_minSpeed)
                {
                    pixel_fwd_Control->cnt++;
                }
                if (std::fabs(turn_error) < pixel_turn_Control->params->errorThreshold && std::fabs(finalTurnSpeed) <= turn_minSpeed)
                {
                    pixel_turn_Control->cnt++;
                }
                AV.takeSnapshot(b_ring);
                if(AV.objectCount)
                {
                    T cx = AV.objects[0].centerX;
                    T cy = AV.objects[0].centerY;
                    turn_error = 160 - AV.objects[0].centerX;
                    fwd_error = 150 - AV.objects[0].centerY;
                }
                else
                {
                    printf("No object, cnt = %d\n",++no_object_cnt);
                    if(no_object_cnt>=5)
                    {
                        break;
                    }
                }

                finalTurnSpeed = - pixel_turn_Control->pidCalcu(turn_error, maxturnSpeed);
                finalFwdSpeed = pixel_fwd_Control->pidCalcu(fwd_error, maxfwdSpeed);

                if(finalTurnSpeed > 0)//正向
                {
                    if(std::fabs(turn_error) >= 30) 
                    {
                        finalTurnSpeed += b;
                        if
                        (
                            finalTurnSpeed > maxturnSpeed
                        )
                        {
                            finalTurnSpeed = maxturnSpeed;
                        }
                    }
                    else
                    {
                        finalTurnSpeed = turn_minSpeed * (std::fabs(turn_error)/30.0) * (std::fabs(turn_error)/30.0) * (std::fabs(turn_error)/30.0);
                    }
                }
                else
                {
                    if(std::fabs(turn_error) >= 30) 
                    {
                        finalTurnSpeed -= b;
                        if
                        (
                            finalTurnSpeed < -maxturnSpeed
                        )
                        {
                            finalTurnSpeed = -maxturnSpeed;
                        }
                    }
                    else
                    {
                        finalTurnSpeed = - turn_minSpeed * (std::fabs(turn_error) >= 30) * (std::fabs(turn_error)/30.0) * (std::fabs(turn_error)/30.0);
                    }
                }
                printf("finalTurnSpeed = %f\n", finalTurnSpeed);


                finalFwdSpeed += fwd_minSpeed;
                if(finalFwdSpeed > maxfwdSpeed)
                {
                    finalFwdSpeed = maxfwdSpeed;
                }
                printf("finalFwdSpeed = %f\n", finalFwdSpeed);

                VRUN(finalFwdSpeed + finalTurnSpeed, finalFwdSpeed - finalTurnSpeed);
                task::sleep(50);
            }

            VRUN(0, 0);
            setStop(vex::brakeType::brake);
        }
    };
};