#include "pidControl.hpp"

namespace tjulib
{   

    bool pidControl :: overflag(){

        if( cnt >= params->stop_num ){
            return true;
        }else{ return false; }
    }

    void pidControl::reset(){
        P = 0;
        I = 0;
        D = 0;
        integral = 0;
        derivative = 0;
        error = 0;
        lastError = 0;
        first_time = true;
    }

    void pidControl::resetpid(){
        P = 0;
        I = 0;
        D = 0;
        integral = 0;
        derivative = 0;
        error = 0;
        lastError = 0;
        cnt =  0;
        first_time = true;
    }

    void pidControl::resetparam(pidParams *params_){
        this->params = params_; 
    }

    T pidControl::pidCalcu(T target, T maxSpeed, T feedback)
    {
        error = target - feedback;
        P = params->kp * error;
        
        if (first_time){
            first_time = false;
            lastError = error;
            integral = 0;
        }
        
        derivative = error - lastError;
        lastError = error;

        D = params->kd * derivative;
        
        if (fabs(P) >=  singleP){
            integral = 0;
        }
        else{
            integral += error;
            if (fabs(integral) * params->ki > 25){
                if (integral >= 0)
                    integral = 25 / params->ki;
                else
                    integral = -25 / params->ki;
            }
        }

        if (integral * error < 0 || fabs(error) <= params->errorThreshold)
            integral = 0;
        
        I = integral * params->ki;      

        T speed = P + I + D;

        if (speed > maxSpeed){
            speed = maxSpeed;
        }
        if (speed < -maxSpeed){
            speed = -maxSpeed;
        }

        if (speed > 0 && speed < params->minSpeed)
        {
            speed = params->minSpeed;
        }
        if (speed < 0 && speed > -params->minSpeed)
        {
            speed = -params->minSpeed;
        }

        //printf("P: %lf I: %lf D: %lf speed: %lf \n, max : %lf, min : %lf \n", P, I, D, speed, maxSpeed, params->minSpeed);
    
        return speed;
    }
};