#pragma once
#include "tjulib-chassis/ordinary-chassis/ordi-straight.hpp"
#include "tjulib-motionplanner/tjulib-actionplanner/purepursuit.hpp"

extern double zero_drift_error;
namespace tjulib
{
    using namespace vex;
    class Ordi_CurChassis : virtual public Ordi_StraChassis{
    protected:
        T b; // car width
        pidControl *circleControl = NULL;
        PurePursuit *ppcontrol = NULL;

    private:
        T degreesToRadians(T degrees) { return degrees * M_PI / 180.0; }
        int sgn(T num) { return num > 0 ? 1 : -1; }

    public:
        Ordi_CurChassis(std::vector<std::vector<vex::motor*>*> &_chassisMotors, pidControl *_motorpidControl, Position*_position, const T _r_motor, pidControl *_fwdpid, pidControl *_turnpid, pidControl *cur_pid, T car_width, PurePursuit *_ppcontrol):
         Ordi_BaseChassis(_chassisMotors, _motorpidControl, _position, _r_motor), Ordi_StraChassis(_chassisMotors, _motorpidControl, _position, _r_motor, _fwdpid, _turnpid), circleControl(cur_pid), b(car_width), ppcontrol(_ppcontrol){}

        // 计算转向算子,事实上这个算子应该是一个接近固定的值,因为他可以用一个定圆的半径+车宽俩常量控制，而且通过曲线控制可以保证车沿着定圆运动
        T GetCircleControlGamma(T targetDeg, T currentAngle, T distance){
            // 控制差角
            T delta_theta = targetDeg - currentAngle;
              printf("delta_theta: %lf\n",delta_theta);
            //  printf("t1:%lf\n",(double)(b/distance));
            //  printf("sin:%lf\n",sin((delta_theta/ 180 * 3.14159 *0.5 )));
            // 计算算子，最后一小段因为很小，直接计算会出现一些问题，因此考虑直接返回0了
            if(std::fabs(delta_theta)<2){
                return 0;
            }else{
                return (double)(b/distance) * (double)sin((delta_theta/ 180 * 3.14159 *0.5 ));
            }
        
        }
        // 圆弧控制的设计需求是溜边走
        //圆弧移动控制：参数：目标角度target_angle，距离distance,车横向宽度car_width，最大控制速度maxSpeed，最大控制时间maxtime_ms，方向fwd（正方向1是向前进）
        // 有个小bug还没有修复，就是现在只能走小圆弧不能走大圆，走的方向一定要和转角匹配
        void CircleTurnMove(T target_angle, T distance, T maxSpeed, double maxtime_ms, int fwd = 1){
            timer mytime;
            mytime.clear();
            double totaltime = 0;
            T finalTurnSpeed = 20;

            double targetDeg = Math::getWrap360(target_angle); // Obtain the closest angle to the target position
            double currentAngle = Math::getWrap360(imu.angle());

            double prev_speed = finalTurnSpeed;

            int init =0;
            
            T error = optimalTurnAngle(targetDeg, currentAngle);
            
            // 零误差漂移修正0
            currentAngle = imu.angle() - zero_drift_error;

            T gamma = 0; // 转向算子

            // 计算转向算子,转向算子是一个恒定值，因此只要一开始计算一次即可
            gamma = GetCircleControlGamma(error, 0, distance);
            printf("\ngamma:%lf\n", gamma);
            circleControl->resetpid();

            //  圆弧转向控制
            while (!circleControl->overflag() || (fabs(error) >= 2)) // If within acceptable distance, PID output is zero.
            {
                //printf("gamma: %lf",(double)(car_width/distance)*sin(3.14159*0.5*(targetDeg-currentAngle)/180));
                // printf("targetDeg: %f \n", targetDeg);
                // printf("currentAngle: %f \n", currentAngle);
                // printf("speed: %f \n", finalTurnSpeed);
                // printf("cnt: %d \n", cnt);
                // printf("error: %f \n", std::fabs(targetDeg - currentAngle));
                // 最大时间限制
                if(totaltime=mytime.time(msec)>=maxtime_ms){
                    break;
                }
                // 震荡回调控制
                if(std::fabs(error) < circleControl->params->errorThreshold && finalTurnSpeed <= circleControl->params->minSpeed){
                    circleControl->cnt++;
                }
                
                // 零误差漂移修正
                currentAngle = imu.angle() - zero_drift_error;
                
                // 角度修正，通过角度修正，一方面把target和current两个angle都变换到-360~360之间，另一方面也变换为控制目标差值直接target-current的情况
                error = optimalTurnAngle(targetDeg, currentAngle);
                
                // Plug angle into turning PID and get the resultant speed
                finalTurnSpeed = circleControl->pidCalcu(error, maxSpeed);
                // 反向调整限速(我们不希望回调的时候会回太快，要不然震荡会很猛烈)
                if(finalTurnSpeed*prev_speed<0&& init > 0){
                    maxSpeed *= 0.2;
                }
               // printf("gamma:%lf tartgetDeg:%lf currentAngle:%lf\n", gamma,targetDeg,currentAngle);
                init = 1;
                // 更新速度
                prev_speed = finalTurnSpeed;
                if(!fwd){ finalTurnSpeed = -finalTurnSpeed; }
                VRUN((1+gamma)*finalTurnSpeed, (1-gamma)*finalTurnSpeed);
                task::sleep(2);
            }
            printf("out\n");
            circleControl->resetpid();

            VRUN(0, 0);
            setStop(vex::brakeType::brake);
        }
        
        void CurPIDMove(Point target, T maxSpeed, T maxtime_ms, int fwd = 1){
            T distance = GetDistance(target);
            T target_angle = target.angle;
            CircleTurnMove(target_angle, distance, maxSpeed, maxtime_ms, fwd);

        }

        /*= 一些用于计算算子gamma的参量，gamma算子要持续不断地在循环中更新 =*/
        T CalcuGamma(Point target){
            // 当当前车头的朝向（转换成与x轴正方向的夹角，方便运算）
            T global_alpha_deg = convert_yZero_to_xZero(imu.angle());
            T k =  2 * cos(global_alpha_deg / toDegrees) / sin(global_alpha_deg / toDegrees) ;// 公式里面的一项系数而已    
            // 计算曲率圆圆心点坐标
            Point  O;
            T x0 = position->globalPoint.x;
            T y0 = position->globalPoint.y;
            T xt = target.x;
            T yt = target.y;
            O.x = x0 - (((xt - x0) * (xt - x0) + (yt - y0) * (yt - y0)) / (k * (yt - y0) - 2 * (xt - x0)));
            O.y = y0 + 0.5 * ((k * (xt - x0) * (xt - x0) + k * (yt - y0) * (yt - y0)) / (k * (yt - y0) - 2 * (xt - x0)));
            T d = sqrt((x0 - xt) * (x0 - xt) + (y0 - yt) * (y0 - yt));
            // 传入参数获取角度
            
            T theta_deg_origin = convert_yZero_to_xZero(getDegree(O, position->globalPoint));
            T theta_deg_dest = convert_yZero_to_xZero(getDegree(O, target));
            T theta_deg = optimalTurnAngle(theta_deg_dest, theta_deg_origin);
            // printf("theta_deg:%lf\n", theta_deg);
            // 计算gamma 左轮+ 右轮- 这里有疑问
            T gamma = 1.5 * (car_width * sin(0.5 * theta_deg / toDegrees)) / (d); 
            // printf("gamma:%lf\n", gamma);
            return gamma;
        }

        // T CalcuGamma2(Point target){
        //     // 当当前车头的朝向（转换成与x轴正方向的夹角，方便运算）
        //     T global_alpha_deg = convert_yZero_to_xZero(imu.angle());
        //     Point  O;
        //     T x0 = position->globalPoint.x;
        //     T y0 = position->globalPoint.y;
        //     T xt = target.x;
        //     T yt = target.y;
        //     T d = sqrt((x0 - xt) * (x0 - xt) + (y0 - yt) * (y0 - yt));
        //     T k1 =  - 1.0 /( (yt - y0) / (xt - x0) );
        //     T k2 =  - 1.0 / tan(global_alpha_deg / toDegrees);
        //     T half_theta =  atan2((k1-k2) / (1 + k1 * k2),1.0)  * toDegrees;
        //     T theta_deg = 2 * half_theta;
        //     printf("theta_deg2:%lf\n", theta_deg);
        //     // 计算gamma 左轮+ 右轮- 这里有疑问
        //     T gamma = (car_width * sin(0.5 * theta_deg / toDegrees)) / (d); 
        //     printf("gamma2:%lf\n", gamma);
        //     return gamma;
        // }

        /*========================================================
        
            设计思路：
                坐标位置的距离用于计算error，从而导出一个速率大小量
                而速度的方向则由gamma算子进行控制

        ==========================================================*/
        // maxSpeed推荐速度不要超过60
        void RotMoveToTarget(Point target, T maxSpeed, T maxtime_ms, int back = 1, int continual = 0, T max_gamma = 2){
            // 先计算相对夹角，确定是否需要先进行一次强制转向对齐（前方的直接走，要是在后方需要先进性一次强制对齐）
            T relativeDeg = getLocalDegree(target);
            if(!back){
                relativeDeg = fabs(180 - relativeDeg);
            }
            if(relativeDeg > 60 && relativeDeg < 300){
                Ordi_StraChassis::turnToTarget(target, maxSpeed, maxtime_ms, 1, back);
            }
              
            timer mytime;
            mytime.clear();
            double totaltime = 0;

            T finalTurnSpeed = 20;
            T prev_speed = finalTurnSpeed;
            int init =0;
            
            T error = GetDistance(position->globalPoint, target);
            T last_error = error;
            // T gamma = CalcuGamma(target); // 转向算子
            // printf("\ngamma:%lf\n", gamma);
            T gamma = CalcuGamma(target); // 转向算子
            // printf("\ngamma2:%lf\n", gamma);

            circleControl->resetpid();

            //  圆弧转向控制
            while (!circleControl->overflag() && (fabs(error) >= 2)) // If within acceptable distance, PID output is zero.
            {
                //printf("gamma: %lf",(double)(car_width/distance)*sin(3.14159*0.5*(targetDeg-currentAngle)/180));
                //printf("targetDeg: %f \n", targetDeg);
                //printf("currentAngle: %f \n", currentAngle);
                //printf("speed: %f \n", finalTurnSpeed);
                //printf("cnt: %d \n", cnt);
                //printf("error: %f \n", std::fabs(targetDeg - currentAngle));
                // printf("error: %lf\n",error);
                // 最大时间限制
                if(totaltime=mytime.time(msec)>=maxtime_ms) {
                    break;
                }

                // 震荡回调控制
                if(std::fabs(error) < circleControl->params->errorThreshold && finalTurnSpeed <= circleControl->params->minSpeed){
                    circleControl->cnt++;
                }
                
                // 角度修正，通过角度修正，一方面把target和current两个angle都变换到-360~360之间，另一方面也变换为控制目标差值直接target-current的情况
                error = GetDistance(position->globalPoint, target);
                printf("globalPoint:%lf,%lf\n", position->globalPoint.x, position->globalPoint.y);
                printf("error:%lf\n", error);
                // gamma = CalcuGamma(target); // 转向算子
                gamma =  CalcuGamma(target);
                relativeDeg = getLocalDegree(target);
                if(!back){
                    relativeDeg = fabs(180 - relativeDeg);
                }
                // Plug angle into turning PID and get the resultant speed
                finalTurnSpeed = circleControl->pidCalcu(error, maxSpeed);

                // 反向调整限速(我们不希望回调的时候会回太快，要不然震荡会很猛烈)
                if(finalTurnSpeed*prev_speed < 0 && init > 0){
                    maxSpeed *= 0.9;
                }

                init = 1;

                // 出现后方点过调
                if(relativeDeg > 90 && relativeDeg < 270){
                    finalTurnSpeed = 0;
                    break;
                }

                // 更新速度
                prev_speed = finalTurnSpeed;
                if(!back){ 
                    finalTurnSpeed = -finalTurnSpeed; 
                    gamma = -gamma;
                }

                // 一个小trick，，限制幅度防止在终点附近出现太大的弯
                int flag = gamma > 0 ? 1 : -1;
                if(error < 10){
                    gamma = fabs(gamma) > 0.4 ? (flag * 0.4) : gamma; 
                }else{
                    gamma = fabs(gamma) > max_gamma ? (flag * max_gamma) : gamma;
                }
                printf("gamma_fixed:%lf\n", gamma);
                printf("finalTurnSpeed:%lf\n", finalTurnSpeed);
                VRUN((1 + gamma)*finalTurnSpeed, (1 - gamma)*finalTurnSpeed);

                last_error = error;

                task::sleep(5);
            }

            circleControl->resetpid();
           if(!continual){
                VRUN(0, 0);
                setStop(brake);
            }

        }

        void PathMove(std::vector<Point> path, T goal_pt_track_time = 100, T maxSpeed = 100, T maxtime_ms = 10000, T move_gaptime = 10 ,int fwd = 1, int back = 0){
            Point goal_point;
            bool intersectFound = false;
            int LastFoundIndex = 0;
            int preFoundIndex = -1;
            const T lookAheadDis = 18;
            int cnt = 0;
            const T errorThredhold = 3;
            timer time;
            time.clear();
            const Point startPoint = position->globalPoint; // 一开始的时候车辆的初始位置
           
            while(cnt <= 15){
                if(time.time(msec)>=maxtime_ms){
                    break;
                }
                if(fabs(GetDistance(position->globalPoint, path[path.size() - 1])) <= errorThredhold){
                    cnt++;
                }

                // new in 2025 / 2 / 27
                if (preFoundIndex == LastFoundIndex){
                    LastFoundIndex++;
                }

                if(LastFoundIndex == path.size() - 1 || fabs(GetDistance(position->globalPoint, path[path.size() - 1])) <= 2 * errorThredhold){       // 最后一段直接直线移动到目标点即可
                    // 计算跟踪path[path.size() - 1]时候的夹角
                    goal_point = path[LastFoundIndex];
                    T targetDeg = getDegree(position->globalPoint, path[LastFoundIndex]);
                    targetDeg = 90 - targetDeg;
                    if (targetDeg < 0){
                        targetDeg += 360;
                    }
                    // 调转车头方向
                    if(back){
                        targetDeg += 180;
                    }
                    targetDeg = Math::getWrap360(targetDeg);
                    goal_point.angle = targetDeg;

                    if(fabs(GetDistance(position->globalPoint, path[path.size() - 1])) <= 2 * errorThredhold || LastFoundIndex == path.size()-1){
                        goal_point.x = path[path.size() - 1].x;
                        goal_point.y = path[path.size() - 1].y;
                        goal_point.angle = path[LastFoundIndex].angle;
                        T targetDeg = getDegree(position->globalPoint, path[path.size() - 1]);
                        targetDeg = 90 - targetDeg;
                        if (targetDeg < 0){
                            targetDeg += 360;
                        }
                        // 调转车头方向
                        if(back){
                            targetDeg += 180;
                        }
                        goal_point.angle = targetDeg;
                    }
                     printf("222222222222 \n");
                    // 最后一段直接直线移动到目标点
                    RotMoveToTarget(goal_point, maxSpeed, 5000, 1, 0);
                     printf("pathmove : now_x= %lf, now_y = %lf, LastFoundIndex:%d\n", position->globalPoint.x, position->globalPoint.y, LastFoundIndex);
                    VRUN(0,0);
                    break;
                }else{  // 不是最后一段，要跟踪目标点
                    // 获取前视跟踪点
                    preFoundIndex = LastFoundIndex;
                    std::pair<Point, bool> result = ppcontrol->goal_pt_search(path, lookAheadDis, LastFoundIndex);
                    goal_point = result.first;
                    intersectFound = result.second;
                    // 对前视跟踪点进行追踪
                    printf("pathmove : now_x= %lf, now_y = %lf, LastFoundIndex:%d\n", position->globalPoint.x, position->globalPoint.y, LastFoundIndex);
                    T targetDeg = getDegree(position->globalPoint, goal_point);
                    targetDeg = 90 - targetDeg;

                    if (targetDeg < 0){
                        targetDeg += 360;
                    }
                    
                    // 调转车头方向
                    if(back){
                        targetDeg += 180;
                    }
                    targetDeg = Math::getWrap360(targetDeg);
                    goal_point.angle = targetDeg;

                   // printf("t_x : %lf, t_y : %lf, t_angle : %lf \n", goal_point.x , goal_point.y, goal_point.angle);
                    if(fabs(GetDistance(position->globalPoint, path[LastFoundIndex])) <= 1 * errorThredhold){
                        goal_point.x = path[LastFoundIndex].x;
                        goal_point.y = path[LastFoundIndex].y;
                        goal_point = path[LastFoundIndex];
                        T targetDeg = getDegree(position->globalPoint, path[LastFoundIndex]);
                        targetDeg = 90 - targetDeg;
                        if (targetDeg < 0){
                            targetDeg += 360;
                        }
                        // 调转车头方向
                        if(back){
                            targetDeg += 180;
                        }
                        goal_point.angle = targetDeg;
                        // 距离太近了也是直接移动到目标点（尽管可能不是最后一段）
                        RotMoveToTarget(goal_point, maxSpeed, move_gaptime, 1, 1); // 慢一点更容易靠近
   
                    }else{
                      //   printf("111111111 \n");
                        RotMoveToTarget(goal_point, maxSpeed, move_gaptime, 1, 1);
                    }

                }
                task::sleep(10);
            }
        }  
        
        /** 
      * @brief 使用 Boomerang算法，不断调整carrot点，最终达到以特定位姿移动到特定点的目标
      * @param PosTrack 定位，传入全局指针即可
      * @param target 目标点，包含x, y, angle, angle一定要传入，作为目标位姿角
      * @param dlead 动态调整缩放，范围：(0, 1]
      * @param distance_close 当robot距离target多少时，可以直接移动（不必再调整振荡）
      */  
        void BmrMoveToPose(Context* PosTrack, Point target, T maxSpeed, T maxtime_ms, T dlead, T distance_close, int back = 1, int continual = 1)
        {

            timer mytime;
            mytime.clear();
            double totaltime = 0;

            Point current(PosTrack->position->globalPoint.x, PosTrack->position->globalPoint.y, convert_yZero_to_xZero(imu.angle()));
            T d;
            
            T relativeDeg = getLocalDegree(target);

            T finalTurnSpeed = 20;
            T prev_speed = finalTurnSpeed;

            T error = current.distanceTo(target);
            T last_error = error;

            T gamma = CalcuGamma(target);
            
            circleControl->resetpid();
            
            target.angle = convert_yZero_to_xZero(target.angle); // 此处将targetangle的转角转换为x轴 0°极坐标系下角度
            T theta_rad = degreesToRadians(target.angle);

            bool gamma_stop = false;
            int signal = sgn(gamma);
            

            while (!circleControl->overflag() || (fabs(error) >= 2)){

                if ((totaltime = mytime.time(msec)) >= maxtime_ms ){
                    break;
                }

                if(std::fabs(error) < circleControl->params->errorThreshold && finalTurnSpeed <= circleControl->params->minSpeed){
                    circleControl->cnt++;
                }
                
                current = Point(PosTrack->position->globalPoint.x, PosTrack->position->globalPoint.y, convert_yZero_to_xZero(imu.angle()));
                // printf("current: (%lf, %lf, %lf)\n", current.x, current.y, convert_yZero_to_xZero(current.angle));
                d = current.distanceTo(target);

                // 计算临时趋向点carrot
                Point carrot(target.x - d * cos(theta_rad) * dlead, target.y - d * sin(theta_rad) * dlead);
                // printf("theta_rad : %lf\n", theta_rad);
                printf("carrot: (%lf, %lf) \n", carrot.x, carrot.y);
                printf("d = %lf \n", d);

                error = current.distanceTo(carrot);

                if (!gamma_stop)
                    gamma = CalcuGamma(carrot);

                relativeDeg = getLocalDegree(carrot);

                if (!back){
                    relativeDeg = fabs(180 - relativeDeg);
                }

                finalTurnSpeed = circleControl->pidCalcu(error, maxSpeed);

                if(relativeDeg > 90 && relativeDeg < 270){
                    finalTurnSpeed = 0;
                    break;
                }

                prev_speed = finalTurnSpeed;
                if(!back){ 
                    finalTurnSpeed = -finalTurnSpeed; 
                    gamma = -gamma;
                }

                
                // trick 由于最后robot行驶轨迹趋近于经过target点方向为目标方向的直线，因此在快要接近时，
                // 将gamma置0， 这样可以有效避免振荡
                if (d < distance_close){
                    gamma = 0;
                    gamma_stop = true;
                }

                printf("gamma : %lf \n", gamma);
                VRUN((1 + gamma / 2)*finalTurnSpeed, (1 - gamma / 2)*finalTurnSpeed);

                last_error = error;

                task::sleep(10);
            }

            circleControl->resetpid();
            if(!continual){
                VRUN(0, 0);
                setStop(brake);
            }
            
        }
    };

     // void ramsete_move(Point target, T maxSpeed, T maxtime_ms){

        //     T b = 1.0;
        //     T c = 0.5;
        //     T smallScale = 0.01;

        //     int cnt = 0 ;//记录震荡次数

        //     T vd,wd,k;
        //     T v,w;

        //     T tar_angle = target.angle / toDegrees;
        //     T now_angle = position->globalPoint.angle/toDegrees;

        //     T error_theta = tar_angle - now_angle;
        //     T error_x = cos(now_angle) * (target.x - position->globalPoint.x) + 
        //     sin(now_angle) * (target.y - position->globalPoint.y);
        //     T error_y = -sin(now_angle) * (target.x - position->globalPoint.x) + 
        //     cos(now_angle) * (target.y - position->globalPoint.y);

        //     vd = smallScale * error_x;
        //     wd = smallScale * error_theta;

        //     k = 2 * c * sqrt(wd * wd + b * vd * vd);

        //     v = vd * cos(error_theta) + k * error_x;
        //     w = wd + k * error_theta + b * vd * sin(error_theta) * error_y / (error_theta + smallScale);

        //     timer mytime;
        //     mytime.clear();
        //     double totaltime = 0;

        //     T finalTurnSpeed = 20;
        //     T prev_speed = finalTurnSpeed;
        //     int init =0;
            
        //     T error = GetDistance(position->globalPoint, target);
        //     T last_error = error;
        //     T gamma = CalcuGamma(target); // 转向算子
        //     printf("\ngamma:%lf\n", gamma);

        //     circleControl->resetpid();

        //     //  圆弧转向控制
        //     while (!circleControl->overflag() || (fabs(error) >= 2)) // If within acceptable distance, PID output is zero.
        //     {
        //         //printf("gamma: %lf",(double)(car_width/distance)*sin(3.14159*0.5*(targetDeg-currentAngle)/180));
        //         //printf("targetDeg: %f \n", targetDeg);
        //         //printf("currentAngle: %f \n", currentAngle);
        //         //printf("speed: %f \n", finalTurnSpeed);
        //         //printf("cnt: %d \n", cnt);
        //         //printf("error: %f \n", std::fabs(targetDeg - currentAngle));
        //         printf("error: %lf\n",error);
        //         // 最大时间限制
        //         if(totaltime=mytime.time(msec)>=maxtime_ms) {
        //             break;
        //         }

        //         // 震荡回调控制
        //         if(std::fabs(error) < circleControl->params->errorThreshold && finalTurnSpeed <= circleControl->params->minSpeed){
        //             circleControl->cnt++;
        //         }
                
        //         // 角度修正，通过角度修正，一方面把target和current两个angle都变换到-360~360之间，另一方面也变换为控制目标差值直接target-current的情况
        //         error = GetDistance(position->globalPoint, target);
        //         gamma = CalcuGamma(target); // 转向算子

        //         relativeDeg = getLocalDegree(target);
        //         if(!back){
        //             relativeDeg = fabs(180 - relativeDeg);
        //         }
        //         // Plug angle into turning PID and get the resultant speed
        //         finalTurnSpeed = circleControl->pidCalcu(error, maxSpeed);

        //         // 反向调整限速(我们不希望回调的时候会回太快，要不然震荡会很猛烈)
        //         if(finalTurnSpeed*prev_speed < 0 && init > 0){
        //             maxSpeed *= 0.9;
        //         }

        //         init = 1;

        //         // 出现后方点过调
        //         if(relativeDeg > 90 && relativeDeg < 270){
        //             finalTurnSpeed = 0;
        //             break;
        //         }

        //         // 更新速度
        //         prev_speed = finalTurnSpeed;
        //         if(!back){ 
        //             finalTurnSpeed = -finalTurnSpeed; 
        //             gamma = -gamma;
        //         }

        //         // 一个小trick，，限制幅度防止在终点附近出现太大的弯
        //         int flag = gamma > 0 ? 1 : -1;
        //         if(error < 10){
        //             gamma = fabs(gamma) > 0.4 ? (flag * 0.4) : gamma; 
        //         }else{
        //             gamma = fabs(gamma) > max_gamma ? (flag * max_gamma) : gamma;
        //         }
        //         // printf("gamma_fixed:%lf\n", gamma);
        //         // printf("finalTurnSpeed:%lf\n", finalTurnSpeed);
        //         VRUN((1 + gamma)*finalTurnSpeed, (1 - gamma)*finalTurnSpeed);

        //         last_error = error;

        //         task::sleep(10);
        //     }

        //     circleControl->resetpid();
        //    // if(!continual){
        //         VRUN(0, 0);
        //         setStop(brake);
        //    // }

        // }
};