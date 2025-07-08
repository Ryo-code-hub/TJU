#pragma once
// 鍚敤鎵嬪姩PID鍒欐墦寮€锛屼笉鍚敤鍒欑洿鎺ユ敞閲婃帀
//#define ManualPID
#include "vex.h"
#include "basechassis.hpp"
#include "tjulib-position/PositionStrategy.hpp"
#include "pidControl.hpp"
#include <cmath>
extern double zero_drift_error;
// extern GPS gps_;
namespace tjulib
{
    using namespace vex;

    class ChassisMotionFunc{
    protected:
        Position *position = NULL;
        const T PI = 3.14159265358979323846;
        const T toDegrees = 180.0 / PI; // 锟斤拷锟饺筹拷锟皆革拷锟斤拷锟斤拷转为锟角讹拷
        const T r_motor = 0;
    protected:

        // 璁＄畻杞悜鏈€浼樿宸
        T optimalTurnAngle(T targetAngle, T currentAngle){
            return fabs(targetAngle - currentAngle) <= 180 ?
                        targetAngle - currentAngle :
                        (targetAngle - currentAngle) >= 0 ? (targetAngle - currentAngle) - 360 : (targetAngle - currentAngle) + 360;
        }

        // 鑾峰緱涓ょ偣璺濈
        T GetDistance(Point p1, Point p2){
            return sqrt((p2.x-p1.x)*(p2.x-p1.x) + (p2.y-p1.y)*(p2.y-p1.y));
        }
        
        // 鑾峰緱褰撳墠浣嶇疆鍧愭爣鍜岀洰鏍囩殑璺濈
        //宸€熷畾浣嶆硶
        T GetDistance(Point target) {
            Point car = position->globalPoint;
            return GetDistance(car, target);
        }

        // 鑾峰緱涓ょ偣涔嬮棿鐨勫す瑙�(x涓烘鏂瑰悜)
        T getDegree(Point target)
        {
            T relativeX = target.x - position->globalPoint.x;
            T relativeY = target.y - position->globalPoint.y;
            // T relativeX = target.x -  gps_x;
            // T relativeY = target.y - gps_y;

            T deg = toDegrees * atan2(relativeY, relativeX);
            
            if((relativeX > 0 && relativeY > 0) || (relativeX < 0 && relativeY > 0))
                deg += 0;
            else if((relativeX > 0 && relativeY < 0) || (relativeX < 0 && relativeY < 0))
                deg += 360;
            else
                ;
            return deg;
        }

        // 鑾峰緱涓ょ偣涔嬮棿鐨勫す瑙�(x涓烘鏂瑰悜)
        T getDegree(Point pt_1, Point pt_2)
        {
            T relativeX = pt_2.x - pt_1.x;
            T relativeY = pt_2.y - pt_1.y;

            T deg = toDegrees * atan2(relativeY, relativeX);
            
            if((relativeX > 0 && relativeY > 0) || (relativeX < 0 && relativeY > 0))
                deg += 0;
            else if((relativeX > 0 && relativeY < 0) || (relativeX < 0 && relativeY < 0))
                deg += 360;
            else
                ;
            return deg;
        }


        // 鑾峰緱鏈哄櫒浜鸿嚜宸辩殑鐩稿鍧愭爣绯讳笅鑸悜瑙掞紙涓庡畾浣峵arget缁撳悎浣跨敤锛�
        T getLocalDegree(Point target){
            // 璁＄畻涓ょ偣杩炵嚎涓巠杞存鏂瑰悜涔嬮棿鐨勫す瑙�(0~360掳)
            T deg = 90 - getDegree(target);
            if (deg < 0)
                deg += 360;
            // 杞崲鍒扮浉瀵瑰潗鏍囩郴涓嬶紝鐢变簬position瀛樼殑鏄姬搴﹀埗锛屽洜姝よ杞崲鎴愯搴﹀€�
            deg = deg  - position->globalPoint.angle/ PI * 180;
            if (deg < 0)
                deg += 360;
            return deg;
        }

        // 灏唝杞存鏂瑰悜鐨勮浆鎹负x杞存鏂瑰悜鐨�
        T convert_yZero_to_xZero(T theta_y){
            T deg = 90 - theta_y;
            if (deg < 0)
                deg += 360;

            return deg;
        }

    // 璁＄畻涓や釜鍚戦噺涔嬮棿鐨勫す瑙�, AB浠ｈ〃璧峰锛孋D浠ｈ〃缁堟锛涙柟鍚戣瀹氫负椤烘椂閽�
    double vectorAngle(const Point& A, const Point& B, const Point& C, const Point& D) {
        // 璁＄畻鍚戦噺AB鍜屽悜閲廋D
        Point vectorAB = {B.x - A.x, B.y - A.y};
        Point vectorCD = {D.x - C.x, D.y - C.y};

        // 璁＄畻鐐圭Н鍜屾ā
        double dot = vectorAB.x * vectorCD.x + vectorAB.y * vectorCD.y;
        double magAB = sqrt(vectorAB.x * vectorAB.x + vectorAB.y * vectorAB.y);
        double magCD = sqrt(vectorCD.x * vectorCD.x + vectorCD.y * vectorCD.y);

        // 璁＄畻澶硅鐨勪綑寮﹀€�
        double cosTheta = dot / (magAB * magCD);

        // 璁＄畻澶硅锛岀‘淇漜osTheta鍦╗-1,1]鑼冨洿鍐咃紝闃叉璁＄畻acos鏃跺嚭鐜伴敊璇�
        cosTheta = std::max(-1.0, std::min(1.0, cosTheta));
        double theta = acos(cosTheta);

        // 灏嗗姬搴﹁浆鎹负搴�
        return theta * toDegrees;
    }

    public:
        ChassisMotionFunc(Position *_position, const T _r_motor)
            : position(_position), r_motor(_r_motor){};
    };


    class BaseChassis : public ChassisMotionFunc{
    private:
        T current_yaw = 0;
        T initial_yaw = 0;
        
    protected:
        vex::brakeType btype = vex::brakeType::brake;       // 鍋滄绫诲瀷杩欓噷榛樿璁剧疆涓虹殑鏄痓rake
        std::vector<std::vector<vex::motor*>*> &chassisMotors;
        pidControl *motorpidControl = NULL; // 杞瓙鐢垫満pid鎺у埗鍣�

    public: 
        
        BaseChassis(std::vector<std::vector<vex::motor*>*> &_chassisMotors, pidControl *_motorpidControl, Position *_position, T _r_motor)
            : ChassisMotionFunc(_position, _r_motor), chassisMotors(_chassisMotors),  motorpidControl(_motorpidControl){}

        virtual ~BaseChassis() {}


        // pid鎺у埗鐨勮疆瀛愬畾閫熸棆杞�
        virtual void motorspin(motor *motor, T speed, T maxspeed,T respondTime = 100, T gaptime = 20) = 0;

        // 璁剧疆鍋滄绫诲瀷 : brake coast hold
        virtual void setBrakeType(vex::brakeType brake_type) = 0;
        
        // 鎬ュ埞 : 涓巗etBrakeType涓€璧烽厤鍚堜娇鐢�
        virtual void setStop(vex::brakeType type) = 0;

        // 鏃燩ID鐗堟湰鎵嬪姩鎺у埗
        virtual void ManualDrive_nonPID() = 0;

        // PID鐗堟湰鎵嬪姩鎺у埗
        virtual void ManualDrive_PID() = 0;

    };

} // namespace tjulib
