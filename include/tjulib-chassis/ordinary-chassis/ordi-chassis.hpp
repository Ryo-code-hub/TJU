#pragma once
#include "tjulib-chassis/ordinary-chassis/ordi-straight.hpp"
#include "tjulib-chassis/ordinary-chassis/ordi-cur.hpp"
#include "tjulib-chassis/ordinary-chassis/ordi-action.hpp"
#include "tjulib-chassis/ordinary-chassis/ordi-avmove.hpp"

namespace tjulib
{
    using namespace vex;

    class Ordi_SmartChassis : public Ordi_AVmove{
    public:
        Ordi_SmartChassis(std::vector<std::vector<vex::motor*>*> &_chassisMotors, pidControl *_motorpidControl, Position*_position, const T _r_motor,
         pidControl *curpid, pidControl *fwdpid, pidControl *turnpid,T car_width, PurePursuit *ppcontrol,
         pidControl *pixel_turn_Control = NULL, pidControl *pixel_fwd_Control = NULL)
            : Ordi_BaseChassis(_chassisMotors, _motorpidControl, _position, _r_motor), 
            Ordi_CurChassis(_chassisMotors, _motorpidControl, _position, _r_motor, fwdpid, turnpid, curpid, car_width, ppcontrol),
            Ordi_StraChassis(_chassisMotors, _motorpidControl, _position, _r_motor, fwdpid, turnpid),
            Ordi_Action(_chassisMotors, _motorpidControl, _position, _r_motor, curpid, fwdpid, turnpid, car_width,  ppcontrol),
            Ordi_AVmove(_chassisMotors, _motorpidControl, _position, _r_motor, curpid, fwdpid, turnpid, car_width, ppcontrol, pixel_turn_Control, pixel_fwd_Control)
        {};
    };
};