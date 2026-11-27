#include "tim.h"
#include <math.h>
#include "FOC_utils.h"

#define PWM_Period 50
#define _PI 3.14159265359
#define _PI_2 1.57079632679
#define _PI_3 1.0471975512
#define _2PI 6.28318530718
#define _3PI_2 4.71238898038
#define _PI_6 0.52359877559
#define _SQRT3 1.73205080757

/******************************************************************************/
float voltage_power_supply;
float sensor_offset=0;
float zero_electric_angle=0;
extern float Ta,Tb,Tc;
/******************************************************************************/
// normalizing radian angle to [0,2PI]
float _normalizeAngle(float angle)
{
  float a = fmod(angle, _2PI);                     //fmod()הء֣˽ȡģ
  return a >= 0 ? a : (a + _2PI);
}
/******************************************************************************/
//FOCۋфگ˽úˤɫUdbUqۍ֧އ׈ìˤԶPWM
void setPhaseVoltage(float Uq, float Ud, float angle_el)
{
	float Uref;
	uint32_t sector;
	float T0,T1,T2;
	float Ta_local,Tb_local,Tc_local;
	float U_alpha,U_beta;
	
	angle_el =_normalizeAngle(angle_el);                    //֧އ׈Ҫ׼ۯ՚~0,2pi

	U_alpha=Ud*_cos(angle_el)-Uq*_sin(angle_el);            //״parkҤۻ
	U_beta=Ud*_sin(angle_el)+Uq*_cos(angle_el);
	
	Uref=_sqrt(U_alpha*U_alpha + U_beta*U_beta) / voltage_power_supply;
	
	if(Uref> 0.577)Uref= 0.577;                     			//¹ҟюքŚȐԲ(SVPWMخճһʧ֦ѽת֧ѹʸسֵ)ٹۅ3/3
	if(Uref<-0.577)Uref=-0.577; 
	
	if(Uq>0)
	  angle_el =_normalizeAngle(angle_el+_PI_2);            //ݓ90׈۳ˇӎ߼֧ѹʸքλ׃
	else
		angle_el =_normalizeAngle(angle_el-_PI_2);
	sector = (angle_el / _PI_3) + 1;                			//ٹߝއ׈Ɛ׏ӎ߼֧ѹ̹՚ʈȸ                        

	T1 = _SQRT3*_sin(sector*_PI_3 - angle_el) * Uref;           //݆̣}ٶР֧ѹʸطԃʱݤ
	T2 = _SQRT3*_sin(angle_el - (sector-1.0)*_PI_3) * Uref;
	T0 = 1 - T1 - T2;                                          //£ʸطԃʱݤ
	
	// calculate the duty cycles(times)
	switch(sector) 
	{
		case 1:
			Ta_local = T1 + T2 + T0/2;
			Tb_local = T2 + T0/2;
			Tc_local = T0/2;
			break;
		case 2:
			Ta_local = T1 +  T0/2;
			Tb_local = T1 + T2 + T0/2;
			Tc_local = T0/2;
			break;
		case 3:
			Ta_local = T0/2;
			Tb_local = T1 + T2 + T0/2;
			Tc_local = T2 + T0/2;
			break;
		case 4:
			Ta_local = T0/2;
			Tb_local = T1+ T0/2;
			Tc_local = T1 + T2 + T0/2;
			break;
		case 5:
			Ta_local = T2 + T0/2;
			Tb_local = T0/2;
			Tc_local = T1 + T2 + T0/2;
			break;
		case 6:
			Ta_local = T1 + T2 + T0/2;
			Tb_local = T0/2;
			Tc_local = T1 + T0/2;
			break;
		default:  // possible error state
			Ta_local = 0;
			Tb_local = 0;
			Tc_local = 0;
	}
	
	Ta = Ta_local;
    Tb = Tb_local;
    Tc = Tc_local;
	
	__HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,Ta_local*PWM_Period);      //ˤԶPWMքگ˽
	__HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_2,Tb_local*PWM_Period);
	__HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_3,Tc_local*PWM_Period);
}
