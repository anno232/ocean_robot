#include "dm_motor_drv.h"
#include "dm_motor_ctrl.h"
#include "string.h"
#include "stdbool.h"
#include "uart_bsp.h"	
#include "bsp_dji.h"
#include "bsp_matlab_ctrl.h"
#include "PID_MODEL_SYSTEM.h"


extern motor_dji_t motor_dji[3][8];
motor_t motor[num];


/**
************************************************************************
* @brief:      	dm4310_motor_init: DM4310�����ʼ������
* @param:      	void
* @retval:     	void
* @details:    	��ʼ��1��DM4310�ͺŵĵ��������Ĭ�ϲ����Ϳ���ģʽ��
*               ����ID������ģʽ������ģʽ����Ϣ��
************************************************************************
**/
void dm_motor_init(void)
{
	// ��ʼ��Motor1
	for(int i = 0; i < num; i++)
	{
		memset(&motor[i], 0, sizeof(motor[i]));
	}
	// memset(&motor[Motor3], 0, sizeof(motor[Motor3]));
	
	// ����Motor1�ĵ����Ϣ
	motor[Motor1].id = 0x01;       //G001右侧轮子
	motor[Motor1].mst_id = 0x21;	
	motor[Motor1].tmp.read_flag = 1;
	motor[Motor1].ctrl.mode 	= spd_mode;
	motor[Motor1].ctrl.vel_set 	= 0.0f;
	motor[Motor1].ctrl.pos_set 	= 0.0f;
	motor[Motor1].ctrl.tor_set 	= 0.0f;
	motor[Motor1].ctrl.cur_set 	= 0.0f;
	motor[Motor1].ctrl.kp_set 	= 0.0f;
	motor[Motor1].ctrl.kd_set 	= 0.0f;
	motor[Motor1].tmp.PMAX		= 12.5f;
	motor[Motor1].tmp.VMAX		= 200.0f;
	motor[Motor1].tmp.TMAX		= 10.0f;


	motor[Motor2].id = 0x02;       //G001右侧夹爪
	motor[Motor2].mst_id = 0x22;	
	motor[Motor2].tmp.read_flag = 1;
	motor[Motor2].ctrl.mode 	= mit_mode;
	motor[Motor2].ctrl.vel_set 	= 0.0f;
	motor[Motor2].ctrl.pos_set 	= 0.0f;
	motor[Motor2].ctrl.tor_set 	= 0.0f;
	motor[Motor2].ctrl.cur_set 	= 0.0f;
	motor[Motor2].ctrl.kp_set 	= 0.0f;
	motor[Motor2].ctrl.kd_set 	= 0.4f;
	motor[Motor2].tmp.PMAX		= 12.5f;
	motor[Motor2].tmp.VMAX		= 200.0f;
	motor[Motor2].tmp.TMAX		= 10.0f;

	motor[Motor3].id = 0x03;       
	motor[Motor3].mst_id = 0x23;	
	motor[Motor3].tmp.read_flag = 1;
	motor[Motor3].ctrl.mode 	= spd_mode;
	motor[Motor3].ctrl.vel_set 	= 0.0f;
	motor[Motor3].ctrl.pos_set 	= 0.0f;
	motor[Motor3].ctrl.tor_set 	= 0.0f;
	motor[Motor3].ctrl.cur_set 	= 0.0f;
	motor[Motor3].ctrl.kp_set 	= 0.0f;
	motor[Motor3].ctrl.kd_set 	= 0.0f;
	motor[Motor3].tmp.PMAX		= 12.5f;
	motor[Motor3].tmp.VMAX		= 200.0f;
	motor[Motor3].tmp.TMAX		= 10.0f;

	motor[Motor4].id = 0x04;       //G001左侧轮子
	motor[Motor4].mst_id = 0x24;	
	motor[Motor4].tmp.read_flag = 1;
	motor[Motor4].ctrl.mode 	= spd_mode;
	motor[Motor4].ctrl.vel_set 	= 0.0f;
	motor[Motor4].ctrl.pos_set 	= 0.0f;
	motor[Motor4].ctrl.tor_set 	= 0.0f;
	motor[Motor4].ctrl.cur_set 	= 0.0f;
	motor[Motor4].ctrl.kp_set 	= 0.0f;
	motor[Motor4].ctrl.kd_set 	= 0.0f;
	motor[Motor4].tmp.PMAX		= 12.5f;
	motor[Motor4].tmp.VMAX		= 200.0f;
	motor[Motor4].tmp.TMAX		= 10.0f;


    motor[Motor5].id = 0x05;       //G001左侧夹爪
	motor[Motor5].mst_id = 0x25;	
	motor[Motor5].tmp.read_flag = 1;
	motor[Motor5].ctrl.mode 	= mit_mode;
	motor[Motor5].ctrl.vel_set 	= 0.0f;
	motor[Motor5].ctrl.pos_set 	= 0.0f;
	motor[Motor5].ctrl.tor_set 	= 0.0f;
	motor[Motor5].ctrl.cur_set 	= 0.0f;
	motor[Motor5].ctrl.kp_set 	= 0.0f; 
	motor[Motor5].ctrl.kd_set 	= 0.4f;
	motor[Motor5].tmp.PMAX		= 12.5f; //调整
	motor[Motor5].tmp.VMAX		= 200.0f;
	motor[Motor5].tmp.TMAX		= 10.0f;

	motor[Motor6].id = 0x06;       //G002右侧轮子
	motor[Motor6].mst_id = 0x26;	
	motor[Motor6].tmp.read_flag = 1;
	motor[Motor6].ctrl.mode 	= spd_mode;
	motor[Motor6].ctrl.vel_set 	= 0.0f;
	motor[Motor6].ctrl.pos_set 	= 0.0f;
	motor[Motor6].ctrl.tor_set 	= 0.0f;
	motor[Motor6].ctrl.cur_set 	= 0.0f;
	motor[Motor6].ctrl.kp_set 	= 0.0f;
	motor[Motor6].ctrl.kd_set 	= 0.0f;
	motor[Motor6].tmp.PMAX		= 12.5f;
	motor[Motor6].tmp.VMAX		= 200.0f;
	motor[Motor6].tmp.TMAX		= 10.0f;

	motor[Motor7].id = 0x07;       //G002右侧夹爪
	motor[Motor7].mst_id = 0x27;	
	motor[Motor7].tmp.read_flag = 1;
	motor[Motor7].ctrl.mode 	= mit_mode;
	motor[Motor7].ctrl.vel_set 	= 0.0f;
	motor[Motor7].ctrl.pos_set 	= 0.0f;
	motor[Motor7].ctrl.tor_set 	= 0.0f;
	motor[Motor7].ctrl.cur_set 	= 0.0f;
	motor[Motor7].ctrl.kp_set 	= 0.0f;
	motor[Motor7].ctrl.kd_set 	= 0.4f;
	motor[Motor7].tmp.PMAX		= 12.5f;
	motor[Motor7].tmp.VMAX		= 200.0f;
	motor[Motor7].tmp.TMAX		= 10.0f;

	motor[Motor8].id = 0x08;       
	motor[Motor8].mst_id = 0x28;	
	motor[Motor8].tmp.read_flag = 1;
	motor[Motor8].ctrl.mode 	= spd_mode;
	motor[Motor8].ctrl.vel_set 	= 0.0f;
	motor[Motor8].ctrl.pos_set 	= 0.0f;
	motor[Motor8].ctrl.tor_set 	= 0.0f;
	motor[Motor8].ctrl.cur_set 	= 0.0f;
	motor[Motor8].ctrl.kp_set 	= 0.0f;
	motor[Motor8].ctrl.kd_set 	= 0.0f;
	motor[Motor8].tmp.PMAX		= 12.5f;
	motor[Motor8].tmp.VMAX		= 200.0f;
	motor[Motor8].tmp.TMAX		= 10.0f;

	motor[Motor9].id = 0x09;        //G002左侧轮子
	motor[Motor9].mst_id = 0x29;	
	motor[Motor9].tmp.read_flag = 1;
	motor[Motor9].ctrl.mode 	= spd_mode;
	motor[Motor9].ctrl.vel_set 	= 0.0f;
	motor[Motor9].ctrl.pos_set 	= 0.0f;
	motor[Motor9].ctrl.tor_set 	= 0.0f;
	motor[Motor9].ctrl.cur_set 	= 0.0f;
	motor[Motor9].ctrl.kp_set 	= 0.0f;
	motor[Motor9].ctrl.kd_set 	= 0.0f;
	motor[Motor9].tmp.PMAX		= 12.5f;
	motor[Motor9].tmp.VMAX		= 200.0f;
	motor[Motor9].tmp.TMAX		= 10.0f;

	motor[Motor10].id = 0x10;       //G002左侧夹爪
	motor[Motor10].mst_id = 0x30;	
	motor[Motor10].tmp.read_flag = 1;
	motor[Motor10].ctrl.mode 	= mit_mode;
	motor[Motor10].ctrl.vel_set 	= 0.0f;
	motor[Motor10].ctrl.pos_set 	= 0.0f;
	motor[Motor10].ctrl.tor_set 	= 0.0f;
	motor[Motor10].ctrl.cur_set 	= 0.0f;
	motor[Motor10].ctrl.kp_set 	= 0.0f;
	motor[Motor10].ctrl.kd_set 	= 0.4f;
	motor[Motor10].tmp.PMAX		= 12.5f;
	motor[Motor10].tmp.VMAX		= 200.0f;
	motor[Motor10].tmp.TMAX		= 10.0f;


    motor[Motor11].id = 0x11;       //G003右侧轮子
	motor[Motor11].mst_id = 0x31;	
	motor[Motor11].tmp.read_flag = 1;
	motor[Motor11].ctrl.mode 	= spd_mode;
	motor[Motor11].ctrl.vel_set 	= 0.0f;
	motor[Motor11].ctrl.pos_set 	= 0.0f;
	motor[Motor11].ctrl.tor_set 	= 0.0f;
	motor[Motor11].ctrl.cur_set 	= 0.0f;
	motor[Motor11].ctrl.kp_set 	= 0.0f;
	motor[Motor11].ctrl.kd_set 	= 0.0f;
	motor[Motor11].tmp.PMAX		= 12.5f;
	motor[Motor11].tmp.VMAX		= 200.0f;
	motor[Motor11].tmp.TMAX		= 10.0f;

	motor[Motor12].id = 0x12;       //G003右侧夹爪
	motor[Motor12].mst_id = 0x32;	
	motor[Motor12].tmp.read_flag = 1;
	motor[Motor12].ctrl.mode 	= mit_mode;
	motor[Motor12].ctrl.vel_set 	= 0.0f;   //速度负 即为往下夹
	motor[Motor12].ctrl.pos_set 	= 0.0f;   
	motor[Motor12].ctrl.tor_set 	= 0.0f;
	motor[Motor12].ctrl.cur_set 	= 0.0f;
	motor[Motor12].ctrl.kp_set 	= 0.0f;
	motor[Motor12].ctrl.kd_set 	= 0.4f;  // G003 右夹爪开合共用的 MIT 速度增益
	motor[Motor12].tmp.PMAX		= 12.5f;
	motor[Motor12].tmp.VMAX		= 200.0f;
	motor[Motor12].tmp.TMAX		= 10.0f;

	motor[Motor13].id = 0x13;       //G003折叠模块  负值为往下闭合
	motor[Motor13].mst_id = 0x33;	
	motor[Motor13].tmp.read_flag = 1;
	motor[Motor13].ctrl.mode 	= spd_mode;
	motor[Motor13].ctrl.vel_set 	= 0.0f;
	motor[Motor13].ctrl.pos_set 	= 0.0f;
	motor[Motor13].ctrl.tor_set 	= 0.0f;
	motor[Motor13].ctrl.cur_set 	= 0.0f;
	motor[Motor13].ctrl.kp_set 	= 0.0f;
	motor[Motor13].ctrl.kd_set 	= 0.0f;
	motor[Motor13].tmp.PMAX		= 12.5f;
	motor[Motor13].tmp.VMAX		= 200.0f;
	motor[Motor13].tmp.TMAX		= 10.0f;

	motor[Motor14].id = 0x14;       //G003左侧轮子
	motor[Motor14].mst_id = 0x34;	
	motor[Motor14].tmp.read_flag = 1;
	motor[Motor14].ctrl.mode 	= spd_mode;
	motor[Motor14].ctrl.vel_set 	= -0.0f;
	motor[Motor14].ctrl.pos_set 	= 0.0f;
	motor[Motor14].ctrl.tor_set 	= 0.0f;
	motor[Motor14].ctrl.cur_set 	= 0.0f;
	motor[Motor14].ctrl.kp_set 	= 0.0f;
	motor[Motor14].ctrl.kd_set 	= 0.0f;
	motor[Motor14].tmp.PMAX		= 12.5f;
	motor[Motor14].tmp.VMAX		= 200.0f;
	motor[Motor14].tmp.TMAX		= 10.0f;

	motor[Motor15].id = 0x15;       //G003左侧夹爪
	motor[Motor15].mst_id = 0x35;	
	motor[Motor15].tmp.read_flag = 1;
	motor[Motor15].ctrl.mode 	= mit_mode;
	motor[Motor15].ctrl.vel_set 	= 0.0f;   //速度正 面朝电机屁股为逆时针 即为往下夹
	motor[Motor15].ctrl.pos_set 	= 0.0f;
	motor[Motor15].ctrl.tor_set 	= 0.0f;
	motor[Motor15].ctrl.cur_set 	= 0.0f;
	motor[Motor15].ctrl.kp_set 	= 0.0f;
	motor[Motor15].ctrl.kd_set 	= 0.4f;  // G003 左夹爪开合共用的 MIT 速度增益
	motor[Motor15].tmp.PMAX		= 12.5f;
	motor[Motor15].tmp.VMAX		= 200.0f;
	motor[Motor15].tmp.TMAX		= 10.0f;

	motor[Motor16].id = 0x16;       //G002 水平轴
	motor[Motor16].mst_id = 0x36;	
	motor[Motor16].tmp.read_flag = 1;
	motor[Motor16].ctrl.mode 	= spd_mode;
	motor[Motor16].ctrl.vel_set 	= 0.0f;
	motor[Motor16].ctrl.pos_set 	= 0.0f;
	motor[Motor16].ctrl.tor_set 	= 0.0f;
	motor[Motor16].ctrl.cur_set 	= 0.0f;
	motor[Motor16].ctrl.kp_set 	= 0.0f;
	motor[Motor16].ctrl.kd_set 	= 0.0f;
	motor[Motor16].tmp.PMAX		= 12.5f;
	motor[Motor16].tmp.VMAX		= 200.0f;
	motor[Motor16].tmp.TMAX		= 10.0f;

	motor[Motor17].id = 0x17;       //G003 水平轴
	motor[Motor17].mst_id = 0x37;	
	motor[Motor17].tmp.read_flag = 1;
	motor[Motor17].ctrl.mode 	= spd_mode;
	motor[Motor17].ctrl.vel_set 	= 0.0f;
	motor[Motor17].ctrl.pos_set 	= 0.0f;
	motor[Motor17].ctrl.tor_set 	= 0.0f;
	motor[Motor17].ctrl.cur_set 	= 0.0f;
	motor[Motor17].ctrl.kp_set 	= 0.0f;
	motor[Motor17].ctrl.kd_set 	= 0.0f;
	motor[Motor17].tmp.PMAX		= 12.5f;
	motor[Motor17].tmp.VMAX		= 200.0f;
	motor[Motor17].tmp.TMAX		= 10.0f;

	


}
/**
************************************************************************
* @brief:      	read_all_motor_data: ��ȡ��������мĴ�����������Ϣ
* @param:      	motor_t����������ṹ��
* @retval:     	void
* @details:    	��η��Ͷ�ȡ����
************************************************************************
**/





void read_all_motor_data(motor_t *motor)
{
    switch (motor->tmp.read_flag)
    {
		case 1:  read_motor_data(motor->id, RID_UV_VALUE);  break; // UV_Value
		case 2:  read_motor_data(motor->id, RID_KT_VALUE);  break; // KT_Value
		case 3:  read_motor_data(motor->id, RID_OT_VALUE);  break; // OT_Value
		case 4:  read_motor_data(motor->id, RID_OC_VALUE);  break; // OC_Value
		case 5:  read_motor_data(motor->id, RID_ACC);       break; // ACC
		case 6:  read_motor_data(motor->id, RID_DEC);       break; // DEC
		case 7:  read_motor_data(motor->id, RID_MAX_SPD);   break; // MAX_SPD
		case 8:  read_motor_data(motor->id, RID_MST_ID);    break; // MST_ID 
		case 9:  read_motor_data(motor->id, RID_ESC_ID);    break; // ESC_ID
		case 10: read_motor_data(motor->id, RID_TIMEOUT);   break; // TIMEOUT 
		case 11: read_motor_data(motor->id, RID_CMODE);     break; // CTRL_MODE 
		case 12: read_motor_data(motor->id, RID_DAMP);      break; // Damp 
		case 13: read_motor_data(motor->id, RID_INERTIA);   break; // Inertia
		case 14: read_motor_data(motor->id, RID_HW_VER);    break; // Rsv1 
		case 15: read_motor_data(motor->id, RID_SW_VER);    break; // sw_ver 
		case 16: read_motor_data(motor->id, RID_SN);        break; // Rsv2 
		case 17: read_motor_data(motor->id, RID_NPP);       break; // NPP 
		case 18: read_motor_data(motor->id, RID_RS);        break; // Rs 
		case 19: read_motor_data(motor->id, RID_LS);        break; // Ls 
		case 20: read_motor_data(motor->id, RID_FLUX);      break; // Flux 
		case 21: read_motor_data(motor->id, RID_GR);        break; // Gr 
		case 22: read_motor_data(motor->id, RID_PMAX);      break; // PMAX 
		case 23: read_motor_data(motor->id, RID_VMAX);      break; // VMAX 
		case 24: read_motor_data(motor->id, RID_TMAX);      break; // TMAX 
		case 25: read_motor_data(motor->id, RID_I_BW);      break; // I_BW 
		case 26: read_motor_data(motor->id, RID_KP_ASR);    break; // KP_ASR 
		case 27: read_motor_data(motor->id, RID_KI_ASR);    break; // KI_ASR 
		case 28: read_motor_data(motor->id, RID_KP_APR);    break; // KP_APR 
		case 29: read_motor_data(motor->id, RID_KI_APR);    break; // KI_APR 
		case 30: read_motor_data(motor->id, RID_OV_VALUE);  break; // OV_Value 
		case 31: read_motor_data(motor->id, RID_GREF);      break; // GREF 
		case 32: read_motor_data(motor->id, RID_DETA);      break; // Deta 
		case 33: read_motor_data(motor->id, RID_V_BW);      break; // V_BW 
		case 34: read_motor_data(motor->id, RID_IQ_CL);     break; // IQ_c1 
		case 35: read_motor_data(motor->id, RID_VL_CL);     break; // VL_c1 
		case 36: read_motor_data(motor->id, RID_CAN_BR);    break; // can_br 
		case 37: read_motor_data(motor->id, RID_SUB_VER);   break; // sub_ver 
		case 38: read_motor_data(motor->id, RID_U_OFF);     break; // u_off 
		case 39: read_motor_data(motor->id, RID_V_OFF);     break; // v_off 
		case 40: read_motor_data(motor->id, RID_K1);        break; // k1 
		case 41: read_motor_data(motor->id, RID_K2);        break; // k2 
		case 42: read_motor_data(motor->id, RID_M_OFF);     break; // m_off 
		case 43: read_motor_data(motor->id, RID_DIR);       break; // dir 
		case 44: read_motor_data(motor->id, RID_P_M);       break; // pm 
		case 45: read_motor_data(motor->id, RID_X_OUT);     break; // xout 
    }
}
/**
************************************************************************
* @brief:      	receive_motor_data: ���յ�����ص�������Ϣ
* @param:      	motor_t����������ṹ��
* @param:      	data�����յ�����
* @retval:     	void
* @details:    	��ν��յ���ش��Ĳ�����Ϣ
************************************************************************
**/
void receive_motor_data(motor_t *motor, uint8_t *data)
{
	if(motor->tmp.read_flag == 0)
		return ;
	
	float_type_u y;
	
	if(data[2] == 0x33)
	{
		uint16_t rid_value = data[3];
		y.b_val[0] = data[4];
		y.b_val[1] = data[5];
		y.b_val[2] = data[6];
		y.b_val[3] = data[7];
		
		switch (rid_value) 
		{
			case RID_UV_VALUE: motor->tmp.UV_Value = y.f_val; motor->tmp.read_flag =  2; break;
			case RID_KT_VALUE: motor->tmp.KT_Value = y.f_val; motor->tmp.read_flag =  3; break;
			case RID_OT_VALUE: motor->tmp.OT_Value = y.f_val; motor->tmp.read_flag =  4; break;
			case RID_OC_VALUE: motor->tmp.OC_Value = y.f_val; motor->tmp.read_flag =  5; break;
			case RID_ACC:      motor->tmp.ACC      = y.f_val; motor->tmp.read_flag =  6; break;
			case RID_DEC:      motor->tmp.DEC      = y.f_val; motor->tmp.read_flag =  7; break;
			case RID_MAX_SPD:  motor->tmp.MAX_SPD  = y.f_val; motor->tmp.read_flag =  8; break;
			case RID_MST_ID:   motor->tmp.MST_ID   = y.u_val; motor->tmp.read_flag =  9; break;
			case RID_ESC_ID:   motor->tmp.ESC_ID   = y.u_val; motor->tmp.read_flag = 10; break;
			case RID_TIMEOUT:  motor->tmp.TIMEOUT  = y.u_val; motor->tmp.read_flag = 11; break;
			case RID_CMODE:    motor->tmp.cmode    = y.u_val; motor->tmp.read_flag = 12; break;
			case RID_DAMP:     motor->tmp.Damp     = y.f_val; motor->tmp.read_flag = 13; break;
			case RID_INERTIA:  motor->tmp.Inertia  = y.f_val; motor->tmp.read_flag = 14; break;
			case RID_HW_VER:   motor->tmp.hw_ver   = y.u_val; motor->tmp.read_flag = 15; break;
			case RID_SW_VER:   motor->tmp.sw_ver   = y.u_val; motor->tmp.read_flag = 16; break;
			case RID_SN:       motor->tmp.SN       = y.u_val; motor->tmp.read_flag = 17; break;
			case RID_NPP:      motor->tmp.NPP      = y.u_val; motor->tmp.read_flag = 18; break;
			case RID_RS:       motor->tmp.Rs       = y.f_val; motor->tmp.read_flag = 19; break;
			case RID_LS:       motor->tmp.Ls       = y.f_val; motor->tmp.read_flag = 20; break;
			case RID_FLUX:     motor->tmp.Flux     = y.f_val; motor->tmp.read_flag = 21; break;
			case RID_GR:       motor->tmp.Gr       = y.f_val; motor->tmp.read_flag = 22; break;
			case RID_PMAX:     motor->tmp.PMAX     = y.f_val; motor->tmp.read_flag = 23; break;
			case RID_VMAX:     motor->tmp.VMAX     = y.f_val; motor->tmp.read_flag = 24; break;
			case RID_TMAX:     motor->tmp.TMAX     = y.f_val; motor->tmp.read_flag = 25; break;
			case RID_I_BW:     motor->tmp.I_BW     = y.f_val; motor->tmp.read_flag = 26; break;
			case RID_KP_ASR:   motor->tmp.KP_ASR   = y.f_val; motor->tmp.read_flag = 27; break;
			case RID_KI_ASR:   motor->tmp.KI_ASR   = y.f_val; motor->tmp.read_flag = 28; break;
			case RID_KP_APR:   motor->tmp.KP_APR   = y.f_val; motor->tmp.read_flag = 29; break;
			case RID_KI_APR:   motor->tmp.KI_APR   = y.f_val; motor->tmp.read_flag = 30; break;
			case RID_OV_VALUE: motor->tmp.OV_Value = y.f_val; motor->tmp.read_flag = 31; break;
			case RID_GREF:     motor->tmp.GREF     = y.f_val; motor->tmp.read_flag = 32; break;
			case RID_DETA:     motor->tmp.Deta     = y.f_val; motor->tmp.read_flag = 33; break;
			case RID_V_BW:     motor->tmp.V_BW     = y.f_val; motor->tmp.read_flag = 34; break;
			case RID_IQ_CL:    motor->tmp.IQ_cl    = y.f_val; motor->tmp.read_flag = 35; break;
			case RID_VL_CL:    motor->tmp.VL_cl    = y.f_val; motor->tmp.read_flag = 36; break;
			case RID_CAN_BR:   motor->tmp.can_br   = y.u_val; motor->tmp.read_flag = 37; break;
			case RID_SUB_VER:  motor->tmp.sub_ver  = y.u_val; motor->tmp.read_flag = 38; break;
			case RID_U_OFF:    motor->tmp.u_off    = y.f_val; motor->tmp.read_flag = 39; break;
			case RID_V_OFF:    motor->tmp.v_off    = y.f_val; motor->tmp.read_flag = 40; break;
			case RID_K1:       motor->tmp.k1       = y.f_val; motor->tmp.read_flag = 41; break;
			case RID_K2:       motor->tmp.k2       = y.f_val; motor->tmp.read_flag = 42; break;
			case RID_M_OFF:    motor->tmp.m_off    = y.f_val; motor->tmp.read_flag = 43; break;
			case RID_DIR:      motor->tmp.dir      = y.f_val; motor->tmp.read_flag = 44; break;
			case RID_P_M:      motor->tmp.p_m      = y.f_val; motor->tmp.read_flag = 45; break;
			case RID_X_OUT:    motor->tmp.x_out    = y.f_val; motor->tmp.read_flag = 0 ; break;
		}
	}
}

/**
************************************************************************
* @brief:      	fdcan1_rx_callback: CAN1���ջص�����
* @param:      	void
* @retval:     	void
* @details:    	����CAN1�����жϻص������ݽ��յ���ID�����ݣ�ִ����Ӧ�Ĵ�����
*               �����յ�IDΪ0ʱ������dm4310_fbdata��������Motor�ķ������ݡ�
************************************************************************
**/
void fdcan1_rx_callback(void)
{
    FDCAN_RxHeaderTypeDef header;
    uint8_t rx_data[64];

    /* 连续取完积压帧，避免 FIFO 长时间停在满水位。 */
    while (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0) != 0U) {
        if (HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &header, rx_data) != HAL_OK) break;
        if (header.IdType != FDCAN_STANDARD_ID || header.RxFrameType != FDCAN_DATA_FRAME ||
            header.DataLength != FDCAN_DLC_BYTES_8) continue;
        uint16_t rec_id = (uint16_t)header.Identifier;
		switch (rec_id)
		{
			case 0x21: dm_motor_fbdata(&motor[Motor1], rx_data); receive_motor_data(&motor[Motor1], rx_data); break;
			case 0x22: dm_motor_fbdata(&motor[Motor2], rx_data); receive_motor_data(&motor[Motor2], rx_data); break;
			case 0x23: dm_motor_fbdata(&motor[Motor3], rx_data); receive_motor_data(&motor[Motor3], rx_data); break;
			case 0x24: dm_motor_fbdata(&motor[Motor4], rx_data); receive_motor_data(&motor[Motor4], rx_data); break;
			case 0x25: dm_motor_fbdata(&motor[Motor5], rx_data); receive_motor_data(&motor[Motor5], rx_data); break;
			case 0x26: dm_motor_fbdata(&motor[Motor6], rx_data); receive_motor_data(&motor[Motor6], rx_data); break;
			case 0x27: dm_motor_fbdata(&motor[Motor7], rx_data); receive_motor_data(&motor[Motor7], rx_data); break;
			case 0x28: dm_motor_fbdata(&motor[Motor8], rx_data); receive_motor_data(&motor[Motor8], rx_data); break;
		}
    }
}



void fdcan2_rx_callback(void)
{

  

}


void fdcan3_rx_callback(void)
{
    FDCAN_RxHeaderTypeDef header;
    uint8_t rx_data[64];

    /* 连续取完积压帧，避免 FIFO 长时间停在满水位。 */
    while (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan3, FDCAN_RX_FIFO0) != 0U) {
        if (HAL_FDCAN_GetRxMessage(&hfdcan3, FDCAN_RX_FIFO0, &header, rx_data) != HAL_OK) break;
        if (header.IdType != FDCAN_STANDARD_ID || header.RxFrameType != FDCAN_DATA_FRAME ||
            header.DataLength != FDCAN_DLC_BYTES_8) continue;
        uint16_t rec_id = (uint16_t)header.Identifier;
		switch (rec_id)
		{
			case 0x29: dm_motor_fbdata(&motor[Motor9], rx_data); receive_motor_data(&motor[Motor9], rx_data); break;
			case 0x30: dm_motor_fbdata(&motor[Motor10], rx_data); receive_motor_data(&motor[Motor10], rx_data); break;
			case 0x31: dm_motor_fbdata(&motor[Motor11], rx_data); receive_motor_data(&motor[Motor11], rx_data); break;
			case 0x32: dm_motor_fbdata(&motor[Motor12], rx_data); receive_motor_data(&motor[Motor12], rx_data); break;
			case 0x33: dm_motor_fbdata(&motor[Motor13], rx_data); receive_motor_data(&motor[Motor13], rx_data); break;
			case 0x34: dm_motor_fbdata(&motor[Motor14], rx_data); receive_motor_data(&motor[Motor14], rx_data); break;
			case 0x35: dm_motor_fbdata(&motor[Motor15], rx_data); receive_motor_data(&motor[Motor15], rx_data); break;
			case 0x36: dm_motor_fbdata(&motor[Motor16], rx_data); receive_motor_data(&motor[Motor16], rx_data); break;
			case 0x37: dm_motor_fbdata(&motor[Motor17], rx_data); receive_motor_data(&motor[Motor17], rx_data); break;
		}
    }
}











