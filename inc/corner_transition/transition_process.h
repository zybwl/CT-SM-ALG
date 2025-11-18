/**Copyright(C) 2017 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file transition_process.h
 * @author tanshiyong
 * @date 2017.3.3
 * @brief 本头文件包含transition_process类的声明
 * this class is used to realize the process of transition.
 */

#ifndef TRANSITION_PROCESS_H_
#define TRANSITION_PROCESS_H_

#include "data_definition.h"
#include "transition.h"
#include "circle_transition.h"
#include "bezier_transition.h"
#include "protection_zone_limit.h"

//const double HA_ZERO = 1.0e-16;
//const double LA_ZERO = 1.0e-10;

class TransitionProcess {
public:
	/*
	 * @brief 					过渡模块构造函数
	 * @param channel_control 	本模块需要调用的通道控制模块的指针
	 * @param channel_index
	 * @return 					无
	 */
	TransitionProcess(IdentValue (*get_sys_var)(string var_name, int channel_index),
			int channel_index, NCCSMChannelConfig* config,
			ChannelState* channel_state, ChannelRealtimeState* realtime_state,
			ProtectionZoneLimit* protection_zone_limit,
			int (*output_data)(CompileData* data, void* arg0), void* arg1);
	/*
	 * @brief 			圆弧过渡模块析构函数
	 * @param 			无
	 * @return 			无
	 */
	~TransitionProcess();
	/*
	 * @brief 			初始化过渡模块参数
	 * @param 			无
	 * @return 			无
	 */
	void Init();

	/*
	 * @brief 			重新设定过渡模块参数
	 * @param 			无
	 * @return 			无
	 */
	void Reset();
	/*
	 * @brief 			过渡模块模块对外提供接口
	 * @param data		待与前一加工段做过渡处理的加工段数据指针
	 * @return 			0--处理成功;非0--错误码
	 */
	int Process(CompileData* data);
	/*
	 * @brief 设置本模块的通道号
	 */
	void SetChannelIndex(int channel_index, NCCSMChannelConfig* config);
private:
	/*
	 * @brief 			Calculate the angle between two vector
	 * @param data		vector1 vector2
	 * @return 			angle in rad
	 */
	double GetAngle(Vector vector1, Vector vector2);

	void SetTransitionType();		//Set the transition type
	int SendCompileData(CompileData* data);
	IdentValue (*GetSysVar)(string var_name, int channel_index); //Function pointer to get the system variable
	int (*OutputData)(CompileData* data, void* arg0);	//Function pointer to the output function

	bool m_previous_data_exist;		//Indicate whether exist data that aren't sent

	uint8_t m_channel_index; 		// Index of the channel
	NCCSMChannelConfig* m_channel_config; //Pointer to parameters of channel configuration
	ChannelState* m_channel_state;  //Pointer to channel state
	ChannelRealtimeState* m_realtime_state;//Pointer to channel realtime state

	CompileData m_data0;			//Data received this time
	CompileData m_data1;			//Data received last time
	CompileData m_transition_data;  //Transtition curve

	Transition* m_transition;		// Pointer to transition algorithm
	CircleTransition* m_circle_transition; // Pointer to circle transition
	BezierTransition* m_bezier_transition; // Pointer to bezier transition

	ProtectionZoneLimit* m_protection_zone_limit;
									//Member used to check whether protection zone limit is met
	void* m_arg0;
};



#endif /* INC_CORNER_TRANSITION_TRANSITION_PROCESS_H_ */
