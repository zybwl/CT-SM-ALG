/**Copyright(C) 2017 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file transition.h
 * @author tanshiyong
 * @date 2017.3.3
 * @brief 本头文件包含transition类的声明
 */

#ifndef TRANSITION_H_
#define TRANSITION_H_

#include "data_definition.h"
#include "protection_zone_limit.h"

class Transition {
public:
	virtual ~Transition() {};

	virtual int Transit(CompileData* dataB,CompileData* dataC,
			CompileData* transition_data, bool& trans_complete) = 0;

	void SetCycleTime(double cycle_time) { m_cycle = cycle_time; };

	void SetMaxAcc(double* max_acc) { m_max_acc = max_acc; };
protected:
	double m_cycle;	//Interpolation cycle
	double* m_max_acc; // max accelerations
private:
	NCCSMChannelConfig* m_channel_config;	//Pointer to channel configuration, in order to get transition parameters

};
#endif /* INC_CORNER_TRANSITION_TRANSITION_H_ */
