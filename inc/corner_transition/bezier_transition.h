/**Copyright(C) 2017 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file transition_process.h
 * @author tanshiyong
 * @date 2017.3.3
 * @brief 本头文件包含BezierTransition类的声明
 * this class is used to realize the process of transition.
 */

#ifndef BEZIER_TRANSITION_H_
#define BEZIER_TRANSITION_H_

#include "data_definition.h"
#include "transition.h"

const double trans_len_ratio = 0.3333;			//the ratio of transition length to the line length
												//TODO: it is the key parameter that may have impact on the efficiency of machining.

class BezierTransition: public Transition {
public:
	/*
	 * @brief 					Bezier过渡模块构造函数
	 * @param 					channel_config: an entry to the system configuration
	 * @return 					无
	 */
	BezierTransition(NCCSMChannelConfig* channel_config);
	/*
	 * @brief 			Bezier过渡模块析构函数
	 * @param 			无
	 * @return 			无
	 */
	virtual ~BezierTransition() {};

	/*
	 * @brief 			Bezier过渡模块模块对外提供接口
	 * @param data		dataB, dataC in a consequence of NC Code
	 * @return 			0--处理成功;非0--错误码
	 */
	virtual int Transit(CompileData* dataB,CompileData* dataC,
			CompileData* transition_data, bool& trans_complete);
private:
	double min(double x, double y);
	/*
	 * @brief 			Transition between two lines
	 * @param data		dataB, dataC in a consequence of NC Code
	 * @return 			0--处理成功;非0--错误码
	 */
	int Line2LineTransition(CompileData* dataB,CompileData* dataC,
			CompileData* transition_data, bool& trans_complete);
	/*
	 * @brief 			Calculate the angle between two vector
	 * @param data		vector1 vector2
	 * @return 			angle in rad
	 */
	double GetAngle(Vector vector1, Vector vector2);
	/*
	 * @brief 			Calculate the parameter of Bezier curve according to angle between two lines
	 * @param data		angle
	 * @return 			parameter
	 */
	double CalculateCurveParam(double angle);
	/*
	 * @brief 			Calculate the control points of Bezier curve between two lines
	 * @param data		angle
	 * @return 			parameter
	 */
	Vector* BezierCornering(Vector pointA, Vector pointB, Vector pointC);
	/*
	 * @brief 			get the point of Bezier curve using the parammeter
	 * @param data		parameter
	 * @return 			point
	 */
	Vector GetPoint(Vector* control_points, double param);
	/*
	 * @brief 			to check whether bezier transition is more efficient than the original cornering
	 * @param data		control points of bezier transition, the transition point
	 * @return 			true or false
	 */
	bool CheckEfficiency(Vector* control_points, Vector trans_point);
	/*
	 * @brief 			to get the max bezier speed
	 * @param data		control points of bezier transition
	 * @return 			max speed
	 */
	double MaxBezierSpeed(Vector* control_points);

	double m_max_bezier_speed;
	NCCSMChannelConfig* m_channel_config;		//Pointer to system configuration
};



#endif /* INC_CORNER_TRANSITION_BEZIER_TRANSITION_H_ */
