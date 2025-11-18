/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file lathe_tool.h
 * @author 陈晓颖
 * @date 2013-7-5
 * @brief 本源文件包含车刀类声明。
 *
 */
#ifndef LATHE_TOOL_H_
#define LATHE_TOOL_H_

#include "tool.h"

class LatheTool : public Tool {
public:
	/**
	 * @brief 	根据刀具编程轨迹，刀具半径补偿平面法向量以及刀具半径计算补偿后的刀具中心轨迹
	 * @param	Curve* curve：编程轨迹，用来计算其刀补后的轨迹
	 * @param	Vector& normal_vector：半径补偿平面的法向量
	 * @param	double tool_radius：刀具半径
	 * @return	计算刀补轨迹的结果，0表示刀补轨迹计算成功
	 */
	int32_t ComputeToolPath(ToolCurve* curve, Vector& normal_vector, double tool_radius);
private:
};


#endif /* LATHE_TOOL_H_ */
