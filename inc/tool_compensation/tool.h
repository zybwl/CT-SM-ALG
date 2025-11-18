/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 * @file tool.h
 * @author 陈晓颖
 * @date 2013-7-5
 * @brief 本源文件包含刀具类声明。
 *
 */
#ifndef TOOL_H_
#define TOOL_H_

#include <stdint.h>
#include "vector.h"
using namespace mathlib;

class ToolCurve;

class Tool {
public:
	virtual ~Tool() {};
	//根据刀具编程轨迹，刀具半径补偿平面法向量以及刀具半径计算补偿后的刀具中心轨迹
	virtual int32_t ComputeToolPath(ToolCurve* curve, Vector& normal_vector, double tool_radius) = 0;
};


#endif /* TOOL_H_ */
