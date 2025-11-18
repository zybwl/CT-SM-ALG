/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 * @file milling_tool.h
 * @author 陈晓颖
 * @date 2013-7-5
 * @brief 本源文件包含铣刀类声明。
 *
 */
#ifndef MILLING_TOOL_H_
#define MILLING_TOOL_H_

#include "tool.h"

class MillingTool : public Tool {
public:
	virtual ~MillingTool() {};
	//根据刀具编程轨迹，刀具半径补偿平面法向量以及刀具半径计算补偿后的刀具中心轨迹
//	int32_t ComputeToolPath(Path* path, Vector& normal_vector, double tool_radius);
};


#endif /* MILLING_TOOL_H_ */
