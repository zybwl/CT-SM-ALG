/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file tool_comp_common.h
 * @author 陈晓颖
 * @date 2013-2-27
 * @brief 本源文件包含刀补模块共用结构体声明。
 *
 */
#ifndef TOOL_COMP_COMMON_H_
#define TOOL_COMP_COMMON_H_

#include <stdint.h>

/**
 * @brief 包含所用的刀具类型
 */
enum ToolTypes {
	MILLING_TOOL = 1,     //1xy为铣刀
	DRILLING_TOOL = 2,    //2xy为钻头
	OTHER_TOOL_1 = 3,     //3xy备用
	GRANDING_TOOL = 4,    //4xy为砂轮
	LATHE_TOOL = 5,       //5xy为车刀
	OTHER_TOOL_2 = 6,     //6xy备用
	SPECIAL_TOOL = 7      //7xy为专用刀具，例如切槽锯片
};

/**
 * @brief：刀具补偿用到的轴的index
 */
enum ToolCompAxisIndex {
	X_TOOL_COMP,
	Y_TOOL_COMP,
	Z_TOOL_COMP
};
/**
 * @brief：刀具长度补偿轴的生效状态
 */
enum {
	L_COMP_NOT_ENABLED,
	L_COMP_ENABLED_AND_APPLIED,
	L_COMP_ENABLED_BUT_NOT_APPLIED
};
#endif /* TOOL_DATA_STRUCT_H_ */
