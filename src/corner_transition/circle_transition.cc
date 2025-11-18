/**Copyright(C) 2013 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file:	circle_transition.cpp
 * @author: 赵楠楠
 * @date: 	2013-1-10
 * @brief: 	本头文件包含实现圆弧过渡算法的类的模块的实现*/

#include "circle_transition.h"
#include <math.h>
#include "math_common.h"
#include "path.h"
#include "line_path.h"
#include "arc_path.h"
using namespace mathlib;

//模块构造函数
CircleTransition::CircleTransition(NCCSMChannelConfig* channel_config):
		m_channel_config(channel_config), m_radius(0.0) {
	m_circle_norm_vector[0] = 0; m_circle_norm_vector[1] = 0; m_circle_norm_vector[2] = 0;
}

////重新设定模块参数
//void CircleTransition::Reset() {
//	int index = 0;
//	//初始化圆弧过渡需要用到的数据
//	for (index = 0; index < m_channel_config->axis_number - 1; index++) {
//		if (m_channel_state->is_simulating) {
//			m_data0.axis_mov_data.dest_pos[index] =
//					m_realtime_state->simulate_pos.pos[index] / 1000.0;
//			m_data1.axis_mov_data.dest_pos[index] =
//					m_realtime_state->simulate_pos.pos[index] / 1000.0;
//			m_data2.axis_mov_data.dest_pos[index] =
//					m_realtime_state->simulate_pos.pos[index] / 1000.0;
//		} else {
//			m_data0.axis_mov_data.dest_pos[index] =
//					m_realtime_state->cur_pos.pos[index] / 1000.0;
//			m_data1.axis_mov_data.dest_pos[index] =
//					m_realtime_state->cur_pos.pos[index] / 1000.0;
//			m_data2.axis_mov_data.dest_pos[index] =
//					m_realtime_state->cur_pos.pos[index] / 1000.0;
//		}
//	}
//
//	for (index = 0; index < 3; index++) {
//		m_circle_norm_vector[index] = 0;
//	}
//	//加工所用到的标志位
//	m_previous_segment_exist = false;
//	//设定最大半径
//	m_radius_max = 100; //半径上限
//
//	//测试用半径
//	m_radius = 10;    //此处单位是mm
//	m_radius /= 1000; //单位要统一，加工中使用的是m，所有mm值要除以1000
//
//	//安全系数
//	m_safe_coe = 1.0;   //设定的最大误差占与允许的实际加工最大误差的比值
//}
int CircleTransition::Transit(CompileData* dataB,CompileData* dataC,
		CompileData* transition_data, bool& trans_complete) {
	trans_complete = false;
	if (dataB->interpolation_type == G01 && dataC->interpolation_type == G01) {
		return Line2LineTransition(dataB, dataC, transition_data, trans_complete);
	} else if (dataB->interpolation_type == G01
			&& (dataC->interpolation_type == G02 || dataC->interpolation_type == G03)) {
		return Line2CircleTransition(dataB, dataC, transition_data, trans_complete);
	} else if ((dataB->interpolation_type == G02 || dataB->interpolation_type == G03)
			&& dataC->interpolation_type == G01) {
		return Circle2LineTransition(dataB, dataC, transition_data, trans_complete);
	} else if ((dataB->interpolation_type == G02 || dataB->interpolation_type == G03)
			&& (dataC->interpolation_type == G02 || dataC->interpolation_type == G03)) {
		return Circle2CircleTransition(dataB, dataC, transition_data, trans_complete);
	} else {
		return ERROR_NONE;
	}
}
//// 圆弧过渡模块对外提供接口
//int CircleTransition::Process(CompileData* data) {
//	int res = ERROR_NONE;
////    g_trace_info->PrintTrace(TRACE_INFO, CIRCLE_TRANSITION,
////                "-->CircleTransition::Process");
//	//空指针检测
//	if (data == NULL) {
////    	g_trace_info->PrintTrace(TRACE_INFO, CIRCLE_TRANSITION,
////					"<--CircleTransition::Process");
//		return -1;
//	}
//
//	/*出现下列情况中任意一种：
//	 * 1.圆弧过渡模块关闭 2.当前模式不是自动模式，3.加工复位标志置位， 4.当前加工为单段模式，
//	 * 则将数据发送到下一模块，不进行过渡*/
//	if (m_channel_config->trans_enable != 1 || m_channel_state->is_simulating
//			|| m_channel_state->channel_mode != AUTO_MODE
//			|| m_channel_state->restart_phase != NON_RESTART
//			|| m_channel_state->single_line_mode) {;
//		//检测是否存在未发送的加工数据段，如有，则发送该段至下一模块，重设标志位
//		if (m_previous_segment_exist) {
//			res = SendCompileData(&m_data1);    //发送上一段
//			if (res != ERROR_NONE) {
//				return res;
//			}
//			memcpy(&m_data2, &m_data1, sizeof(CompileData));
//			m_previous_segment_exist = false;   //清除前驱加工段标志位
//		}
//		res = SendCompileData(data);    //发送当前段
//		return res;
//	}
//
//	//存入当前数据段
//	memcpy(&m_data0, data, sizeof(CompileData));
//	//将path数据导入
//	m_data0.SavePathToData();
//
//	/*printf("Line No. : %d, interpolation type: %d, dest pos: %f %f %f\n", m_data0.line_no,
//	 m_data0.interpolation_type,
//	 m_data0.axis_mov_data.dest_pos[0],
//	 m_data0.axis_mov_data.dest_pos[1],
//	 m_data0.axis_mov_data.dest_pos[2]);*/
//
//	//非插补加工段的检测
//	if (m_data0.interpolation_flag != 1) {
//		if (!m_previous_segment_exist) {    //不存在未发送插补段，则直接发送至下一模块
//			res = SendCompileData(&m_data0);
//			if (res != ERROR_NONE) {
//				return res;
//			}
//		} else {    //将存储的上一段插补段和当前段发送，并重设标志位
//			res = SendCompileData(&m_data1);
//			if (res != ERROR_NONE) {
//				return res;
//			}
//			res = SendCompileData(&m_data0);
//			if (res != ERROR_NONE) {
//				return res;
//			}
//			memcpy(&m_data2, &m_data1, sizeof(CompileData));
//			m_previous_segment_exist = false;
//		}
//		//如果是最后一段加工段，则重设本模块
//		if (m_data0.over_flag == 1) {
//			Reset();
//		}
//		return res;
//	}
//
//	//如果当前插补段不是最后一段，且没有存储任何加工指令
//	//那么，第一段插补指令只存储，设置前驱段存在标志位，不进行过渡
//	if (m_previous_segment_exist == false) {
//		memcpy(&m_data1, &m_data0, sizeof(CompileData));        //将当前加工段存储为上一加工段
//		m_previous_segment_exist = true;    //设置前驱加工段标志位
////        g_trace_info->PrintTrace(TRACE_INFO, CIRCLE_TRANSITION,
////                            "<--CircleTransition::Process");
//		return ERROR_NONE;
//	} else {    //将前一加工数据段与当前加工数据段进行圆弧过渡
//		int segment_type0 = -1, segment_type1 = -1;
//		if (m_data0.interpolation_flag == 1
//				&& m_data1.interpolation_flag == 1) {
//			segment_type0 = m_data0.interpolation_type;    //当前段
//			segment_type1 = m_data1.interpolation_type;    //上一段
//		}
//
//		//法向量清零
//		m_circle_norm_vector[0] = 0;
//		m_circle_norm_vector[1] = 0;
//		m_circle_norm_vector[2] = 0;
//
//		double line_vec[3] = { 0, 0, 0 };
//		//预设最大半径为0或者上一段数据是准停模式，则不过渡
//		if (fabs(m_radius_max) > 1e-10
//				&& m_data1.feed_info.speed_ctrl_mode != ACCURATE_STOP_MODE
//				&& m_channel_config->machining_mode == 0) {
//			if (segment_type1 == G01 && segment_type0 == G01) {
//				bool trans_complete = false;
//				//对直线段进行处理
//				res = Line2LineTransition(&m_data2, &m_data1, &m_data0,
//						trans_complete);
//				if (res != ERROR_NONE) {
//					return res;
//				}
//				if (trans_complete) {
//					//发送数据段,长度为0的直线段不发送
//					for (int i = 0; i < 3; i++) {
//						line_vec[i] = m_data1.axis_mov_data.dest_pos[i]
//								- m_data2.axis_mov_data.dest_pos[i];
//					}
//					if (fabs(norm(line_vec)) > 1e-10) {
//						res = SendCompileData(&m_data1);    //发送上一段
//						if (res != ERROR_NONE) {
//							return res;
//						}
//					} else {    //TODO 为避免内存泄漏所加，非长久计-20150408庞
//						delete m_data1.path;
//						m_data1.path = NULL;
//					}
//					res = SendCompileData(&transition_data);   //发送过渡段
//					//修改数据段
//					memcpy(&m_data1, &m_data0, sizeof(CompileData));  //当前段->上一段
//					memcpy(&m_data2, &transition_data,
//							sizeof(CompileData));  //过渡段->上上段
//				} else {
//					//发送数据段
//					res = SendCompileData(&m_data1);
//					//修改数据段
//					memcpy(&m_data2, &m_data1, sizeof(CompileData));  //上一段->上上段
//					memcpy(&m_data1, &m_data0, sizeof(CompileData));  //当前段->上一段
//				}
//			} else if (segment_type1 == G01
//					&& (segment_type0 == G02 || segment_type0 == G03)) {
//				//对直线-圆弧段进行处理
//				bool trans_complete = false;
//				res = Line2CircleTransition(&m_data2, &m_data1, &m_data0,
//						trans_complete);
//				if (res != ERROR_NONE) {
//					return res;
//				}
//				if (trans_complete) {
//					//发送数据段
//					res = SendCompileData(&m_data1);    //发送上一段
//					if (res != ERROR_NONE) {
//						return res;
//					}
//					res = SendCompileData(&transition_data);   //发送过渡段
//					memcpy(&m_data1, &m_data0, sizeof(CompileData));  //当前段->上一段
//					memcpy(&m_data2, &transition_data,
//							sizeof(CompileData)); //过渡段->上上段
//				} else {
//					//发送数据段
//					res = SendCompileData(&m_data1);
//					//修改数据段
//					memcpy(&m_data2, &m_data1, sizeof(CompileData));  //上一段->上上段
//					memcpy(&m_data1, &m_data0, sizeof(CompileData));  //当前段->上一段
//				}
//			} else if ((segment_type1 == G02 || segment_type1 == G03)
//					&& segment_type0 == G01) {
//				//对圆弧-直线段进行处理
//				bool trans_complete = false;
//				res = Circle2LineTransition(&m_data2, &m_data1, &m_data0,
//						trans_complete);
//				if (res != ERROR_NONE) {
//					return res;
//				}
//				if (trans_complete) {
//					//发送数据段
//					res = SendCompileData(&m_data1);    //发送上一段
//					if (res != ERROR_NONE) {
//						return res;
//					}
//					res = SendCompileData(&transition_data);   //发送过渡段
//					memcpy(&m_data1, &m_data0, sizeof(CompileData));  //当前段->上一段
//					memcpy(&m_data2, &transition_data,
//							sizeof(CompileData));  //过渡段->上上段
//				} else {
//					//发送数据段
//					res = SendCompileData(&m_data1);
//					//修改数据段
//					memcpy(&m_data2, &m_data1, sizeof(CompileData));  //上一段->上上段
//					memcpy(&m_data1, &m_data0, sizeof(CompileData));  //当前段->上一段
//				}
//			} else if ((segment_type1 == G02 || segment_type1 == G03)
//					&& (segment_type0 == G02 || segment_type0 == G03)) {
//				//对圆弧-圆弧段进行处理
//				bool trans_complete = false;
//				res = Circle2CircleTransition(&m_data2, &m_data1, &m_data0,
//						trans_complete);
//				if (res != ERROR_NONE) {
//					return res;
//				}
//				if (trans_complete) {
//					//发送数据段
//					res = SendCompileData(&m_data1);    //发送上一段
//					if (res != ERROR_NONE) {
//						return res;
//					}
//					res = SendCompileData(&transition_data);   //发送过渡段
//					memcpy(&m_data1, &m_data0, sizeof(CompileData));  //当前段->上一段
//					memcpy(&m_data2, &transition_data,
//							sizeof(CompileData));  //过渡段->上上段
//				} else {
//					//发送数据段
//					res = SendCompileData(&m_data1);
//					//修改数据段
//					memcpy(&m_data2, &m_data1, sizeof(CompileData));  //上一段->上上段
//					memcpy(&m_data1, &m_data0, sizeof(CompileData));  //当前段->上一段
//				}
//			} else {  //除以上四种类型外，不做处理，直接发送上一段数据
//					  //发送数据段
//				res = SendCompileData(&m_data1);
//				memcpy(&m_data2, &m_data1, sizeof(CompileData));  //上一段->上上段
//				memcpy(&m_data1, &m_data0, sizeof(CompileData));  //当前段->上一段
//			}
//		} else {  //过渡圆弧最大半径设为0，不做过渡
////            g_trace_info->PrintTrace(TRACE_INFO, CIRCLE_TRANSITION,
////                                "<--CircleTransition::Process");
//
//			//发送上一数据段
//			res = SendCompileData(&m_data1);
//			if (res != ERROR_NONE) {
//				return res;
//			}
//
//			//修改数据段
//			memcpy(&m_data2, &m_data1, sizeof(CompileData));  //上一段->上上段
//			memcpy(&m_data1, &m_data0, sizeof(CompileData));   //当前段->上一段
//
//		}
//	}
//
//	//如果当前段是最后一段数据，则发送至下一模块，并重设本模块
//	if (m_data0.over_flag == 1) {
//		res = SendCompileData(&m_data0);
//		Reset();
//	}
//
////    g_trace_info->PrintTrace(TRACE_INFO, CIRCLE_TRANSITION,
////                    "<--CircleTransition::Process");
// 	return res;
//}

//实现线段与线段之间的圆弧过渡，并把需要发送给下层模块数据发送.
int CircleTransition::Line2LineTransition(CompileData* dataB, CompileData* dataC, CompileData* transition_data, bool& trans_complete) {
//    g_trace_info->PrintTrace(TRACE_INFO, CIRCLE_TRANSITION,
//                "-->CircleTransition::Line2LineTransition");
	int res = ERROR_NONE;
	trans_complete = false;
	/*各个临时变量*/
	double pointA[3], pointB[3], pointC[3];       //对应m_data0，m_data1，m_data2的终点
	int segment_plane;                     //所在2维平面的标记 0--XY平面， 1--ZX平面， 2--YZ平面
	double circle_point_start[3], circle_point_end[3], circle_point_center[3]; //圆弧倒角的起点终点圆心
	double middle_point[3];                         //圆弧起点和末点的线段中间点
	double vectorBA[3], vectorBC[3];                //相邻段的方向向量,为计算夹角
	double theta;                                   //AB,BC夹角
	double length_BA;                               //线段AB长度
	double length_BC;                               //线段BC长度
	double length_intercept;                        //切点距线段交点的长度
	double lamda;                                   //线段AB和线段BC的比例

	/*初始化各个临时变量*/
	Vector dA = dataB->path->get_start_point();
	Vector dB = dataC->path->get_start_point();
	Vector dC = dataC->path->get_end_point();

	pointA[0] = dA.x();
	pointA[1] = dA.y();
	pointA[2] = dA.z();

	pointB[0] =	dB.x();
	pointB[1] =	dB.y();
	pointB[2] =	dB.z();

	pointC[0] =	dC.x();
	pointC[1] =	dC.y();
	pointC[2] =	dC.z();

	//pointB[0] = dataB->axis_mov_data.dest_pos[0];
	//pointB[1] = dataB->axis_mov_data.dest_pos[1];
	//pointB[2] = dataB->axis_mov_data.dest_pos[2];

	//pointC[0] = dataC->axis_mov_data.dest_pos[0];
	//pointC[1] = dataC->axis_mov_data.dest_pos[1];
	//pointC[2] = dataC->axis_mov_data.dest_pos[2];

	//判断是否满足共面条件, 若不共面, 直接将数据段发送至下一模块
	//目前只能处理共处在一个与坐标平面平行的平面内的两段加工轨迹
	if ((segment_plane = IsLineCoplaner(pointA, pointB, pointC)) == -1) {
		return res;
	}

	//线段矢量
	vectorBA[0] = pointA[0] - pointB[0];
	vectorBA[1] = pointA[1] - pointB[1];
	vectorBA[2] = pointA[2] - pointB[2];

	vectorBC[0] = pointC[0] - pointB[0];
	vectorBC[1] = pointC[1] - pointB[1];
	vectorBC[2] = pointC[2] - pointB[2];

	//求解线段长度
	length_BA = Distance(pointA, pointB);
	length_BC = Distance(pointC, pointB);

	//任意一段线段长度为0，则不过渡
	if (length_BA < ZERO || length_BC < ZERO) {
		return res;
	}
	//求解夹角theta
	theta = GetAngle(vectorBA, vectorBC);
	//夹角过小或接近相切，无需过渡，直接发送上一段数据
	if (theta < m_channel_config->arc_trans_angle_low
			|| theta > m_channel_config->arc_trans_angle_high) {
		return res;
	}

	/*计算半径*/
	//按最大加工误差计算半径
	if ((1 - sin(theta / 2)) < 1e-8) {
		return res; // To avoid zero divisor
	}
	double upper_bound = (sin(theta / 2) / (1 - sin(theta / 2)))
			* m_channel_config->arc_trans_err;  //计算半径上限
	m_radius = upper_bound;     //首先设定半径为其下界

	/*IdentValue ident_value = g_sys_variable.SysVarGetValue("S_MAX_CENTR_ACC");  //获取系统最大向心加速度
	 double max_acc = *(ident_value.d_ptr);
	 double target_speed = max(dataB->feed_info.usr_target_feed_speed,
	 dataC->feed_info.usr_target_feed_speed);    //获取待过渡的前后两段最大进给速率
	 target_speed /= (1000*60); //转换为单位m/s
	 double lower_bound = (target_speed*target_speed)/max_acc;   //半径的下界为最大向心加速度和进给速率共同决定
	 m_radius = lower_bound;   //设定半径为其下界*/

	//求解截距,调整半径
	length_intercept = m_radius / tan(theta / 2);

	//double max_length_intercept = min(length_BA, length_BC / 2);  //预留过渡截距
	double max_length_intercept = min(length_BA / 2, length_BC / 3);   //预留过渡截距， 张瑞  2017/8/15，修改为转接前面长度的一半和后一段长度的1/3
	//如果算得截距大于允许的最大截距，则按最大截距修改半径和截距
	if (length_intercept > max_length_intercept) {
		double max_radius = max_length_intercept * tan(theta / 2);
		m_radius = max_radius;    //重设半径
		length_intercept = max_length_intercept;    //重新计算截距
	}

	//CNCC-459 by Tan Shiyong 2017.3.17
	double r_line = dataB->feed_info.usr_target_feed_speed / 60000 * m_cycle / 1000 / 2 / sin(theta / 2); //unit:mm
	if (r_line > m_radius) {
		return res;
	}
	//CNCC-459

	//求解切点坐标
	ProportionalityPoint(pointA, pointB, length_intercept / length_BA,
			circle_point_start);    //过渡起始点

	ProportionalityPoint(pointC, pointB, length_intercept / length_BC,
			circle_point_end);      //过渡终止点

	//求两切点连线中点坐标
	ProportionalityPoint(circle_point_start, circle_point_end, 0.5,
			middle_point);

	//求圆心坐标
	lamda = 1 / (cos(theta / 2) * cos(theta / 2)); //lamda=BO/BH, BH=BO*cos(theta/2)*cos(theta/2)
	ProportionalityPoint(middle_point, pointB, lamda, circle_point_center);

	/*double Rs = Distance(circle_point_start, circle_point_center);
	 double Re = Distance(circle_point_end, circle_point_center);
	 //计算得到的半径误差太大，则取消过渡
	 if(fabs(Rs-Re) > ZERO){
	 g_trace_info->PrintTrace(TRACE_INFO, CIRCLE_TRANSITION,
	 "<--CircleTransition::Circle2CircleTransition");
	 printf("radius error!\n");
	 return 0;
	 }*/

	//修改前一段数据
	dataB->axis_mov_data.dest_pos[0] = circle_point_start[0];
	dataB->axis_mov_data.dest_pos[1] = circle_point_start[1];
	dataB->axis_mov_data.dest_pos[2] = circle_point_start[2];

	//去除旧的path信息，初始化新的path信息
	Vector BStartVec = dataB->path->get_start_point();
	res = MakePathInfo(dataB, BStartVec);
	if (res != ERROR_NONE) {
		return res;
	}
	/*创建过渡圆弧段数据*/
	memcpy(transition_data, dataB, sizeof(CompileData)); //将模态信息赋给倒角段，倒角段自身的信息下面修改
	transition_data->interpolation_flag = 1; //插补标志

	/*计算法向量和插补指令*/
	if (segment_plane == 3) { //三维过渡圆弧
		transition_data->interpolation_type = G02_4;
		GetNormalVec(circle_point_start, circle_point_end, circle_point_center,
				m_circle_norm_vector);
	} else { //过渡圆弧在坐标平面内
		GetNormalVec(segment_plane, m_circle_norm_vector);
		//判断圆弧加工方向但不设置法向量。这一工作交给complile_data模块去做。
		int arc_direc = GetRotationDirection(circle_point_start,
				circle_point_end, circle_point_center);
		if (arc_direc == 1) { //逆时针圆弧
			transition_data->interpolation_type = G03;
		} else if (arc_direc == 0) { //顺时针圆弧
			transition_data->interpolation_type = G02;
		// 2017.6 重构，参考非总线 张瑞
		//2017.3.30 Tan Shiyong 002: Add other situations
		} else {
			return res;
			// 2017.3.30 Tan Shiyong 002: END
			// 2017.6 重构，参考非总线 张瑞
		}
	}

	//设置过渡段的参数
	transition_data->has_arc_end_point = true;
	transition_data->has_special_cmd = 1;
//    transition_data->coord_info.surface_flag = segment_plane;                       //圆弧所在平面标识
	transition_data->axis_mov_data.dest_pos[0] = circle_point_end[0]; //圆弧插补末点
	transition_data->axis_mov_data.dest_pos[1] = circle_point_end[1];
	transition_data->axis_mov_data.dest_pos[2] = circle_point_end[2];
	transition_data->extra_mov_data.extra_data[EX_I] =
			circle_point_center[0];      //圆弧插补圆心
	transition_data->extra_mov_data.extra_data[EX_J] =
			circle_point_center[1];
	transition_data->extra_mov_data.extra_data[EX_K] =
			circle_point_center[2];
	transition_data->extra_mov_data.extra_data[EX_I1] =
			m_circle_norm_vector[0];      //圆弧插补法向量
	transition_data->extra_mov_data.extra_data[EX_J1] =
			m_circle_norm_vector[1];
	transition_data->extra_mov_data.extra_data[EX_K1] =
			m_circle_norm_vector[2];
	transition_data->coord_info.surface_vector[0] =
			m_circle_norm_vector[0];      //圆弧插补法向量
	transition_data->coord_info.surface_vector[1] =
			m_circle_norm_vector[1];
	transition_data->coord_info.surface_vector[2] =
			m_circle_norm_vector[2];
	transition_data->extra_mov_data.extra_data[EX_R] = m_radius; //圆弧半径值
	transition_data->extra_mov_data.extra_data[EX_AR] = (PI - theta)
			* 180 / PI;    //圆弧张角值

	//生成path信息
	Vector startVec(dataB->axis_mov_data.dest_pos);
	if (transition_data->interpolation_type != G02_4) {
		//生成二维圆弧path，只需要目的节点
		res = transition_data->GeneratePath(startVec);
		if (res != ERROR_NONE) {
			return res;
		}
	} else {    //构造三维圆弧path信息， 生成三维圆弧path
		Vector endVec(transition_data->axis_mov_data.dest_pos);
		Vector centerVec(
				transition_data->extra_mov_data.extra_data + EX_I);
		Vector normalVec(
				transition_data->extra_mov_data.extra_data + EX_I1);
		transition_data->path = new ArcPath(startVec, endVec, centerVec,
				normalVec,
				transition_data->extra_mov_data.extra_data[EX_R]);
	}
	//修改过渡段之后的一段数据
	Vector CStartVec(transition_data->axis_mov_data.dest_pos[0],
			transition_data->axis_mov_data.dest_pos[1],
			transition_data->axis_mov_data.dest_pos[2]);
	res = MakePathInfo(dataC, CStartVec);
	transition_data->tool_compensation_info.insert_line_no++;
	if (res != ERROR_NONE) {
		return res;
	}
//	m_previous_segment_exist = true; //有数据未发送
	trans_complete = true;
	return res;
}

//实现线段与圆弧之间的圆弧过渡，并把需要发送给下层模块数据发送.
int CircleTransition::Line2CircleTransition(CompileData* dataB, CompileData* dataC, CompileData* transition_data, bool& trans_complete) {
//    g_trace_info->PrintTrace(TRACE_INFO, CIRCLE_TRANSITION,
//                "-->CircleTransition::Line2CircleTransition");
	int res = ERROR_NONE;
	trans_complete = false;
	/*各个临时变量*/
	double pointA[3], pointB[3], pointC[3], centerBC[3]; //对应m_data0，m_data1，m_data2的终点
	double vectorBA[3], vectorBObc[3];                //线段和交点到圆弧段圆心的方向向量,为计算夹角
	double theta_ABObc;                               //判断外接内切所用到的角度值
	int transiton_type = 0;                            //过渡类型，内切--0， 外接--1
	int circle_clockwise = 0;                          //记录圆弧旋转方向
	//double circle_normal_vec[3];                    //圆弧法向量
	double circle_point_start[3], circle_point_end[3], circle_point_center[3]; //圆弧倒角的起点终点圆心
	int segment_plane;                              //所在2维平面的标记
	double A[2], B[2], C[2], Obc[2], vec_tanB[2];  //各个关键点2维坐标
	//double OObc = 0;                               //圆心距
	double Rbc;                                     //圆弧BC的半径
	double norm_vec_BC[3];//norm_vecplane[3];							//圆弧BC的法向量

	//判断是否满足共面条件, 若不共面, 直接将数据段发送至下一模块
	//目前只能处理共处在一个与坐标平面平行的平面内的两段加工轨迹
	if ((segment_plane = IsLineArcCoplaner(dataB, dataC)) == -1) {
		return res;
	}

	/*初始化各个临时变量*/
	Vector dA = dataB->path->get_start_point();
	Vector dB = dataB->path->get_end_point();
	Vector dC = dataC->path->get_end_point();

	ArcPath* arc_BC = dynamic_cast <ArcPath*> (dataC->path);
	if (arc_BC == NULL) return res; // check if transform fails

	Vector center = arc_BC->get_center();
	Vector normal = arc_BC->get_normal();
	//G02 与平面法向量相反，G03与平面法向量相同   平面法向量进过镜像后变化 。  同理，切向量也变化.
	//若上述变化后直接用法向量正负或G02,G03判断符号。
	pointA[0] = dA.x();
	pointA[1] = dA.y();
	pointA[2] = dA.z();

	pointB[0] = dB.x();
	pointB[1] = dB.y();
	pointB[2] = dB.z();

	pointC[0] = dC.x();
	pointC[1] = dC.y();
	pointC[2] = dC.z();
	//加工圆弧段圆心
	centerBC[0] = center.x();
	centerBC[1] = center.y();
	centerBC[2] = center.z();
	//圆弧段的法向量
	norm_vec_BC[0] = normal.x();
	norm_vec_BC[1] = normal.y();
	norm_vec_BC[2] = normal.z();

	//加工圆弧段圆心
	//centerBC[0] = dataC->extra_mov_data.extra_data[EX_I];
	//centerBC[1] = dataC->extra_mov_data.extra_data[EX_J];
	//centerBC[2] = dataC->extra_mov_data.extra_data[EX_K];
	//圆弧段的法向量
	//norm_vec_BC[0] = dataC->extra_mov_data.extra_data[EX_I1];
	//norm_vec_BC[1] = dataC->extra_mov_data.extra_data[EX_J1];
	//norm_vec_BC[2] = dataC->extra_mov_data.extra_data[EX_K1];

	// 圆弧平面法向量
	//norm_vecplane[0]=dataC->coord_info.surface_vector[0];
	//norm_vecplane[1]=dataC->coord_info.surface_vector[1];
	//norm_vecplane[2]=dataC->coord_info.surface_vector[2];

	//加工圆弧段半径
	//Rbc = dataC->extra_mov_data.extra_data[EX_R];
	//半径校验，如果给定圆弧段的初末点到圆心的位置误差过大，则不计算
	Rbc = Distance(pointB, centerBC);

	//线段矢量
	vectorBA[0] = pointA[0] - pointB[0];
	vectorBA[1] = pointA[1] - pointB[1];
	vectorBA[2] = pointA[2] - pointB[2];
	//从两加工段交点指向加工圆弧段圆心的矢量
	vectorBObc[0] = centerBC[0] - pointB[0];
	vectorBObc[1] = centerBC[1] - pointB[1];
	vectorBObc[2] = centerBC[2] - pointB[2];

	//线段或圆弧的半径为0，则不过渡，用户误差设定很小，不过度
	if (norm(vectorBA) < ZERO || Rbc < ZERO
			|| (m_channel_config->arc_trans_err < LA_ZERO)) {
		return res;
	}

	//加工圆弧段的旋转方向
	//double sum_vec = norm_vec_BC[0] * norm_vecplane[0] + norm_vec_BC[1] * norm_vecplane[1] + norm_vec_BC[2] * norm_vecplane[2];
	double sum_vec = norm_vec_BC[0] + norm_vec_BC[1] + norm_vec_BC[2];
	if (sum_vec > HA_ZERO) {
		circle_clockwise = 1;    //逆时针
	} else if (sum_vec < (-1) * HA_ZERO) {
		circle_clockwise = 0;    //顺时针
	}

	//计算夹角用于判断内切，外接
	theta_ABObc = GetAngle(vectorBA, vectorBObc);
	//接近自然相切，圆弧过渡性能改善不大，无需过渡
	//超过用户设定的过于尖锐的转接情况，为保留尖角，亦无需过渡。
	Vector lineAB_end, circleBC_start;
	double vec_lineAB_tan[3] = { 0, 0, 0 };
	double vec_circleBC_start_tan[3] = { 0, 0, 0 };

	lineAB_end = dataB->path->get_end_tangent();
	lineAB_end.output(vec_lineAB_tan);
    //圆弧 BC起始点的切向量会随着坐标变化，坐标平面法向量方向的变化而改变。切向量是利用圆弧法向量 叉乘 端点-圆心
	circleBC_start = dataC->path->get_start_tangent();
	circleBC_start.output(vec_circleBC_start_tan);
	//求解直线方向向量与圆弧起始点切向量的夹角
	double theta_trans = GetAngle(vec_lineAB_tan, vec_circleBC_start_tan);

	if (theta_trans > fabs(PI - m_channel_config->arc_trans_angle_low)
			|| theta_trans
					< fabs(PI - m_channel_config->arc_trans_angle_high)) {
		return res;
	}

	/*获取加工平面坐标*/
	//坐标的顺序影响旋转的顺逆时针放向
	if (segment_plane == 0) {    //XY
		A[0] = pointA[0];   //X
		A[1] = pointA[1];   //Y

		B[0] = pointB[0];
		B[1] = pointB[1];

		C[0] = pointC[0];
		C[1] = pointC[1];

		Obc[0] = centerBC[0];
		Obc[1] = centerBC[1];

		vec_tanB[0] = vec_circleBC_start_tan[0];
		vec_tanB[1] = vec_circleBC_start_tan[1];

	} else if (segment_plane == 1) {   //ZX
		A[0] = pointA[2];   //Z
		A[1] = pointA[0];   //X

		B[0] = pointB[2];
		B[1] = pointB[0];

		C[0] = pointC[2];
		C[1] = pointC[0];

		Obc[0] = centerBC[2];
		Obc[1] = centerBC[0];

		vec_tanB[0] = vec_circleBC_start_tan[2];
		vec_tanB[1] = vec_circleBC_start_tan[0];

	} else if (segment_plane == 2) {   //YZ
		A[0] = pointA[1];   //Y
		A[1] = pointA[2];   //Z

		B[0] = pointB[1];
		B[1] = pointB[2];

		C[0] = pointC[1];
		C[1] = pointC[2];

		Obc[0] = centerBC[1];
		Obc[1] = centerBC[2];

		vec_tanB[0] = vec_circleBC_start_tan[1];
		vec_tanB[1] = vec_circleBC_start_tan[2];

	} else {
		return res;
	}

	//判断内切，外接
	if (theta_ABObc >= PI / 2) {            //外接
		transiton_type = 1;
	} else if (theta_ABObc < PI / 2) {     //内切
		transiton_type = 0;
	}

	double centerAngle = GetArcCenterAngle(pointB, pointC, centerBC, circle_clockwise); //获得圆弧张角值
	if (centerAngle == 0 || centerAngle == -1) {
		return res;
	}
	double Ot[2]; //最终解
	double solve_radius;
	double error = m_channel_config->arc_trans_err;
	//过渡圆弧起点和终点的坐标*/
	double pnt_start[2], pnt_end[2];
	//固定精度过渡
	if (SolveLine2Circle(A, B, C, Obc, Ot, solve_radius, vec_tanB, error,
			centerAngle, transiton_type, circle_clockwise, LA_ZERO, pnt_start,
			pnt_end) < 0) {
		return res;
	}

	//检测转接段和后续段
	bool arc_trans_done = CheckArcPath2D(pnt_start, pnt_end, Ot,
			m_channel_config->arc_rad_err);
	bool arc_succ_done = CheckArcPath2D(pnt_end, C, Obc,
			m_channel_config->arc_rad_err);

	//计算得到的半径误差太大，则取消过渡
	if (!arc_trans_done || !arc_succ_done) {
		return res;
	}
    /*
	//计算得到的半径误差太大，则采用低精度计算
	if (!arc_trans_done || !arc_succ_done) {
		//低精度过渡
		if (SolveLine2Circle(A, B, C, Obc, Ot, solve_radius, vec_tanB, error,
				centerAngle, transiton_type, circle_clockwise, LA_ZERO,
				pnt_start, pnt_end) < 0) {
			return res;
		}

		//检测转接段和后续段
		bool arc_trans_done = CheckArcPath2D(pnt_start, pnt_end, Ot,
				m_channel_config->arc_rad_err);
		bool arc_succ_done = CheckArcPath2D(pnt_end, C, Obc,
				m_channel_config->arc_rad_err);

		//计算得到的半径误差太大，则取消过渡
		if (!arc_trans_done || !arc_succ_done) {
			return res;
		}
	}
	*/

	// 2017.4.1 Tan Shiyong 006: CNCB-401, adding the checking to guarantee the actual err is acceptable for users
	double OtB = sqrt(pow(Ot[0] - B[0], 2) + pow(Ot[1] - B[1], 2));
	if (OtB - solve_radius - m_channel_config->arc_trans_err > LA_ZERO)
		return res; //when the err is larger than the specific, then cancel transition
	// 2017.4.1 Tan Shiyong 006: END

	/*计算过渡圆弧张角*/
	double vecOtE[2], vecOtF[2], centerAngle_trans;
	vecOtE[0] = pnt_start[0] - Ot[0];
	vecOtE[1] = pnt_start[1] - Ot[1];

	vecOtF[0] = pnt_end[0] - Ot[0];
	vecOtF[1] = pnt_end[1] - Ot[1];

	centerAngle_trans = GetAngle2D(vecOtE, vecOtF);
	m_radius = solve_radius;

	/*恢复三维立体坐标*/
	switch (segment_plane) {
	case 0:			//XY
		circle_point_start[0] = pnt_start[0];
		circle_point_start[1] = pnt_start[1];
		circle_point_start[2] = pointA[2];

		circle_point_end[0] = pnt_end[0];
		circle_point_end[1] = pnt_end[1];
		circle_point_end[2] = pointA[2];

		circle_point_center[0] = Ot[0];
		circle_point_center[1] = Ot[1];
		circle_point_center[2] = pointA[2];

		break;
	case 1:			//ZX
		circle_point_start[0] = pnt_start[1];
		circle_point_start[1] = pointA[1];
		circle_point_start[2] = pnt_start[0];

		circle_point_end[0] = pnt_end[1];
		circle_point_end[1] = pointA[1];
		circle_point_end[2] = pnt_end[0];

		circle_point_center[0] = Ot[1];
		circle_point_center[1] = pointA[1];
		circle_point_center[2] = Ot[0];

		break;
	case 2:			//YZ
		circle_point_start[0] = pointA[0];
		circle_point_start[1] = pnt_start[0];
		circle_point_start[2] = pnt_start[1];

		circle_point_end[0] = pointA[0];
		circle_point_end[1] = pnt_end[0];
		circle_point_end[2] = pnt_end[1];

		circle_point_center[0] = pointA[0];
		circle_point_center[1] = Ot[0];
		circle_point_center[2] = Ot[1];

		break;
	default:
		break;
	}

	/*发送数据到下一模块*/
	/*创建过渡圆弧段数据*/
	memcpy(transition_data, dataB, sizeof(CompileData)); //将模态信息赋给圆弧段，圆弧段自身的信息下面修改
	transition_data->interpolation_flag = 1; //插补标志

	//计算平面法向量，暂时作为圆弧法向量，等待后续修正
	GetNormalVec(segment_plane, m_circle_norm_vector);

	//判断圆弧加工方向,设置圆弧加工方向，圆弧法向量的正负由complie_data模块设置
	int trans_clockwise = GetRotationDirection(circle_point_start,
			circle_point_end, circle_point_center);
	if (trans_clockwise == 1) { //逆时针
		transition_data->interpolation_type = G03;
	} else if (trans_clockwise == 0) { //顺时针
		transition_data->interpolation_type = G02;
	} else if (trans_clockwise == 2) { //转角为PI
		if (transiton_type == 0) { //内切
			transition_data->interpolation_type =
					dataC->interpolation_type;
		} else { //外切情况下，转角不可能为PI
			return res;
		}
	} else {
		return res;
	}

	//根据圆弧所在的平面设置mask
	switch (segment_plane) {
	case 0: //XY
		transition_data->axis_mov_data.SetMask(0);
		transition_data->axis_mov_data.SetMask(1);
		break;
	case 1: //ZX
		transition_data->axis_mov_data.SetMask(2);
		transition_data->axis_mov_data.SetMask(0);
		break;
	case 2:
		transition_data->axis_mov_data.SetMask(1);
		transition_data->axis_mov_data.SetMask(2);
		break;
	default:
		break;
	}

	//设置过渡段参数
	transition_data->has_arc_end_point = true;
	transition_data->has_special_cmd = 1;
    //    transition_data->coord_info.surface_flag = segment_plane;    //圆弧所在平面的标识符
	transition_data->axis_mov_data.dest_pos[0] = circle_point_end[0]; //圆弧插补末点
	transition_data->axis_mov_data.dest_pos[1] = circle_point_end[1];
	transition_data->axis_mov_data.dest_pos[2] = circle_point_end[2];
	transition_data->extra_mov_data.extra_data[EX_I] =
			circle_point_center[0];      //圆弧插补圆心
	transition_data->extra_mov_data.extra_data[EX_J] =
			circle_point_center[1];
	transition_data->extra_mov_data.extra_data[EX_K] =
			circle_point_center[2];
	transition_data->extra_mov_data.extra_data[EX_I1] =
			m_circle_norm_vector[0];      //圆弧插补法向量
	transition_data->extra_mov_data.extra_data[EX_J1] =
			m_circle_norm_vector[1];
	transition_data->extra_mov_data.extra_data[EX_K1] =
			m_circle_norm_vector[2];
	transition_data->coord_info.surface_vector[0] =
			m_circle_norm_vector[0];      //圆弧插补法向量
	transition_data->coord_info.surface_vector[1] =
			m_circle_norm_vector[1];
	transition_data->coord_info.surface_vector[2] =
			m_circle_norm_vector[2];
	transition_data->extra_mov_data.extra_data[EX_R] = m_radius; //圆弧半径值
	transition_data->extra_mov_data.extra_data[EX_AR] =
			centerAngle_trans * 180 / PI;    //圆弧张角值

	//修改并发送前一段数据
	dataB->axis_mov_data.dest_pos[0] = circle_point_start[0];
	dataB->axis_mov_data.dest_pos[1] = circle_point_start[1];
	dataB->axis_mov_data.dest_pos[2] = circle_point_start[2];

	Vector BStartVec = dataB->path->get_start_point();
	res = MakePathInfo(dataB, BStartVec);
	if (res != ERROR_NONE) {
		return res;
	}

	//初始化新的path信息
	Vector startVec(dataB->axis_mov_data.dest_pos[0],
			dataB->axis_mov_data.dest_pos[1],
			dataB->axis_mov_data.dest_pos[2]);

	res = transition_data->GeneratePath(startVec);
	transition_data->tool_compensation_info.insert_line_no++;
	if (res != ERROR_NONE) {
		return res;
	}

	//修改后一段数据
	Vector CStartVec(transition_data->axis_mov_data.dest_pos[0],
			transition_data->axis_mov_data.dest_pos[1],
			transition_data->axis_mov_data.dest_pos[2]);
	res = MakePathInfo(dataC, CStartVec);
	if (res != ERROR_NONE) {

		return res;
	}

    //	m_previous_segment_exist = true; //有数据未发送
	trans_complete = true;
	return res;
}

//实现圆弧与线段之间的圆弧过渡，并把需要发送给下层模块数据发送.
int CircleTransition::Circle2LineTransition(CompileData* dataB,
        CompileData* dataC, CompileData* transition_data, bool& trans_complete) {
    /*将圆弧与线段之间的过渡转化为线段与圆弧之间的过渡*/
    //g_trace_info->PrintTrace(TRACE_INFO, CIRCLE_TRANSITION,
               // "-->CircleTransition::Circle2LineTransition");
    int res = ERROR_NONE;
    trans_complete = false;
    /*各个临时变量*/
    double pointA[3], pointB[3], pointC[3], centerAB[3];         //对应m_data0，m_data1，m_data2的终点
    double vectorBC[3], vectorBOab[3];                //线段和交点到圆弧段圆心的方向向量,为计算夹角
    double theta_CBOab;                               //判断外接内切所用到的角度值
    int transiton_type = 0;                            //过渡类型，内切--0， 外接--1
    int circle_clockwise = 0;                          //记录圆弧旋转方向
    //double circle_normal_vec[3];                    //圆弧法向量
    double circle_point_start[3],  circle_point_end[3],
            circle_point_center[3];                 //圆弧倒角的起点终点圆心SolveLine2Circle
    int segment_plane;                              //所在2维平面的标记
    double A[2], B[2], C[2], Oab[2], vec_tanB[2];  //各个关键点2维坐标
    //double OOab = 0.0;                                    //圆心距
    double Rab;                                     //圆弧AB的半径
    double norm_vec_AB[3];//norm_vecplane[3];							//圆弧AB的法向量


    //判断是否满足共面条件, 若不共面, 直接将数据段发送至下一模块
    //目前只能处理共处在一个与坐标平面平行的平面内的两段加工轨迹
    if((segment_plane = IsArcCoplaner(dataB, dataC)) == -1) {
        return res;
    }

    /*初始化各个临时变量*/
	/*初始化各个临时变量*/
	Vector dA = dataB->path->get_start_point();
	Vector dB = dataB->path->get_end_point();
	Vector dC = dataC->path->get_end_point();

	ArcPath* arc_AB = dynamic_cast <ArcPath*> (dataB->path);
	if (arc_AB == NULL) return res; // check if transform fails

	Vector center = arc_AB->get_center();
	Vector normal = arc_AB->get_normal();
	//G02 与平面法向量相反，G03与平面法向量相同   平面法向量进过镜像后变化 。  同理，切向量也变化.
	//若上述变化后直接用法向量正负或G02,G03判断符号。
	pointA[0] = dA.x();
	pointA[1] = dA.y();
	pointA[2] = dA.z();

	pointB[0] = dB.x();
	pointB[1] = dB.y();;
	pointB[2] = dB.z();;

	pointC[0] = dC.x();
	pointC[1] = dC.y();
	pointC[2] = dC.z();

    centerAB[0] = center.x();
    centerAB[1] = center.y();
    centerAB[2] = center.z();
    //圆弧段的法向量
	norm_vec_AB[0] = normal.x();
	norm_vec_AB[1] = normal.y();
	norm_vec_AB[2] = normal.z();

	//centerAB[0] = dataB->extra_mov_data.extra_data[EX_I];
	//centerAB[1] = dataB->extra_mov_data.extra_data[EX_J];
	//centerAB[2] = dataB->extra_mov_data.extra_data[EX_K];
	//圆弧段的法向量
	//norm_vec_AB[0] = dataB->extra_mov_data.extra_data[EX_I1];
	//norm_vec_AB[1] = dataB->extra_mov_data.extra_data[EX_J1];
	//norm_vec_AB[2] = dataB->extra_mov_data.extra_data[EX_K1];
	// 圆弧平面法向量
	//norm_vecplane[0]=dataB->coord_info.surface_vector[0];
	//norm_vecplane[1]=dataB->coord_info.surface_vector[1];
	//norm_vecplane[2]=dataB->coord_info.surface_vector[2];

    //Rab = dataB->extra_mov_data.extra_data[EX_R];
    Rab = Distance(pointB, centerAB);

    vectorBC[0] = pointC[0] - pointB[0];
    vectorBC[1] = pointC[1] - pointB[1];
    vectorBC[2] = pointC[2] - pointB[2];

    vectorBOab[0] = centerAB[0] - pointB[0];
    vectorBOab[1] = centerAB[1] - pointB[1];
    vectorBOab[2] = centerAB[2] - pointB[2];

    //线段或圆弧的半径为0，则不过渡
	if (norm(vectorBC) < ZERO || Rab < ZERO
			|| (m_channel_config->arc_trans_err < LA_ZERO)){
		return res;
	}

	//double sum_vec = norm_vec_AB[0] * norm_vecplane[0] + norm_vec_AB[1] * norm_vecplane[1] + norm_vec_AB[2] * norm_vecplane[2];
	double sum_vec = norm_vec_AB[0]  + norm_vec_AB[1] + norm_vec_AB[2] ;
	if (sum_vec > HA_ZERO) {
		circle_clockwise = 1;    //逆时针
	} else if (sum_vec < (-1) * HA_ZERO) {
		circle_clockwise = 0;    //顺时针
	}

	//计算夹角用于判断内切，外接
    theta_CBOab = GetAngle(vectorBC, vectorBOab);

	//超过用户设定的过于尖锐的转接情况，为保留尖角，亦无需过渡。
	Vector lineBC_start, circle_AB_end;
	double vec_lineBC_tan[3] = { 0, 0, 0 };
	double vec_circleAB_end_tan[3] = { 0, 0, 0 };

	lineBC_start = dataC->path->get_start_tangent();
	lineBC_start.output(vec_lineBC_tan);
	circle_AB_end = dataB->path->get_end_tangent();
	circle_AB_end.output(vec_circleAB_end_tan);

	//求解直线方向向量与圆弧末点切向量的夹角
	double theta_trans = GetAngle(vec_circleAB_end_tan, vec_lineBC_tan);

	if(theta_trans > fabs(PI - m_channel_config->arc_trans_angle_low)||
			theta_trans < fabs(PI - m_channel_config->arc_trans_angle_high)){
		return res;
	}
    /*获取加工平面坐标*/
    //坐标的顺序影响旋转的顺逆时针放向
    if(segment_plane == 0) {//XY
        A[0] = pointA[0];   //X
        A[1] = pointA[1];   //Y

        B[0] = pointB[0];
        B[1] = pointB[1];

        C[0] = pointC[0];
        C[1] = pointC[1];

        Oab[0] = centerAB[0];
        Oab[1] = centerAB[1];

		vec_tanB[0] = vec_circleAB_end_tan[0];
		vec_tanB[1] = vec_circleAB_end_tan[1];

    }else if(segment_plane == 1) {//ZX
        A[0] = pointA[2];   //Z
        A[1] = pointA[0];   //X

        B[0] = pointB[2];
        B[1] = pointB[0];

        C[0] = pointC[2];
        C[1] = pointC[0];

        Oab[0] = centerAB[2];
        Oab[1] = centerAB[0];

		vec_tanB[0] = vec_circleAB_end_tan[2];
		vec_tanB[1] = vec_circleAB_end_tan[0];

    }else if(segment_plane == 2) {//YZ
        A[0] = pointA[1];   //Y
        A[1] = pointA[2];   //Z

        B[0] = pointB[1];
        B[1] = pointB[2];

        C[0] = pointC[1];
        C[1] = pointC[2];

        Oab[0] = centerAB[1];
        Oab[1] = centerAB[2];

		vec_tanB[0] = vec_circleAB_end_tan[1];
		vec_tanB[1] = vec_circleAB_end_tan[2];

    }else {
        return res;
    }

    //判断内切，外接
    if(theta_CBOab >= PI/2) {//外接
        transiton_type = 1;
    }else if(theta_CBOab < PI/2) {//内切
        transiton_type = 0;
    }

    double centerAngle = GetArcCenterAngle(pointA, pointB, centerAB, circle_clockwise); //获得圆弧张角值
	if(centerAngle == 0 || centerAngle == -1 ) {
        return res;
    }

	double Ot[2];        //最终解圆心坐标
	double solve_radius;        //过渡半径
	double error = m_channel_config->arc_trans_err;
	//过渡圆弧起点和终点的坐标*/
	double pnt_start[2], pnt_end[2];
	//使用固定精度计算，如无解，则不做过渡
	if (SolveCircle2Line(A, B, C, Oab, Ot, solve_radius, vec_tanB, error,
			centerAngle, transiton_type, circle_clockwise, LA_ZERO, pnt_start,
			pnt_end) < 0) {
		return res;
	}

    //计算得到的半径误差太大，说明存在接近0的小数不兼容的问题，则使用低精度，重新计算
	bool arc_prec_done = CheckArcPath2D(A, pnt_start, Oab, m_channel_config->arc_rad_err);
	bool arc_trans_done = CheckArcPath2D(pnt_start, pnt_end, Ot, m_channel_config->arc_rad_err);
	//降低精度，仍不能保证圆心计算正确，则不过渡
	if (!arc_prec_done || !arc_trans_done) {
		return res;
	}

    /*
	if(!arc_prec_done || !arc_trans_done){
		//低精度计算，如无解，则不过渡
		if (SolveCircle2Line(A, B, C, Oab, Ot, solve_radius, vec_tanB, error,
				centerAngle, transiton_type, circle_clockwise, LA_ZERO,
				pnt_start, pnt_end) < 0) {
			return res;
		}
		//计算得到的半径误差太大，说明存在接近0的小数不兼容的问题，则使用低精度，重新计算
		bool arc_prec_done = CheckArcPath2D(A, pnt_start, Oab, m_channel_config->arc_rad_err);
		bool arc_trans_done = CheckArcPath2D(pnt_start, pnt_end, Ot, m_channel_config->arc_rad_err);

		//降低精度，仍不能保证圆心计算正确，则不过渡
		if(!arc_prec_done || !arc_trans_done){
			return res;
		}
	}
	*/

	// 2017.4.1 Tan Shiyong 006: CNCB-401, adding the checking to guarantee the actual err is acceptable for users //张瑞 ，修正公式，若OtB - solve_radius 由于计算误差，差别特别小的精度，则会引起不过度情况。
	double OtB = sqrt(pow(Ot[0] - B[0], 2) + pow(Ot[1] - B[1], 2));
	if (OtB - solve_radius - m_channel_config->arc_trans_err > LA_ZERO)
		return res; //when the err is larger than the specific, then cancel transition
	// 2017.4.1 Tan Shiyong 006: END

    /*计算过渡圆弧张角*/
    double vecOtE[2], vecOtF[2], centerAngle_trans;
    vecOtE[0] = pnt_start[0] - Ot[0];
    vecOtE[1] = pnt_start[1] - Ot[1];

    vecOtF[0] = pnt_end[0] - Ot[0];
	vecOtF[1] = pnt_end[1] - Ot[1];

    centerAngle_trans = GetAngle2D(vecOtE, vecOtF);
	m_radius=solve_radius;

    /*恢复三维立体坐标*/
    switch(segment_plane) {
        case 0://XY
            circle_point_start[0] = pnt_start[0];
            circle_point_start[1] = pnt_start[1];
            circle_point_start[2] = pointA[2];

            circle_point_end[0] = pnt_end[0];
            circle_point_end[1] = pnt_end[1];
            circle_point_end[2] = pointA[2];

            circle_point_center[0] = Ot[0];
            circle_point_center[1] = Ot[1];
            circle_point_center[2] = pointA[2];

            break;
        case 1://ZX
            circle_point_start[0] = pnt_start[1];
            circle_point_start[1] = pointA[1];
            circle_point_start[2] = pnt_start[0];

            circle_point_end[0] = pnt_end[1];
            circle_point_end[1] = pointA[1];
            circle_point_end[2] = pnt_end[0];

            circle_point_center[0] = Ot[1];
            circle_point_center[1] = pointA[1];
            circle_point_center[2] = Ot[0];

            break;
        case 2://YZ
            circle_point_start[0] = pointA[0];
            circle_point_start[1] = pnt_start[0];
            circle_point_start[2] = pnt_start[1];

            circle_point_end[0] = pointA[0];
            circle_point_end[1] = pnt_end[0];
            circle_point_end[2] = pnt_end[1];

            circle_point_center[0] = pointA[0];
            circle_point_center[1] = Ot[0];
            circle_point_center[2] = Ot[1];

            break;
        default:
            break;
    }

    /*发送数据到下一模块*/

	/*创建并发送过渡圆弧段数据*/
	memcpy(transition_data, dataB, sizeof(CompileData)); //将模态信息赋给倒角段，倒角段自身的信息下面修改
	transition_data->interpolation_flag = 1; //插补标志

	//计算平面法向量，暂时作为圆弧法向量，等待后续修正
	GetNormalVec(segment_plane, m_circle_norm_vector);

	//判断圆弧加工方向,设置圆弧加工方向，圆弧法向量是否反向由complie_data模块设置
	int trans_clockwise = GetRotationDirection(circle_point_start,
			circle_point_end, circle_point_center);
	if (trans_clockwise == 1) {
		transition_data->interpolation_type = G03;
	} else if (trans_clockwise == 0) {
		transition_data->interpolation_type = G02;
	} else if (trans_clockwise == 2) {
		if (transiton_type == 0) { //内切
			transition_data->interpolation_type =
					dataB->interpolation_type;
		} else {
			return res;
		}
	} else {
		return res;
	}

	//根据圆弧所在的平面设置mask
	switch (segment_plane) {
	case 0: //XY
		transition_data->axis_mov_data.SetMask(0);
		transition_data->axis_mov_data.SetMask(1);
		break;
	case 1: //ZX
		transition_data->axis_mov_data.SetMask(2);
		transition_data->axis_mov_data.SetMask(0);
		break;
	case 2:
		transition_data->axis_mov_data.SetMask(1);
		transition_data->axis_mov_data.SetMask(2);
		break;
	default:
		break;
	}

	//设置圆弧段参数
	transition_data->has_arc_end_point = true;
	transition_data->has_special_cmd = 1;
    //    transition_data->coord_info.surface_flag = segment_plane;    //圆弧所在平面的标识符
	transition_data->axis_mov_data.dest_pos[0] = circle_point_end[0]; //圆弧插补末点
	transition_data->axis_mov_data.dest_pos[1] = circle_point_end[1];
	transition_data->axis_mov_data.dest_pos[2] = circle_point_end[2];
	transition_data->extra_mov_data.extra_data[EX_I] =
			circle_point_center[0];      //圆弧插补圆心
	transition_data->extra_mov_data.extra_data[EX_J] =
			circle_point_center[1];
	transition_data->extra_mov_data.extra_data[EX_K] =
			circle_point_center[2];
	transition_data->extra_mov_data.extra_data[EX_I1] =
			m_circle_norm_vector[0];      //圆弧插补法向量
	transition_data->extra_mov_data.extra_data[EX_J1] =
			m_circle_norm_vector[1];
	transition_data->extra_mov_data.extra_data[EX_K1] =
			m_circle_norm_vector[2];
	transition_data->coord_info.surface_vector[0] =
			m_circle_norm_vector[0];      //圆弧插补法向量
	transition_data->coord_info.surface_vector[1] =
			m_circle_norm_vector[1];
	transition_data->coord_info.surface_vector[2] =
			m_circle_norm_vector[2];
	transition_data->extra_mov_data.extra_data[EX_R] = m_radius; //圆弧半径值
	transition_data->extra_mov_data.extra_data[EX_AR] =
			centerAngle_trans * 180 / PI;    //圆弧张角值

	//修改并发送前一段数据
	dataB->axis_mov_data.dest_pos[0] = circle_point_start[0];
	dataB->axis_mov_data.dest_pos[1] = circle_point_start[1];
	dataB->axis_mov_data.dest_pos[2] = circle_point_start[2];

	Vector BStartVec = dataB->path->get_start_point();
	res = MakePathInfo(dataB, BStartVec);
	if (res != ERROR_NONE) {

		return res;
	}

	//圆弧段path
	Vector startVec(dataB->axis_mov_data.dest_pos[0],
			dataB->axis_mov_data.dest_pos[1],
			dataB->axis_mov_data.dest_pos[2]);
	res = transition_data->GeneratePath(startVec);
	transition_data->tool_compensation_info.insert_line_no++;

	if (res != ERROR_NONE) {
		return res;
	}

	//修改后一段数据
	Vector CStartVec(transition_data->axis_mov_data.dest_pos[0],
			transition_data->axis_mov_data.dest_pos[1],
			transition_data->axis_mov_data.dest_pos[2]);
	res = MakePathInfo(dataC, CStartVec);
	if (res != ERROR_NONE) {
		return res;
	}

    //	m_previous_segment_exist = true; //有数据未发送
	trans_complete = true;
	return res;
}

//实现圆弧与圆弧之间的圆弧过渡，并把需要发送给下层模块数据发送.
int CircleTransition::Circle2CircleTransition(CompileData* dataB, CompileData* dataC, CompileData* transition_data, bool& trans_complete) {
    //g_trace_info->PrintTrace(TRACE_INFO, CIRCLE_TRANSITION,
     //               "-->CircleTransition::Circle2CircleTransition");
    int res = ERROR_NONE;
    trans_complete = false;
    /*各个临时变量*/
    double pointA[3], pointB[3], pointC[3],
    centerAB[3], centerBC[3];                       //对应m_data0，m_data1，m_data2的终点,及两段圆弧的圆心
	//double vectorBOab[3], vectorBObc[3];             //线段和交点到圆弧段圆心的方向向量,为计算夹角
    double center_angle_AOB, center_angle_BOC;      //判断外接内切所用到的角度值
    //int transiton_type;                             //过渡类型，内切--0， 外接--1，混合--2(与AB外接)，混合--3(与BC外接)，
    //double circle_normal_vec[3];                    //圆弧法向量
    int circle_clockwiseAB = 0, circle_clockwiseBC = 0, circle_clockwise_trans = 0;     //记录圆弧旋转方向
    double circle_point_start[3] = {0},  circle_point_end[3] = {0},
            circle_point_center[3] = {0};                 //圆弧倒角的起点终点圆心
    int segment_plane;                              //所在2维平面的标记
    double A[2], B[2], C[2], Oab[2], Obc[2],vec_tanB[2];//切向量B点圆弧;//各个关键点2维坐标
    //double OOab, OObc;                              //圆心距
    double Rab, Rbc;                                //圆弧AB,BC的半径
	double norm_vec_AB[3], norm_vec_BC[3];// norm_vecplane_AB[3], norm_vecplane_BC[3];//圆弧AB，和圆弧BC的法向量

    //判断是否满足共面条件, 若不共面, 直接将数据段发送至下一模块
    //目前只能处理共处在一个与坐标平面平行的平面内的两段加工轨迹
    if((segment_plane = IsArcCoplaner(dataB, dataC)) == -1) {
        return res;
    }

    /*初始化各个临时变量*/
	Vector dA = dataB->path->get_start_point();
	Vector dB = dataB->path->get_end_point();

	ArcPath* arc_AB = dynamic_cast <ArcPath*> (dataB->path);
	if (arc_AB == NULL) return res; // check if transform fails
	Vector ABcenter = arc_AB->get_center();
	Vector ABnormal = arc_AB->get_normal();

	Vector dC = dataC->path->get_end_point();

	ArcPath* arc_BC = dynamic_cast <ArcPath*> (dataC->path);
	if (arc_BC == NULL) return res; // check if transform fails
	Vector BCcenter = arc_BC->get_center();
	Vector BCnormal = arc_BC->get_normal();

	pointA[0] = dA.x();
	pointA[1] = dA.y();
	pointA[2] = dA.z();

	pointB[0] = dB.x();
	pointB[1] = dB.y();
	pointB[2] = dB.z();

	pointC[0] = dC.x();
	pointC[1] = dC.y();
	pointC[2] = dC.z();

    centerAB[0] = ABcenter.x();
    centerAB[1] = ABcenter.y();
    centerAB[2] = ABcenter.z();

    norm_vec_AB[0]= ABnormal.x();
    norm_vec_AB[1]= ABnormal.y();
    norm_vec_AB[2]= ABnormal.z();

    centerBC[0] = BCcenter.x();
    centerBC[1] = BCcenter.y();
    centerBC[2] = BCcenter.z();

    norm_vec_BC[0]= BCnormal.x();
	norm_vec_BC[1]= BCnormal.y();
	norm_vec_BC[2]= BCnormal.z();

	//centerAB[0] = dataB->extra_mov_data.extra_data[EX_I];
	//centerAB[1] = dataB->extra_mov_data.extra_data[EX_J];
	//centerAB[2] = dataB->extra_mov_data.extra_data[EX_K];

	//norm_vec_AB[0] = dataB->extra_mov_data.extra_data[EX_I1];
	//norm_vec_AB[1] = dataB->extra_mov_data.extra_data[EX_J1];
	//norm_vec_AB[2] = dataB->extra_mov_data.extra_data[EX_K1];

	//centerBC[0] = dataC->extra_mov_data.extra_data[EX_I];
	//centerBC[1] = dataC->extra_mov_data.extra_data[EX_J];
	//centerBC[2] = dataC->extra_mov_data.extra_data[EX_K];

	//norm_vec_BC[0] = dataC->extra_mov_data.extra_data[EX_I1];
	//norm_vec_BC[1] = dataC->extra_mov_data.extra_data[EX_J1];
	//norm_vec_BC[2] = dataC->extra_mov_data.extra_data[EX_K1];

	// 圆弧AB平面法向量
	//norm_vecplane_AB[0]=dataB->coord_info.surface_vector[0];
	//norm_vecplane_AB[1]=dataB->coord_info.surface_vector[1];
	//norm_vecplane_AB[2]=dataB->coord_info.surface_vector[2];
	// 圆弧BC平面法向量
	//norm_vecplane_BC[0]=dataC->coord_info.surface_vector[0];
	//norm_vecplane_BC[1]=dataC->coord_info.surface_vector[1];
	//norm_vecplane_BC[2]=dataC->coord_info.surface_vector[2];

    Rab = Distance(pointB, centerAB);
    Rbc = Distance(pointB, centerBC);

    //vectorBOab[0] = centerAB[0] - pointB[0];
    //vectorBOab[1] = centerAB[1] - pointB[1];
    //vectorBOab[2] = centerAB[2] - pointB[2];

    //vectorBObc[0] = centerBC[0] - pointB[0];
    //vectorBObc[1] = centerBC[1] - pointB[1];
    //vectorBObc[2] = centerBC[2] - pointB[2];

    //任意一段圆弧的半径为0，则不过渡
	if (Rab < ZERO || Rbc < ZERO
			|| (m_channel_config->arc_trans_err < LA_ZERO)){
		return res;
	}

	//判断圆弧旋转方向
	//double sum_AB = norm_vec_AB[0] * norm_vecplane_AB[0]
	//		+ norm_vec_AB[1] * norm_vecplane_AB[1]
	//		+ norm_vec_AB[2] * norm_vecplane_AB[2];
	double sum_AB = norm_vec_AB[0]+ norm_vec_AB[1]+ norm_vec_AB[2] ;
	if (sum_AB < (-1) * HA_ZERO) {
		circle_clockwiseAB = 0;		//clockwise  顺时针 0，逆时针为1
	} else if (sum_AB > HA_ZERO) {
		circle_clockwiseAB = 1;		//counter-clockwise
	}

	//double sum_BC = norm_vec_BC[0] * norm_vecplane_BC[0]
	//		+ norm_vec_BC[1] * norm_vecplane_BC[1]
	//		+ norm_vec_BC[2] * norm_vecplane_BC[2];
	double sum_BC = norm_vec_BC[0] + norm_vec_BC[1] + norm_vec_BC[2];
	if (sum_BC < (-1) * HA_ZERO) {
		circle_clockwiseBC = 0;		//clockwise  顺时针 0，逆时针为1
	} else if (sum_BC > HA_ZERO) {
		circle_clockwiseBC = 1;		//counter-clockwise
	}

    //获取圆心角
    center_angle_AOB = GetArcCenterAngle(pointA, pointB, centerAB, circle_clockwiseAB);
    center_angle_BOC = GetArcCenterAngle(pointB, pointC, centerBC, circle_clockwiseBC);

    if(center_angle_AOB == 0 || center_angle_AOB == -1 || center_angle_BOC == 0 || center_angle_BOC == -1) {
        //g_trace_info->PrintTrace(TRACE_INFO, CIRCLE_TRANSITION,
        //        "<--CircleTransition::Circle2CircleTransition");
        return res;
    }

	//自然相切，转角接近PI，不过渡
    //超过用户设定的过于尖锐的转接情况，为保留尖角，亦无需过渡。
	Vector circle_AB_end, circle_BC_start;
	double vec_circleAB_end_tan[3] = { 0, 0, 0 };
	double vec_circleBC_start_tan[3] = { 0, 0, 0 };

	circle_AB_end = dataB->path->get_end_tangent();
	circle_AB_end.output(vec_circleAB_end_tan);

	circle_BC_start = dataC->path->get_start_tangent();
	circle_BC_start.output(vec_circleBC_start_tan);

	//求解方向向量与圆弧末点切向量的夹角
	double theta_trans = GetAngle(vec_circleAB_end_tan, vec_circleBC_start_tan);

	if(theta_trans > fabs(PI - m_channel_config->arc_trans_angle_low) ||
			theta_trans < fabs(PI - m_channel_config->arc_trans_angle_high)){
		return res;
	}

    /*获取加工平面坐标*/
    //坐标的顺序影响旋转的顺逆时针放向
    if(segment_plane == 0) {//XY
        A[0] = pointA[0];   //X
        A[1] = pointA[1];   //Y

        B[0] = pointB[0];
        B[1] = pointB[1];

        C[0] = pointC[0];
        C[1] = pointC[1];

        Oab[0] = centerAB[0];
        Oab[1] = centerAB[1];

        Obc[0] = centerBC[0];
        Obc[1] = centerBC[1];

		vec_tanB[0] = vec_circleAB_end_tan[0];
		vec_tanB[1] = vec_circleAB_end_tan[1];

    }else if(segment_plane == 1) {//ZX
        A[0] = pointA[2];   //Z
        A[1] = pointA[0];   //X

        B[0] = pointB[2];
        B[1] = pointB[0];

        C[0] = pointC[2];
        C[1] = pointC[0];

        Oab[0] = centerAB[2];
        Oab[1] = centerAB[0];

        Obc[0] = centerBC[2];
        Obc[1] = centerBC[0];

		vec_tanB[0] = vec_circleAB_end_tan[2];
		vec_tanB[1] = vec_circleAB_end_tan[0];

    }else if(segment_plane == 2) {//YZ
        A[0] = pointA[1];   //Y
        A[1] = pointA[2];   //Z

        B[0] = pointB[1];
        B[1] = pointB[2];

        C[0] = pointC[1];
        C[1] = pointC[2];

        Oab[0] = centerAB[1];
        Oab[1] = centerAB[2];

        Obc[0] = centerBC[1];
        Obc[1] = centerBC[2];

		vec_tanB[0] = vec_circleAB_end_tan[1];
		vec_tanB[1] = vec_circleAB_end_tan[2];

    }else {
        return res;
    }


    /*判断各种情况*/
	//从A到C，交点与两段圆弧圆心的连线旋转方向
	int center_clockwiseABC = GetRotationDirection(centerAB, centerBC, pointB); // 0 顺时针 1 逆时针  -1 ：错误和0   2 ：pi角度
	double Ot[2]; //最终解
	double solve_radius;
	double error = m_channel_config->arc_trans_err;
	//过渡圆弧起点和终点的坐标*/
	double pnt_start[2], pnt_end[2];

    //使用固定精度计算，如无解，则不做过渡
	if (SolveCircle2Circle(A, B, C, Oab, Obc, Ot, solve_radius, vec_tanB, error,
			center_angle_AOB, center_angle_BOC, circle_clockwiseAB,
			circle_clockwiseBC, center_clockwiseABC, circle_clockwise_trans,
			LA_ZERO, pnt_start, pnt_end) < 0) {
		return res;
	}

    //始末过渡半径计算的误差
	bool arc_prec_done = CheckArcPath2D(A, pnt_start, Oab, m_channel_config->arc_rad_err);
	bool arc_trans_done = CheckArcPath2D(pnt_start, pnt_end, Ot, m_channel_config->arc_rad_err);
	bool arc_succ_done = CheckArcPath2D(pnt_end, C, Obc, m_channel_config->arc_rad_err);

	//固定精度，仍不能保证圆心计算正确，则不过渡
	if(!arc_prec_done || !arc_trans_done || !arc_succ_done){
		return res;
	}

	/*
	//计算得到的半径误差太大，说明存在接近0的小数不兼容的问题，则使用低精度，重新计算
	if(!arc_prec_done || !arc_trans_done || !arc_succ_done){
		//重新计算切点，即过渡圆弧起点和终点的坐标
		//使用低精度计算，如无解，则不做过渡
		if (SolveCircle2Circle(A, B, C, Oab, Obc, Ot, solve_radius, vec_tanB,
				error, center_angle_AOB, center_angle_BOC, circle_clockwiseAB,
				circle_clockwiseBC, center_clockwiseABC, circle_clockwise_trans,
				LA_ZERO, pnt_start, pnt_end) < 0) {
			return res;
		}

		//检测转接段和后续段
		bool arc_prec_done = CheckArcPath2D(A, pnt_start, Oab, m_channel_config->arc_rad_err);
		bool arc_trans_done = CheckArcPath2D(pnt_start, pnt_end, Ot, m_channel_config->arc_rad_err);
		bool arc_succ_done = CheckArcPath2D(pnt_end, C, Obc, m_channel_config->arc_rad_err);

		//降低精度，仍不能保证圆心计算正确，则不过渡
		if(!arc_prec_done || !arc_trans_done || !arc_succ_done){
			return res;
		}
    }
     */
	//计算的到圆心距的误差，由二次解方程组引起
	//double err_s = fabs(Distance2D(Ot, Oab)-OOab);
	//double err_e = fabs(Distance2D(Ot, Obc)-OObc);
	//double err_calc = max(err_s,err_e);
	//解方程组引起的误差太大，说明接近自然转接，则不过渡
	//if(err_calc > m_channel_config->arc_rad_err) {
		//g_trace_info->PrintTrace(TRACE_INFO, CIRCLE_TRANSITION,
		//		"<--CircleTransition::Circle2CircleTransition");
	//	return res;
	//}

	// 2017.4.1 Tan Shiyong 006: CNCB-401, adding the checking to guarantee the actual err is acceptable for users
	double OtB = sqrt(pow(Ot[0] - B[0], 2) + pow(Ot[1] - B[1], 2));
	if (OtB - solve_radius - m_channel_config->arc_trans_err > LA_ZERO)
		return res; //when the err is larger than the specific, then cancel transition
	// 2017.4.1 Tan Shiyong 006: END


    //获取过渡圆弧张角
	double vecOtE[2], vecOtF[2], centerAngle_trans;
	vecOtE[0] = pnt_start[0] - Ot[0];
	vecOtE[1] = pnt_start[1] - Ot[1];

	vecOtF[0] = pnt_end[0] - Ot[0];
	vecOtF[1] = pnt_end[1] - Ot[1];

	centerAngle_trans = GetAngle2D(vecOtE, vecOtF);
	m_radius = solve_radius;
    /*恢复三维坐标*/
    switch(segment_plane) {
        case 0://XY
            circle_point_start[0] = pnt_start[0];
            circle_point_start[1] = pnt_start[1];
            circle_point_start[2] = pointA[2];

            circle_point_end[0] = pnt_end[0];
            circle_point_end[1] = pnt_end[1];
            circle_point_end[2] = pointA[2];

            circle_point_center[0] = Ot[0];
            circle_point_center[1] = Ot[1];
            circle_point_center[2] = pointA[2];

            break;
        case 1://ZX
            circle_point_start[0] = pnt_start[1];
            circle_point_start[1] = pointA[1];
            circle_point_start[2] = pnt_start[0];

            circle_point_end[0] = pnt_end[1];
            circle_point_end[1] = pointA[1];
            circle_point_end[2] = pnt_end[0];

            circle_point_center[0] = Ot[1];
            circle_point_center[1] = pointA[1];
            circle_point_center[2] = Ot[0];

            break;
        case 2://YZ
            circle_point_start[0] = pointA[0];
            circle_point_start[1] = pnt_start[0];
            circle_point_start[2] = pnt_start[1];

            circle_point_end[0] = pointA[0];
            circle_point_end[1] = pnt_end[0];
            circle_point_end[2] = pnt_end[1];

            circle_point_center[0] = pointA[0];
            circle_point_center[1] = Ot[0];
            circle_point_center[2] = Ot[1];

            break;
        default:
            break;
    }

    /*发送数据到下一模块*/

	/*创建并发送过渡圆弧段数据*/

	//计算平面法向量，暂时作为圆弧法向量，等待后续修正
	GetNormalVec(segment_plane, m_circle_norm_vector);
	memcpy(transition_data, dataB, sizeof(CompileData));
	transition_data->interpolation_flag = 1; //插补标志

	//判断圆弧加工方向,设置圆弧加工方向，法向量是否反向由compile_data模块设置
	if (circle_clockwise_trans == 1) {
		transition_data->interpolation_type = G03;
	} else if (circle_clockwise_trans == 0) {
		transition_data->interpolation_type = G02;
	}

	//根据圆弧所在的平面设置mask
	switch (segment_plane) {
	case 0: //XY
		transition_data->axis_mov_data.SetMask(0);
		transition_data->axis_mov_data.SetMask(1);
		break;
	case 1: //ZX
		transition_data->axis_mov_data.SetMask(2);
		transition_data->axis_mov_data.SetMask(0);
		break;
	case 2:
		transition_data->axis_mov_data.SetMask(1);
		transition_data->axis_mov_data.SetMask(2);
		break;
	default:
		break;
	}

	//设置圆弧段参数
	transition_data->has_arc_end_point = true;
	transition_data->has_special_cmd = 1;
//    transition_data->coord_info.surface_flag = segment_plane;        //圆弧所在平面的标识符
	transition_data->axis_mov_data.dest_pos[0] = circle_point_end[0]; //圆弧插补末点
	transition_data->axis_mov_data.dest_pos[1] = circle_point_end[1];
	transition_data->axis_mov_data.dest_pos[2] = circle_point_end[2];
	transition_data->extra_mov_data.extra_data[EX_I] =
			circle_point_center[0];      //圆弧插补圆心
	transition_data->extra_mov_data.extra_data[EX_J] =
			circle_point_center[1];
	transition_data->extra_mov_data.extra_data[EX_K] =
			circle_point_center[2];
	transition_data->extra_mov_data.extra_data[EX_I1] =
			m_circle_norm_vector[0];      //圆弧插补法向量
	transition_data->extra_mov_data.extra_data[EX_J1] =
			m_circle_norm_vector[1];
	transition_data->extra_mov_data.extra_data[EX_K1] =
			m_circle_norm_vector[2];
	transition_data->coord_info.surface_vector[0] =
			m_circle_norm_vector[0];      //圆弧插补法向量为compile_data模块提供
	transition_data->coord_info.surface_vector[1] =
			m_circle_norm_vector[1];
	transition_data->coord_info.surface_vector[2] =
			m_circle_norm_vector[2];
	transition_data->extra_mov_data.extra_data[EX_R] = m_radius; //圆弧半径值
	transition_data->extra_mov_data.extra_data[EX_AR] =
			centerAngle_trans * 180 / PI;    //圆弧张角值

	//修改并发送前一段数据
	dataB->axis_mov_data.dest_pos[0] = circle_point_start[0];
	dataB->axis_mov_data.dest_pos[1] = circle_point_start[1];
	dataB->axis_mov_data.dest_pos[2] = circle_point_start[2];

	Vector BStartVec = dataB->path->get_start_point();
	res = MakePathInfo(dataB, BStartVec);
	if (res != ERROR_NONE) {
		return res;
	}

	//圆弧段path
	Vector startVec(dataB->axis_mov_data.dest_pos[0],
			dataB->axis_mov_data.dest_pos[1],
			dataB->axis_mov_data.dest_pos[2]);
	res = transition_data->GeneratePath(startVec);
	transition_data->tool_compensation_info.insert_line_no++;
	if (res != ERROR_NONE) {

		return res;
	}
	//修改后一段数据
	Vector CStartVec(transition_data->axis_mov_data.dest_pos[0],
			transition_data->axis_mov_data.dest_pos[1],
			transition_data->axis_mov_data.dest_pos[2]);
	res = MakePathInfo(dataC, CStartVec);
	if (res != ERROR_NONE) {
		return res;
	}

//	m_previous_segment_exist = true;
	trans_complete = true;
	return res;
}

//按给定精度求解直线到圆弧的过渡圆心
int CircleTransition::SolveLine2Circle(double* A, double* B, double* C,double* Obc,
		double* Ot,double& solve_radius, double* vec_tanB, double error, double centerAngle,
		int transiton_type, int circle_clockwise, const double D_ZERO, double* pnt_start, double* pnt_end) {

	//向量AB和ObcB,AB长度和圆半径
	double vecAB[2], vecOB[2];

	vecAB[0] = B[0] - A[0];
	vecAB[1] = B[1] - A[1];

	double D = sqrt(vecAB[0] * vecAB[0] + vecAB[1] * vecAB[1]);

	vecOB[0] = B[0] - Obc[0];
	vecOB[1] = B[1] - Obc[1];

	double Rbc = sqrt(vecOB[0] * vecOB[0] + vecOB[1] * vecOB[1]);

	int flag1 = 0, flag2 = 0, flag3 = 0, f4 = 0, tag1 = 0, tag2 = 0; //相关标志位,f4 有正解标志,tag1,tag2是转接限制类型
	double limit_Err = 0;    //误差限制值
	double TEMP1, TEMP2;    //误差限制中间变量值
	double P[2]; //切线延长线的一点
	double length_BSlu, length_intercept, lamda, OObc; //切点计算变量 length_AB = D

	//第一个方程  首先判断圆心方向  |(y2-y1)x-（x2-x1）y+(x2y1-x1y2)|=r1*d;
	//判断 flag1
	P[0] = B[0] + vec_tanB[0];
	P[1] = B[1] + vec_tanB[1];

	double Pflag1 = (B[1] - A[1]) * P[0] - (B[0] - A[0]) * P[1] + A[1] * B[0] - A[0] * B[1];       //切线上一点到直线距离
	double Pflag2 = (B[1] - A[1]) * Obc[0] - (B[0] - A[0]) * Obc[1]	+ A[1] * B[0] - A[0] * B[1];  //圆心到直线距离不带绝对值的分子
	double f1 = (B[0] - Obc[0]) * (B[0] - A[0])	+ (B[1] - Obc[1]) * (B[1] - A[1]);  //用B点判断，之前用P点判断，（相切的时候修正f1,用A点坐标判断）
	if (Pflag1 > LA_ZERO) {
		flag1 = 1;
	} else if (Pflag1 < -1*LA_ZERO) {
		flag1 = -1;
	} else {
		//判断相切的时候是否顺向相切，反向把圆心坐标带入判断
		if (vec_tanB[0] * vecAB[0] < 0 || vec_tanB[1] * vecAB[1] < 0) {
			if (Pflag2 > LA_ZERO) {
				flag1 = 1;
			} else if (Pflag2 < -1*LA_ZERO) {
				flag1 = -1;
			}
			//修正f1, 相切的时候判断圆心位置用A点坐标
			f1 = (A[0] - Obc[0]) * (B[0] - A[0])	+ (A[1] - Obc[1]) * (B[1] - A[1]);
		} else {
			return -1; //顺向相切，不需要转接
		}
	}

	//计算AB和ObcB的夹角判断内接和外切,用来判断标志位  半径加减标志位flag2
	double lObcline; //圆心到直线距离
	//double theta = GetAngle(vecAB, vecOB);
	if (transiton_type == 1) {	//(theta>=pi/2){	//外接
		flag2 = 1;
		//外接判断弓高
		//加入判断、限制条件
		lObcline = fabs(Pflag2) / D;
		if (Pflag2 > LA_ZERO) {
			flag3 = 1;
		} else if (Pflag2 < -1*LA_ZERO) {
			flag3 = -1;
		} else {
			flag3 = 0;
		}
		//计算误差限制值
		limit_Err = Rbc + flag1 * flag3 * lObcline;  //优弧和劣弧

	} else {
		flag2 = -1;        //内接
		lObcline = fabs(Pflag2) / D;
		if (Pflag2 > LA_ZERO) {
			flag3 = 1;
		} else if (Pflag2 < -1*LA_ZERO) {
			flag3 = -1;
		} else {
			flag3 = 0;
		}
		//计算误差限制值
		TEMP1 = Rbc + flag1 * flag3 * lObcline;  //优弧和劣弧 弓高
		TEMP2 = Rbc * Rbc - lObcline * lObcline;
		limit_Err = sqrt(TEMP2 + TEMP1 * TEMP1 / 4) - TEMP1 / 2;
	}
	//误差过大，修正误差
	if (error - limit_Err>=-0.0000001)  //////临界情况修正，由于计算limitErr误差引起
		error = limit_Err / 2;

	/*解方程组	//消元法，将一个变量由另一变量表示，带入另一方程，得到一个一元二次方程
	(y2-y1)x+（x1-x2)y+(x2y1-x1y2)=r*D*flag1;
	(x-Obc(1,1))^2+(y-Obc(1,2))^2=(Rbc+flag2*r)^2
	(x-x2)^2+(y-y2)^2=(r+error)^2;  型如ax +by +c=dr
	*/

	double slu[2][2], slur[2];  //方程的解
	int slu_cnt; //方程的解的个数
	double A0, B0, C0, D0, A1, B1, C1, D1, Z; //解方程组所需的各个参数

	A0 = B[1] - A[1];
	B0 = A[0] - B[0];
	C0 = A[1] * B[0] - A[0] * B[1];
	D0 = D * flag1;

	A1 = B[0] - Obc[0];
	B1 = B[1] - Obc[1];
	C1 = -0.5 * (Rbc * Rbc - error * error + B[0] * B[0] + B[1] * B[1] - Obc[0] * Obc[0] - Obc[1] * Obc[1]);
	D1 = (Rbc * flag2 - error);
	Z = error;

	//先解方程组
	if (Solvefunctions(A0, B0, C0, D0, A1, B1, C1, D1, B, Z, slu,
			slur, slu_cnt, D_ZERO) < 0) {
		return -1;
	}
	//判断解的情况
	//判断直线是过圆心Obc垂直于AB的直线
	//double f1 = (B[0] - Obc[0]) * (B[0] - A[0])	+ (B[1] - Obc[1]) * (B[1] - A[1]);  //用B点判断，之前用P点判断
	double f2;
	for (int i = 0; i < slu_cnt; i++) {
		if (slur[i] > 0) {
			//当方程解的半径大于0时，判断解位置是否正确
			f2 = (slu[i][0] - Obc[0]) * (B[0] - A[0]) + (slu[i][1] - Obc[1]) * (B[1] - A[1]);
			if (f1 * f2 > 0) {        //相切的时候是0，此时只能解出一组正解，待修正
				solve_radius = slur[i];
				Ot[0] = slu[i][0];
				Ot[1] = slu[i][1];
				f4 = 1;
			}
		}

	}
	if (f4 < 1) {
		return -1;
	}

	/*计算切点，即过渡圆弧起点和终点的坐标*/
	//圆弧起点坐标
	length_BSlu = Distance2D(Ot, B);
	length_intercept = sqrt(length_BSlu * length_BSlu - solve_radius * solve_radius);
	//length_AB = Distance2D(A, B);

	//if (length_intercept > D) {
	if (length_intercept > D/2) {     ////张瑞，前一段直线的长度大于 AB/2 则不满足条件  2017/8/15
		tag1 = 0;
	} else {
		tag1 = 1;
	}

	lamda = length_intercept / D;
	ProportionalityPoint2D(A, B, lamda, pnt_start);

	//圆弧终点坐标
	OObc = Distance2D(Ot, Obc);
	lamda = Rbc / OObc;
	ProportionalityPoint2D(Ot, Obc, lamda, pnt_end);

	/*计算过渡圆弧张角*/
	double vecOtF[2], centerAngle_trans;//vecOtE[2],
	//vecOtE[0] = B[0] - Obc[0];
	//vecOtE[1] = B[1] - Obc[1];

	vecOtF[0] = pnt_end[0] - Obc[0];
	vecOtF[1] = pnt_end[1] - Obc[1];

	centerAngle_trans = GetAngle2D(vecOB, vecOtF);
	//if (centerAngle_trans > fabs(centerAngle / 2)) {
	if (centerAngle_trans > fabs(centerAngle / 3)) {  //张瑞，后面的圆弧段的角度用1/3，不能到一半
		tag2 = 0;
	} else {
		tag2 = 1;
	}

	//////对于上述情况存在不满足解的情况下，重新求临界的解。
	if (tag1 * tag2 == 0) {

		f4 = 0;  //标志位重置
		//情况2.
		if ((tag1 == 0) && (tag2 > 0)) {
			/*
			 A1 = B[1] - A[1];
			 B1 = A[0] - B[0];
			 C1 = A[1] * B[0] - A[0] * B[1];
			 D1 = D * flag1;

			 A0 = B[0] - A[0];
			 B0 = B[1] - A[1];
			 C0 = A[0] * (A[0] - B[0]) + A[1] * (A[1] - B[1]);
			 D0 = 0;
			 */
			double midAB[2];              ////张瑞，前一段的中点坐标，不满足条件要用到   2017/8/15
			midAB[0] = (A[0] + B[0]) / 2;
			midAB[1] = (A[1] + B[1]) / 2;
			//midAB[2] = (A[2] + B[2]) / 2;

			A1 = B[1] - A[1];   //点到直线的距离，不需要去更改Ａ
			B1 = A[0] - B[0];
			C1 = A[1] * B[0] - A[0] * B[1];
			D1 = D * flag1;

			A0 = B[0] - midAB[0];
			B0 = B[1] - midAB[1];
			C0 = midAB[0] * (midAB[0] - B[0]) + midAB[1] * (midAB[1] - B[1]);
			D0 = 0;
			Z = flag2 * Rbc;

			//先解方程组
			if (Solvefunctions(A0, B0, C0, D0, A1, B1, C1, D1, Obc, Z, slu,
					slur, slu_cnt, D_ZERO) < 0) {
				return -1;
			}
			//判断解的情况
			for (int i = 0; i < slu_cnt; i++) {
				if (slur[i] > 0) { //当方程解的半径大于0时，判断解位置是否正确
					//判断直线是过圆心Obc垂直于AB的直线
					//f1=(P[0]-Obc[0])*(B[0]-A[0])+(P[1]-Obc[1])*(B[1]-A[1]);
					f2 = (slu[i][0] - Obc[0]) * (B[0] - A[0]) + (slu[i][1] - Obc[1]) * (B[1] - A[1]);
					if (f1 * f2 > 0) {
						solve_radius = slur[i];
						Ot[0] = slu[i][0];
						Ot[1] = slu[i][1];
						f4 = 1;
					}
				}
			}
			if (f4 < 1) {
				return -1;
			}
			//圆弧起点坐标
			//pnt_start[0] = A[0];
			//pnt_start[1] = A[1];
			pnt_start[0] = midAB[0];
			pnt_start[1] = midAB[1];

			length_BSlu = Distance2D(Ot, B);
			length_intercept = sqrt(length_BSlu * length_BSlu - solve_radius * solve_radius);

			//圆弧终点坐标
			OObc = Distance2D(Ot, Obc);
			lamda = Rbc / OObc;
			ProportionalityPoint2D(Ot, Obc, lamda, pnt_end);

			vecOtF[0] = pnt_end[0] - Obc[0];
			vecOtF[1] = pnt_end[1] - Obc[1];
			centerAngle_trans = GetAngle2D(vecOB, vecOtF);

		} else if ((tag1 > 0) && (tag2 == 0)) {
			//情况3

			//求圆弧中点,1/3处的点
			double midPoint[2];
			//旋转矩阵变化求中点，圆心角已知的centerAngle。绕ObcB旋转centerAngle/2的角度。。
			//vecOB[0] = B[0] - Obc[0];
			//vecOB[1] = B[1] - Obc[1];
			if (circle_clockwise == 1) {			//乘旋转矩阵,逆时针
				midPoint[0] = cos(centerAngle / 3) * vecOB[0] + (-1) * sin(centerAngle / 3) * vecOB[1] + Obc[0];
				midPoint[1] = sin(centerAngle / 3) * vecOB[0] + cos(centerAngle / 3) * vecOB[1] + Obc[1];
			} else {			//乘旋转矩阵,顺时针
				centerAngle = (-1) * centerAngle;
				midPoint[0] = cos(centerAngle / 3) * vecOB[0] + (-1) * sin(centerAngle / 3) * vecOB[1] + Obc[0];
				midPoint[1] = sin(centerAngle / 3) * vecOB[0] + cos(centerAngle / 3) * vecOB[1] + Obc[1];
			}

			////解方程
			A1 = B[1] - A[1];
			B1 = A[0] - B[0];
			C1 = A[1] * B[0] - A[0] * B[1];
			D1 = D * flag1;

			A0 = Obc[1] - midPoint[1];
			B0 = -1 * (Obc[0] - midPoint[0]);
			C0 = Obc[0] * midPoint[1] - Obc[1] * midPoint[0];
			D0 = 0;
			Z = flag2 * Rbc;

			//先解方程组
			if (Solvefunctions(A0, B0, C0, D0, A1, B1, C1, D1, Obc, Z, slu,
					slur, slu_cnt, D_ZERO) < 0) {
				return -1;
			}
			//判断解的情况
			for (int i = 0; i < slu_cnt; i++) {
				if (slur[i] > 0) { //当方程解的半径大于0时，判断解位置是否正确
					//判断直线是过圆心Obc垂直于AB的直线
					//f1=(P[0]-Obc[0])*(B[0]-A[0])+(P[1]-Obc[1])*(B[1]-A[1]);
					f2 = (slu[i][0] - Obc[0]) * (B[0] - A[0]) + (slu[i][1] - Obc[1]) * (B[1] - A[1]);
					if (f1 * f2 > 0) {
						solve_radius = slur[i];
						Ot[0] = slu[i][0];
						Ot[1] = slu[i][1];
						f4 = 1;
					}
				}
			}

			if (f4 < 1) {
				return -1;
			}
			//圆弧终点坐标
			pnt_end[0] = midPoint[0];
			pnt_end[1] = midPoint[1];

			//圆弧起点坐标
			length_BSlu = Distance2D(Ot, B);
			length_intercept = sqrt(length_BSlu * length_BSlu - solve_radius * solve_radius);
			//length_AB = Distance2D(A, B);

			lamda = length_intercept / D;
			ProportionalityPoint2D(A, B, lamda, pnt_start);

			vecOtF[0] = pnt_end[0] - Obc[0];
			vecOtF[1] = pnt_end[1] - Obc[1];
			centerAngle_trans = GetAngle2D(vecOB, vecOtF);

		} else if ((tag1 == 0) && (tag2 == 0)) {

			//求圆弧中点   1/3点
			double midPoint[2];
			//旋转矩阵变化求中点，圆心角已知的centerAngle。绕ObcB旋转centerAngle/2的角度。。
			//vecOB[0] = B[0] - Obc[0];
			//vecOB[1] = B[1] - Obc[1];
			if (circle_clockwise == 1) {			//乘旋转矩阵,逆时针
				midPoint[0] = cos(centerAngle / 3) * vecOB[0] + (-1) * sin(centerAngle / 3) * vecOB[1] + Obc[0];
				midPoint[1] = sin(centerAngle / 3) * vecOB[0] + cos(centerAngle / 3) * vecOB[1] + Obc[1];
			} else {			//乘旋转矩阵,顺时针
				centerAngle = (-1) * centerAngle;
				midPoint[0] = cos(centerAngle / 3) * vecOB[0] + (-1) * sin(centerAngle / 3) * vecOB[1] + Obc[0];
				midPoint[1] = sin(centerAngle / 3) * vecOB[0] + cos(centerAngle / 3) * vecOB[1] + Obc[1];
			}
			//求直线中点
			double midAB[2];              ////张瑞，前一段的中点坐标，不满足条件要用到   2017/8/15
			midAB[0] = (A[0] + B[0]) / 2;
			midAB[1] = (A[1] + B[1]) / 2;
			//midAB[2] = (A[2] + B[2]) / 2;

			double crossPoint[2], Crition; //求交点，判断限制点

			A0 = Obc[1] - midPoint[1];
			B0 = midPoint[0] - Obc[0];
			C0 = midPoint[1] * Obc[0] - midPoint[0] * Obc[1];

			A1 = B[0] - midAB[0];
			B1 = B[1] - midAB[1];
			C1 = midAB[0] * (midAB[0] - B[0]) + midAB[1] * (midAB[1] - B[1]);

			Crition = A1 * B0 - A0 * B1;

			if (fabs(Crition)<D_ZERO) {
				return -1;
			}
			//crossPoint[1] = -1*(A1 * C0 - A0 * C1) / (A1 * B0 - A0 * B1); //修正解焦點方程
			crossPoint[1] = -1*(A1 * C0 - A0 * C1) / Crition;

			if (fabs(A0) > D_ZERO) {
				crossPoint[0] = -1 * (B0 * crossPoint[1] + C0) / A0;
			} else if (fabs(A1) > D_ZERO) {
				crossPoint[0] = -1 * (B1 * crossPoint[1] + C1) / A1;
			} else {
				return -1;
			}

			double ll1 = Distance2D(crossPoint, midAB);
			double ll2 = Distance2D(crossPoint, midPoint);
			////情况4，两种状态
			if (ll1 >= ll2) {
				//同情况2   //点到直线的距离,不需要更改为midAB,如果把Ａ点更改为midAB,D1相应的要更改为Ｄ/２*flag1;
				A1 = B[1] - A[1];
				B1 = A[0] - B[0];
				C1 = A[1] * B[0] - A[0] * B[1];
				D1 = D * flag1;

				A0 = B[0] - midAB[0];
				B0 = B[1] - midAB[1];
				C0 = midAB[0] * (midAB[0] - B[0]) + midAB[1] * (midAB[1] - B[1]);
				D0 = 0;
				Z = flag2 * Rbc;

				//先解方程组
				if (Solvefunctions(A0, B0, C0, D0, A1, B1, C1, D1, Obc, Z, slu,
						slur, slu_cnt, D_ZERO) < 0) {
					return -1;
				}
				//判断解的情况
				for (int i = 0; i < slu_cnt; i++) {
					if (slur[i] > 0) { //当方程解的半径大于0时，判断解位置是否正确
						//判断直线是过圆心Obc垂直于AB的直线
						//f1=(P[0]-Obc[0])*(B[0]-A[0])+(P[1]-Obc[1])*(B[1]-A[1]);
						f2 = (slu[i][0] - Obc[0]) * (B[0] - A[0]) + (slu[i][1] - Obc[1]) * (B[1] - A[1]);
						if (f1 * f2 > 0) {
							solve_radius = slur[i];
							Ot[0] = slu[i][0];
							Ot[1] = slu[i][1];
							f4 = 1;
						}
					}
				}
				if (f4 < 1) {
					return -1;
				}
				//圆弧起点坐标
				pnt_start[0] = midAB[0];
				pnt_start[1] = midAB[1];

				length_BSlu = Distance2D(Ot, B);
				length_intercept = sqrt(length_BSlu * length_BSlu - solve_radius * solve_radius);

				//圆弧终点坐标
				OObc = Distance2D(Ot, Obc);
				lamda = Rbc / OObc;
				ProportionalityPoint2D(Ot, Obc, lamda, pnt_end);

				vecOtF[0] = pnt_end[0] - Obc[0];
				vecOtF[1] = pnt_end[1] - Obc[1];
				centerAngle_trans = GetAngle2D(vecOB, vecOtF);

			} else {
				//同情况3
				////解方程
				A1 = B[1] - A[1];
				B1 = A[0] - B[0];
				C1 = A[1] * B[0] - A[0] * B[1];
				D1 = D * flag1;

				A0 = Obc[1] - midPoint[1];
				B0 = -1 * (Obc[0] - midPoint[0]);
				C0 = Obc[0] * midPoint[1] - Obc[1] * midPoint[0];
				D0 = 0;
				Z = flag2 * Rbc;

				//先解方程组
				if (Solvefunctions(A0, B0, C0, D0, A1, B1, C1, D1, Obc, Z, slu,
						slur, slu_cnt, D_ZERO) < 0) {
					return -1;
				}
				//判断解的情况
				for (int i = 0; i < slu_cnt; i++) {
					if (slur[i] >= 0) { //当方程解的半径大于0时，判断解位置是否正确
						//判断直线是过圆心Obc垂直于AB的直线
						//f1=(P[0]-Obc[0])*(B[0]-A[0])+(P[1]-Obc[1])*(B[1]-A[1]);
						f2 = (slu[i][0] - Obc[0]) * (B[0] - A[0]) + (slu[i][1] - Obc[1]) * (B[1] - A[1]);
						if (f1 * f2 > 0) {
							solve_radius = slur[i];
							Ot[0] = slu[i][0];
							Ot[1] = slu[i][1];
							f4 = 1;
						}
					}
				}

				if (f4 < 1) {
					return -1;
				}
				//圆弧终点坐标
				pnt_end[0] = midPoint[0];
				pnt_end[1] = midPoint[1];

				//圆弧起点坐标
				length_BSlu = Distance2D(Ot, B);
				length_intercept = sqrt(length_BSlu * length_BSlu - solve_radius * solve_radius);
				//length_AB = Distance2D(A, B);

				lamda = length_intercept / D;
				ProportionalityPoint2D(A, B, lamda, pnt_start);

				vecOtF[0] = pnt_end[0] - Obc[0];
				vecOtF[1] = pnt_end[1] - Obc[1];
				centerAngle_trans = GetAngle2D(vecOB, vecOtF);
			}
		}

		if ((length_intercept - D > LA_ZERO)   //Todo:更改转接的所需要距离之后，不在需要判断
				|| (centerAngle_trans - fabs(centerAngle / 2) > LA_ZERO)) {
			return -1;
		}

	} else {
		//不处理，情况1
	}

	return 0;
}

//按给定精度求解圆弧到直线的过渡圆心
int CircleTransition::SolveCircle2Line(double* A, double* B, double* C,double* Oab,
		double* Ot,double& solve_radius, double* vec_tanB, double error, double centerAngle,
		int transiton_type,int circle_clockwise,const double D_ZERO, double* pnt_start, double* pnt_end) {

	//向量CB和ObcB,CB长度和圆半径
	double vecCB[2], vecOB[2];

	vecCB[0] = B[0] - C[0];
	vecCB[1] = B[1] - C[1];

	double D = sqrt(vecCB[0] * vecCB[0] + vecCB[1] * vecCB[1]);

	vecOB[0] = B[0] - Oab[0];
	vecOB[1] = B[1] - Oab[1];

	double Rab = sqrt(vecOB[0] * vecOB[0] + vecOB[1] * vecOB[1]);

	int flag1 = 0, flag2 = 0, flag3 = 0, f4 = 0, tag1 = 0, tag2 = 0;//相关标志位,f4 有正解标志,tag1,tag2是转接限制类型
	double limit_Err = 0;						 //误差限制值
	double TEMP1, TEMP2;						 //误差限制中间变量值
	double P[2]; //切线延长线的一点
	double length_BSlu, length_intercept, lamda, OOab; //切点计算变量  ，length_CB==D,

	//第一个方程  首先判断圆心方向  |(y2-y3)x-（x2-x3）y+(x2y3-x3y2)|=r1*d;
	//判断 flag1
	P[0] = B[0] - vec_tanB[0];
	P[1] = B[1] - vec_tanB[1];

	double Pflag1 = (B[1] - C[1]) * P[0] - (B[0] - C[0]) * P[1] + C[1] * B[0] - C[0] * B[1];       //切线上一点到直线距离
	double Pflag2 = (B[1] - C[1]) * Oab[0] - (B[0] - C[0]) * Oab[1]	+ C[1] * B[0] - C[0] * B[1];  //圆心到直线距离不带绝对值的分子
	double f1 = (B[0] - Oab[0]) * (B[0] - C[0])	+ (B[1] - Oab[1]) * (B[1] - C[1]);  //用B点判断，之前用P点判断，(如果相切的话，用线段BC 上一点判断，此时用C点判断，在相切的内部修正f1)
	if (Pflag1 > LA_ZERO) {
		flag1 = 1;
	} else if (Pflag1 <-1*LA_ZERO) {
		flag1 = -1;
	} else {
		//判断相切的时候是否顺向相切，反向把圆心坐标带入判断
		if (vec_tanB[0] * vecCB[0] > 0 || vec_tanB[1] * vecCB[1] > 0) {
			if (Pflag2 > LA_ZERO) {
				flag1 = 1;
			} else if (Pflag2 < -1*LA_ZERO) {
				flag1 = -1;
			}
			//修正f1,相切的时候
			f1 = (C[0] - Oab[0]) * (B[0] - C[0])	+ (C[1] - Oab[1]) * (B[1] - C[1]);
		} else {
			return -1; //顺向相切，不需要转接
		}
	}
	//计算AB和ObcB的夹角判断内接和外切,用来判断标志位  半径加减标志位flag2
	double lObcline; //圆心到直线距离
	//double theta = GetAngle(vecAB, vecOB);
	if (transiton_type == 1) {	//(theta>=pi/2){	//外接
		flag2 = 1;
		//外接判断弓高
		//加入判断、限制条件
		lObcline = fabs(Pflag2) / D;
		if (Pflag2 > LA_ZERO) {
			flag3 = 1;
		} else if (Pflag2 < -1*LA_ZERO) {
			flag3 = -1;
		} else {
			flag3 = 0;
		}
		//计算误差限制值
		limit_Err = Rab + flag1 * flag3 * lObcline;  //优弧和劣弧

	} else {
		flag2 = -1;        //内接
		lObcline = fabs(Pflag2) / D;
		if (Pflag2 > LA_ZERO) {
			flag3 = 1;
		} else if (Pflag2 < -1*LA_ZERO) {
			flag3 = -1;
		} else {
			flag3 = 0;
		}
		//计算误差限制值
		TEMP1 = Rab + flag1 * flag3 * lObcline;  //优弧和劣弧 弓高
		TEMP2 = Rab * Rab - lObcline * lObcline;
		limit_Err = sqrt(TEMP2 + TEMP1 * TEMP1 / 4) - TEMP1 / 2;
	}
	//误差过大，修正误差
	if (error - limit_Err >= -0.0000001)  //////临界情况修正，由于计算limitErr误差引起
		error = limit_Err / 2;
	/*解方程组	//消元法，将一个变量由另一变量表示，带入另一方程，得到一个一元二次方程
	(y2-y3)x+（x3-x2)y+(x2y3-x3y2)=r*D*flag;
	(x-Oab(1,1))^2+(y-Oab(1,2))^2=(flag2*Rab+r)^2
	(x-x2)^2+(y-y2)^2=(r+error)^2;  型如ax +by +c=dr
	*/

	double slu[2][2], slur[2];  //方程的解
	int slu_cnt; //方程的解的个数
	double A0, B0, C0, D0, A1, B1, C1, D1, Z; //解方程组所需的各个参数

	A0 = B[1] - C[1];
	B0 = C[0] - B[0];
	C0 = C[1] * B[0] - C[0] * B[1];
	D0 = D * flag1;

	A1 = B[0] - Oab[0];
	B1 = B[1] - Oab[1];
	C1 = -0.5 * (Rab * Rab - error * error + B[0] * B[0] + B[1] * B[1] - Oab[0] * Oab[0] - Oab[1] * Oab[1]);
	D1 = (Rab * flag2 - error);
	Z = error;

	//先解方程组
	if (Solvefunctions(A0, B0, C0, D0, A1, B1, C1, D1, B, Z, slu,
			slur, slu_cnt, D_ZERO) < 0) {
		return -1;
	}
	//判断解的情况
	//判断直线是过圆心Oab垂直于BC的直线
	//double f1 = (B[0] - Oab[0]) * (B[0] - C[0])	+ (B[1] - Oab[1]) * (B[1] - C[1]);  //用B点判断，之前用P点判断
	double f2;
	for (int i = 0; i < slu_cnt; i++) {
		if (slur[i] > 0) {
			//当方程解的半径大于0时，判断解位置是否正确
			f2 = (slu[i][0] - Oab[0]) * (B[0] - C[0]) + (slu[i][1] - Oab[1]) * (B[1] - C[1]);
			if (f1 * f2 > 0) {
				solve_radius = slur[i];
				Ot[0] = slu[i][0];
				Ot[1] = slu[i][1];
				f4 = 1;
			}
		}
	}
	if (f4 < 1) {
		return -1;
	}

	/*计算切点，即过渡圆弧起点和终点的坐标*/
	//圆弧终点坐标
	length_BSlu = Distance2D(Ot, B);
	length_intercept = sqrt(length_BSlu * length_BSlu - solve_radius * solve_radius);
	//length_CB = Distance2D(C, B);

	if (length_intercept > D / 3) {  //过度段后一段直线的1/3 张瑞  2017/8/15
		tag2 = 0;
	} else {
		tag2 = 1;
	}

	lamda = length_intercept / D;
	ProportionalityPoint2D(C, B, lamda, pnt_end);

	//圆弧起点坐标
	OOab = Distance2D(Ot, Oab);
	lamda = Rab / OOab;
	ProportionalityPoint2D(Ot, Oab, lamda, pnt_start);

	/*计算过渡圆弧张角*/
	double  vecOabF[2], centerAngle_trans;//vecOabE[2]
	//vecOabE[0] = B[0] - Oab[0];
	//vecOabE[1] = B[1] - Oab[1];

	vecOabF[0] = pnt_start[0] - Oab[0];
	vecOabF[1] = pnt_start[1] - Oab[1];

	centerAngle_trans = GetAngle2D(vecOB, vecOabF);
	if (centerAngle_trans > fabs(centerAngle / 2)) { //前一段大于过度张角的一半，重新计算过度  张瑞 2017/8/15
		tag1 = 0;
	} else {
		tag1 = 1;
	}

	//////对于上述情况存在不满足解的情况下，重新求临界的解。
	if (tag1 * tag2 == 0) {

		f4 = 0;  //标志位重置
		//情况2.
		if ((tag1 == 0) && (tag2 > 0)) {

			double midPoint[2],vecOA[2];
			vecOA[0] = A[0] - Oab[0];
			vecOA[1] = A[1] - Oab[1];
			//旋转矩阵变化求中点，圆心角已知的centerAngle。绕ObcA旋转centerAngle/2的角度。。
			if (circle_clockwise == 1) {			//乘旋转矩阵,逆时针
				midPoint[0] = cos(centerAngle / 2) * vecOA[0] + (-1) * sin(centerAngle / 2) * vecOA[1] + Oab[0];
				midPoint[1] = sin(centerAngle / 2) * vecOA[0] + cos(centerAngle / 2) * vecOA[1] + Oab[1];
			} else {			//乘旋转矩阵,顺时针
				centerAngle = (-1) * centerAngle;
				midPoint[0] = cos(centerAngle / 2) * vecOA[0] + (-1) * sin(centerAngle / 2) * vecOA[1] + Oab[0];
				midPoint[1] = sin(centerAngle / 2) * vecOA[0] + cos(centerAngle / 2) * vecOA[1] + Oab[1];
			}

			A1 = B[1] - C[1];
			B1 = C[0] - B[0];
			C1 = C[1] * B[0] - C[0] * B[1];
			D1 = D * flag1;

			A0 = Oab[1] - midPoint[1];
			B0 = midPoint[0] - Oab[0];
			C0 = Oab[0] * midPoint[1] - Oab[1] * midPoint[0];
			D0 = 0;
			Z = flag2 * Rab;

			//先解方程组
			if (Solvefunctions(A0, B0, C0, D0, A1, B1, C1, D1, Oab, Z, slu,
					slur, slu_cnt, D_ZERO) < 0) {
				return -1;
			}
			//判断解的情况
			for (int i = 0; i < slu_cnt; i++) {
				if (slur[i] > 0) { //当方程解的半径大于0时，判断解位置是否正确
					//判断直线是过圆心Oab垂直于BC的直线
					//double f1=(P[0]-Oab[0])*(B[0]-C[0])+(P[1]-Obc[1])*(B[1]-C[1]);
					f2 = (slu[i][0] - Oab[0]) * (B[0] - C[0]) + (slu[i][1] - Oab[1]) * (B[1] - C[1]);
					if (f1 * f2 > 0) {
						solve_radius = slur[i];
						Ot[0] = slu[i][0];
						Ot[1] = slu[i][1];
						f4 = 1;
					}
				}
			}
			if (f4 < 1) {
				return -1;
			}
			//圆弧起点坐标
			pnt_start[0] = midPoint[0];
			pnt_start[1] = midPoint[1];

			vecOabF[0] = pnt_start[0] - Oab[0];
			vecOabF[1] = pnt_start[1] - Oab[1];
			centerAngle_trans = GetAngle2D(vecOB, vecOabF);

			//圆弧终点坐标
			length_BSlu = Distance2D(Ot, B);
			length_intercept = sqrt(length_BSlu * length_BSlu - solve_radius * solve_radius);
			//length_CB = Distance2D(C, B);

			lamda = length_intercept / D;
			ProportionalityPoint2D(C, B, lamda, pnt_end);

		} else if ((tag1 > 0) && (tag2 == 0)) {
			//情况3
			// 求直线1/3点
			double midBC[2];
			midBC[0] = (2*B[0] + C[0])/3;
			midBC[1] = (2*B[1] + C[1])/3;

			////解方程
			A1 = B[1] - C[1];
			B1 = C[0] - B[0];
			C1 = C[1] * B[0] - C[0] * B[1];
			D1 = D * flag1;

			A0 = B[0] - midBC[0];
			B0 = B[1] - midBC[1];
			C0 = midBC[0] * (midBC[0] - B[0])	+ midBC[1] * (midBC[1] - B[1]);
			D0 = 0;
			Z = flag2 * Rab;

			//先解方程组
			if (Solvefunctions(A0, B0, C0, D0, A1, B1, C1, D1, Oab, Z, slu,
					slur, slu_cnt, D_ZERO) < 0) {
				return -1;
			}
			//判断解的情况
			for (int i = 0; i < slu_cnt; i++) {
				if (slur[i] > 0) { //当方程解的半径大于0时，判断解位置是否正确
					//判断直线是过圆心Oab垂直于BC的直线
					// double f1=(P[0]-Oab[0])*(B[0]-C[0])+(P[1]-Obc[1])*(B[1]-C[1]);
					f2 = (slu[i][0] - Oab[0]) * (B[0] - C[0]) + (slu[i][1] - Oab[1]) * (B[1] - C[1]);
					if (f1 * f2 > 0) {
						solve_radius = slur[i];
						Ot[0] = slu[i][0];
						Ot[1] = slu[i][1];
						f4 = 1;
					}
				}
			}

			if (f4 < 1) {
				return -1;
			}
			//圆弧终点坐标
			pnt_end[0] = midBC[0];
			pnt_end[1] = midBC[1];

			//圆弧起点坐标
			OOab = Distance2D(Ot, Oab);
			lamda = Rab / OOab;
			ProportionalityPoint2D(Ot, Oab, lamda, pnt_start);

			vecOabF[0] = pnt_start[0] - Oab[0];
			vecOabF[1] = pnt_start[1] - Oab[1];
			centerAngle_trans = GetAngle2D(vecOB, vecOabF);

			length_BSlu = Distance2D(Ot, B);
			length_intercept = sqrt(length_BSlu * length_BSlu - solve_radius * solve_radius);

		} else if ((tag1 == 0) && (tag2 == 0)) {

			// 求直线1/3点
			double midBC[2],midPoint[2],vecOA[2];
			midBC[0] = (2*B[0] + C[0])/3;
			midBC[1] = (2*B[1] + C[1])/3;
			vecOA[0] = A[0] - Oab[0];
			vecOA[1] = A[1] - Oab[1];
			//旋转矩阵变化求中点，圆心角已知的centerAngle。绕ObcA旋转centerAngle/2的角度。。
			if (circle_clockwise == 1) {			//乘旋转矩阵,逆时针
				midPoint[0] = cos(centerAngle / 2) * vecOA[0] + (-1) * sin(centerAngle / 2) * vecOA[1] + Oab[0];
				midPoint[1] = sin(centerAngle / 2) * vecOA[0] + cos(centerAngle / 2) * vecOA[1] + Oab[1];
			} else {			//乘旋转矩阵,顺时针
				centerAngle = (-1) * centerAngle;
				midPoint[0] = cos(centerAngle / 2) * vecOA[0] + (-1) * sin(centerAngle / 2) * vecOA[1] + Oab[0];
				midPoint[1] = sin(centerAngle / 2) * vecOA[0] + cos(centerAngle / 2) * vecOA[1] + Oab[1];
			}

			double crossPoint[2], Crition; //求交点，判断限制点

			A0 = Oab[1] - midPoint[1];
			B0 = midPoint[0] - Oab[0];
			C0 = midPoint[1] * Oab[0] - midPoint[0] * Oab[1];

			A1 = B[0] - midBC[0];
			B1 = B[1] - midBC[1];
			C1 = midBC[0] * (midBC[0] - B[0])	+ midBC[1] * (midBC[1] - B[1]);

			Crition = A1 * B0 - A0 * B1;

			if (fabs(Crition) < D_ZERO) {
				return -1;
			}
			//crossPoint[1] = -1*(A1 * C0 - A0 * C1) / (A1 * B0 - A0 * B1);
			crossPoint[1] = -1*(A1 * C0 - A0 * C1) / Crition;

			if (fabs(A0) > D_ZERO) {
				crossPoint[0] = -1 * (B0 * crossPoint[1] + C0) / A0;
			} else if (fabs(A1) > D_ZERO) {
				crossPoint[0] = -1 * (B1 * crossPoint[1] + C1) / A1;
			} else {
				return -1;
			}

			double ll1 = Distance2D(crossPoint, midPoint);
			double ll2 = Distance2D(crossPoint, midBC);
			////情况4，两种状态
			if (ll1 >= ll2) {
				//同情况2
				A1 = B[1] - C[1];
				B1 = C[0] - B[0];
				C1 = C[1] * B[0] - C[0] * B[1];
				D1 = D * flag1;

				A0 = Oab[1] - midPoint[1];
				B0 = midPoint[0] - Oab[0];
				C0 = Oab[0] * midPoint[1] - Oab[1] * midPoint[0];
				D0 = 0;
				Z = flag2 * Rab;

				//先解方程组
				if (Solvefunctions(A0, B0, C0, D0, A1, B1, C1, D1, Oab, Z, slu,
						slur, slu_cnt, D_ZERO) < 0) {
					return -1;
				}

				//判断解的情况
				for (int i = 0; i < slu_cnt; i++) {
					if (slur[i] > 0) { //当方程解的半径大于0时，判断解位置是否正确
						//判断直线是过圆心Oab垂直于BC的直线
						//double f1=(P[0]-Oab[0])*(B[0]-C[0])+(P[1]-Obc[1])*(B[1]-C[1]);
						f2 = (slu[i][0] - Oab[0]) * (B[0] - C[0]) + (slu[i][1] - Oab[1]) * (B[1] - C[1]);
						if (f1 * f2 > 0) {
							solve_radius = slur[i];
							Ot[0] = slu[i][0];
							Ot[1] = slu[i][1];
							f4 = 1;
						}
					}
				}
				if (f4 < 1) {
					return -1;
				}
				//圆弧起点坐标
				pnt_start[0] = midPoint[0];
				pnt_start[1] = midPoint[1];

				vecOabF[0] = pnt_start[0] - Oab[0];
				vecOabF[1] = pnt_start[1] - Oab[1];
				centerAngle_trans = GetAngle2D(vecOB, vecOabF);

				//圆弧终点坐标
				length_BSlu = Distance2D(Ot, B);
				length_intercept = sqrt(length_BSlu * length_BSlu - solve_radius * solve_radius);
				//length_CB = Distance2D(C, B);

				lamda = length_intercept / D;
				ProportionalityPoint2D(C, B, lamda, pnt_end);
			} else {
				//同情况3
				////解方程
				A1 = B[1] - C[1];
				B1 = C[0] - B[0];
				C1 = C[1] * B[0] - C[0] * B[1];
				D1 = D * flag1;

				A0 = B[0] - midBC[0];
				B0 = B[1] - midBC[1];
				C0 = midBC[0] * (midBC[0] - B[0])	+ midBC[1] * (midBC[1] - B[1]);
				D0 = 0;
				Z = flag2 * Rab;

				//先解方程组
				if (Solvefunctions(A0, B0, C0, D0, A1, B1, C1, D1, Oab, Z, slu,
						slur, slu_cnt, D_ZERO) < 0) {
					return -1;
				}
				//判断解的情况
				for (int i = 0; i < slu_cnt; i++) {
					if (slur[i] > 0) { //当方程解的半径大于0时，判断解位置是否正确
						//判断直线是过圆心Oab垂直于BC的直线
						// double f1=(P[0]-Oab[0])*(B[0]-C[0])+(P[1]-Obc[1])*(B[1]-C[1]);
						double f2 = (slu[i][0] - Oab[0]) * (B[0] - C[0]) + (slu[i][1] - Oab[1]) * (B[1] - C[1]);
						if (f1 * f2 > 0) {
							solve_radius = slur[i];
							Ot[0] = slu[i][0];
							Ot[1] = slu[i][1];
							f4 = 1;
						}
					}
				}
				if (f4 < 1) {
					return -1;
				}
				//圆弧终点坐标
				pnt_end[0] = midBC[0];
				pnt_end[1] = midBC[1];

				//圆弧起点坐标
				OOab = Distance2D(Ot, Oab);
				lamda = Rab / OOab;
				ProportionalityPoint2D(Ot, Oab, lamda, pnt_start);

				vecOabF[0] = pnt_start[0] - Oab[0];
				vecOabF[1] = pnt_start[1] - Oab[1];
				centerAngle_trans = GetAngle2D(vecOB, vecOabF);

				length_BSlu = Distance2D(Ot, B);
				length_intercept = sqrt(length_BSlu * length_BSlu - solve_radius * solve_radius);
			}
		}

		if ((length_intercept - D / 2 > LA_ZERO)
				|| (centerAngle_trans - fabs(centerAngle) > LA_ZERO)) {
			return -1;
		}
	} else {
		//不处理，情况1
	}

	return 0;
}


//按给定精度求解直线到圆弧的过渡圆心
int CircleTransition::SolveCircle2Circle(double* A, double* B, double* C,double *Oab, double* Obc,
		double* Ot,double& solve_radius,double* vec_tanB, double error, double AngleAOB,double AngleBOC,
		int circle_clockwiseAB, int circle_clockwiseBC,int circle_clockwiseABC,int& circle_clockwise_trans,const double D_ZERO, double* pnt_start, double* pnt_end) {
	//向量oabB和ObcB,AB长度和圆半径
	double vecOabB[2], vecObcB[2];
	vecOabB[0] = B[0] - Oab[0];
	vecOabB[1] = B[1] - Oab[1];
	double Rab = sqrt(vecOabB[0] * vecOabB[0] + vecOabB[1] * vecOabB[1]);

	vecObcB[0] = B[0] - Obc[0];
	vecObcB[1] = B[1] - Obc[1];
	double Rbc = sqrt(vecObcB[0] * vecObcB[0] + vecObcB[1] * vecObcB[1]);

	double vecOabbc[2];
	vecOabbc[0] = Obc[0] - Oab[0];
	vecOabbc[1] = Obc[1] - Oab[1];
	double Oabbc = sqrt(vecOabbc[0] * vecOabbc[0] + vecOabbc[1] * vecOabbc[1]);

	int flag1 = 0, flag2 = 0, f4 = 0, tag1 = 0, tag2 = 0;//相关标志位,f4 有正解标志,tag1,tag2是转接限制类型
	double limit_Err = 0;						//误差限制值
	double P[2]; //切线延长线的一点
	double d, L1, L12, dmax; //中间计算变量



	// 首先判断圆心方向  判断 flag1 ,flag2
	if (circle_clockwiseABC == 0 || circle_clockwiseABC == 1) { //顺时针和逆时针  针对pi和0的时候要特殊处理  -1，return
	//不相切的时候，用B点来判断位置
		P[0] = B[0];
		P[1] = B[1];
		//旋向相同的时候
		if (circle_clockwiseAB == circle_clockwiseBC) {
			if (circle_clockwiseAB != circle_clockwiseABC) {		//外接
				flag1 = 1;
				flag2 = 1;
				circle_clockwise_trans = (circle_clockwiseAB == 1) ? 0 : 1; //过渡圆弧旋向与任意一段已知圆弧相反
				//判断转接误差的合理
				double a = Oabbc * Oabbc;
				d = a - (Rab - Rbc) * (Rab - Rbc);
				double b = -1 * d * (Rab + Rbc);
				double c = d * d / 4;
				dmax = b * b - 4 * a * c;  //delta计算
				if (dmax < 0) {
					return -1;
				}
				L1 = (-1 * b + sqrt(dmax)) / (2 * a);//两根
				L12 = (-1 * b - sqrt(dmax)) / (2 * a);

				if (L12 > D_ZERO) {              //取较小的正根
					limit_Err = L12;
				} else {
					return -1;
				}
			} else {				//内切
				flag1 = -1;
				flag2 = -1;
				circle_clockwise_trans = circle_clockwiseBC; //过渡圆弧旋向与后一段已知圆弧相同
				dmax = max(Rab, Rbc);
				d = Rab + Rbc - Oabbc; //两圆弓高的和
				L1 = ((Rab + Rbc + Oabbc) * d * (Rab - Rbc + Oabbc)
						* (Rbc + Oabbc - Rab)) / (4 * Oabbc * Oabbc);
				L12 = dmax - sqrt(dmax * dmax - L1);
				double d1 = (d / 2 - L12) * (d / 2 - L12);
				limit_Err = sqrt(L1 + d1) - d / 2;
			}
		} else {
			//混合旋向的情况
			//作圆弧AB上一点M，用于判断圆弧凸向
			/*
			double vecOA[2], nodeM[2];
			vecOA[0] = A[0] - Oab[0];
			vecOA[1] = A[1] - Oab[1];
			if (circle_clockwiseAB == 1) { //乘旋转矩阵,逆时针
				nodeM[0] = cos(center_angle_AOB / 3) * vecOA[0]
						+ (-1) * sin(center_angle_AOB / 3) * vecOA[1] + Oab[0];
				nodeM[1] = sin(center_angle_AOB / 3) * vecOA[0]
						+ cos(center_angle_AOB / 3) * vecOA[1] + Oab[1];
			} else { //乘旋转矩阵,顺时针
				center_angle_AOB = (-1) * center_angle_AOB;
				nodeM[0] = cos(center_angle_AOB / 3) * vecOA[0]
						+ (-1) * sin(center_angle_AOB / 3) * vecOA[1] + Oab[0];
				nodeM[1] = sin(center_angle_AOB / 3) * vecOA[0]
						+ cos(center_angle_AOB / 3) * vecOA[1] + Oab[1];
			}
			////printf("nodeM: %f %f\n", nodeM[0], nodeM[1]);
			//根据凸向与连心线旋转的方向，判断所求过渡圆弧圆心，与已知圆心连心线的长度
			//2017.02.27 针对CNCC-521，针对代码段2返回值-1，进行进一步处理
			//将情况归到逆时针（1）或顺时针（0）两种情况中去，这样避免了出现划分情况错误的故障。（By 谭世勇）
			int rot_dir_AMB = GetRotationDirection2D(A, nodeM, B);
			if (rot_dir_AMB == -1) rot_dir_AMB = circle_clockwiseAB;
			if (rot_dir_AMB == center_clockwiseABC) { //凸向与连心线旋向相同
				transiton_type = 2;
				OOab = Rab + m_radius;
				OObc = Rbc - m_radius;
				circle_clockwise_trans = circle_clockwiseBC;        //过渡圆弧旋向与顶圆弧相反
			} else {
				transiton_type = 3;
				OOab = Rab - m_radius;
				OObc = Rbc + m_radius;
				circle_clockwise_trans = circle_clockwiseAB;        //过渡圆弧旋向与顶圆弧相同
			}
			//2017.02.27,CNCC-521 （By 谭世勇）
			*/
			if (circle_clockwiseAB != circle_clockwiseABC) {  //修正，方向，6.19
				flag1 = -1;
				flag2 = 1;
				circle_clockwise_trans = circle_clockwiseAB;      //过渡圆弧旋向与顶圆弧相反
			} else {
				flag1 = 1;
				flag2 = -1;
				circle_clockwise_trans = circle_clockwiseBC;      //过渡圆弧旋向与顶圆弧相同
			}

			dmax = max(Rab, Rbc);
			d = Rab + Rbc - Oabbc; //两圆弓高的和
			L1 = ((Rab + Rbc + Oabbc) * d * (Rab - Rbc + Oabbc)
					* (Rbc + Oabbc - Rab)) / (4 * Oabbc * Oabbc); //相交弦一半的平方
			L12 = dmax - sqrt(dmax * dmax - L1); //大圆的弓高
			double d1, d2;  //弓高中間量
			if (flag1 < 0) { //圆ab的内部
				d2 = 2 * Rab - d;
				if (Rbc < Rab) {
					d1 = (d2 / 2 + d - L12) * (d2 / 2 + d - L12);
				} else {
					d1 = (d2 / 2 + L12) * (d2 / 2 + L12);
				}
				limit_Err = sqrt(L1 + d1) - d2 / 2;

			} else {
				d2 = 2 * Rbc - d;
				if (Rab < Rbc) {
					d1 = (d2 / 2 + d - L12) * (d2 / 2 + d - L12);
				} else {
					d1 = (d2 / 2 + L12) * (d2 / 2 + L12);
				}
				limit_Err = sqrt(L1 + d1) - d2 / 2;
			}
		}
	} else if (circle_clockwiseABC == 2) {  // angle O1BO3 = pi
		//相切的时候，用B点减去AB切向量判断方向
		P[0] = B[0] - vec_tanB[0];
		P[1] = B[1] - vec_tanB[1];
		if ((circle_clockwiseAB == 0 && circle_clockwiseBC == 0)
				|| (circle_clockwiseAB == 1 && circle_clockwiseBC == 1)) {
			//外接
			flag1 = 1;
			flag2 = 1;
			circle_clockwise_trans = (circle_clockwiseAB == 1) ? 0 : 1; //过渡圆弧旋向与任意一段已知圆弧相反
			limit_Err = 2 * Rab * Rbc / (Rab + Rbc);
		} else {
			return -1; //it is no need to make circle transition since they are tangent to each other.
					   //Or other situation, like circle_clockwiseAB or BC is unknown.
		}
	} else if (circle_clockwiseABC == -1) { // angle O1BO3 = 0
		//相切的时候，用B点减去AB切向量判断方向
		P[0] = B[0] - vec_tanB[0];
		P[1] = B[1] - vec_tanB[1];
		if ((circle_clockwiseAB == 0 && circle_clockwiseBC == 1)
				|| (circle_clockwiseAB == 1 && circle_clockwiseBC == 0)) {
			if (Rab > Rbc) {
				flag1 = -1;
				flag2 = 1;
				circle_clockwise_trans = circle_clockwiseAB;      //过渡圆弧旋向与顶圆弧相同
				limit_Err = 2 * Rbc;
			} else if (Rab < Rbc) {
				flag1 = 1;
				flag2 = -1;
				circle_clockwise_trans = circle_clockwiseBC;      //过渡圆弧旋向与顶圆弧相反
				limit_Err = 2 * Rab;
			}
		} else {
			return -1;
		}
	} else {
		return -1; //circle_clockwiseABC 旋向不对，返回错误。
	}

	//误差过大，修正误差
	if (error - limit_Err >= -0.0000001)  //////临界情况修正，由于计算limitErr误差引起
		error = limit_Err / 2;

	/*解方程组	//消元法，将一个变量由另一变量表示，带入另一方程，得到一个一元二次方程
	(x-Oab(1,1))^2+(y-Oab(1,2))^2=(Rab+Rflag1*r)^2
	(x-Obc(1,1))^2+(y-Obc(1,2))^2=(Rbc+Rflag2*r)^2
	(x-x2)^2+(y-y2)^2=(r+error)^2;  型如ax +by +c=dr
	*/
	double slu[2][2], slur[2]; //方程的解
	int slu_cnt; //方程的解的个数
	double A0, B0, C0, D0, A1, B1, C1, D1, Z; //解方程组所需的各个参数

	A0 = Oab[0] - Obc[0];
	B0 = Oab[1] - Obc[1];
	C0 = 0.5 * (Obc[0] * Obc[0] + Obc[1] * Obc[1] - Oab[0] * Oab[0]	- Oab[1] * Oab[1] + Rab * Rab - Rbc * Rbc);
	D0 = Rbc * flag2 - Rab * flag1;

	A1 = Oab[0] - B[0];
	B1 = Oab[1] - B[1];
	C1 = 0.5 * (B[0] * B[0] + B[1] * B[1] - Oab[0] * Oab[0] - Oab[1] * Oab[1] + Rab * Rab - error * error);
	D1 = error - Rab * flag1;

	Z = error;

	//先解方程组
	if (Solvefunctions(A0, B0, C0, D0, A1, B1, C1, D1, B, Z, slu, slur, slu_cnt,
			D_ZERO) < 0) {
		return -1;
	}
	//判断解的情况
	//判断直线Obc-Oab同侧
	double f1 = (P[0] - Oab[0]) * (Obc[1] - Oab[1])	- (P[1] - Oab[1]) * (Obc[0] - Oab[0]);
	double f2;
	for (int i = 0; i < slu_cnt; i++) {
		if (slur[i] > 0) {
			//当方程解大于0时，判断解位置是否正确
			f2 = (slu[i][0] - Oab[0]) * (Obc[1] - Oab[1]) - (slu[i][1] - Oab[1]) * (Obc[0] - Oab[0]);
			if (f1 * f2 > 0) {
				solve_radius = slur[i];
				Ot[0] = slu[i][0];
				Ot[1] = slu[i][1];
				f4 = 1;
			}
		}

	}
	if (f4 < 1) {
		return -1;
	}

	/*计算切点，即过渡圆弧起点和终点的坐标，过渡圆弧张角*/
	double lamda;
	double OOab = Distance2D(Ot, Oab);
	double OObc = Distance2D(Ot, Obc);

	lamda = Rab / OOab;
	ProportionalityPoint2D(Ot, Oab, lamda, pnt_start);

	lamda = Rbc / OObc;
	ProportionalityPoint2D(Ot, Obc, lamda, pnt_end);

	//若已知圆弧张角过小，不足以让切点落在圆弧上，则不做过渡
	double vecOabE[2], vecObcF[2];
	vecOabE[0] = pnt_start[0] - Oab[0];
	vecOabE[1] = pnt_start[1] - Oab[1];

	//vecOabB[0] = B[0] - Oab[0];
	//vecOabB[1] = B[1] - Oab[1];

	//vecObcB[0] = B[0] - Obc[0];
	//vecObcB[1] = B[1] - Obc[1];

	vecObcF[0] = pnt_end[0] - Obc[0];
	vecObcF[1] = pnt_end[1] - Obc[1];

	double angleEOabB = GetAngle2D(vecOabE, vecOabB);
	double angleBObcF = GetAngle2D(vecObcB, vecObcF);

	//if (angleEOabB > fabs(AngleAOB) || angleBObcF > fabs(AngleBOC)) {
	//	return -1;
	//}

	if (angleEOabB > fabs(AngleAOB / 2)) {  //张瑞  修改2017/8/15 ，前一半用来过度
		tag1 = 0;
	} else {
		tag1 = 1;
	}

	if (angleBObcF > fabs(AngleBOC / 3)) { //张瑞  修改2017/8/15 ，后1/3用来过度
		tag2 = 0;
	} else {
		tag2 = 1;
	}

	//////对于上述情况存在不满足解的情况下，重新求临界的解。
	if (tag1 * tag2 == 0) {

		f4 = 0;		//标志位重置
		//情况2.
		if ((tag1 == 0) && (tag2 > 0)) {

			//求圆弧AB中点
			double midAB_Point[2];
			//旋转矩阵变化求中点，圆心角已知的centerAngle。绕OabB旋转centerAngle/2的角度。。
			if (circle_clockwiseAB == 1) { //乘旋转矩阵,逆时针
				double centerAngle = AngleAOB;
				midAB_Point[0] = cos(centerAngle / 2) * vecOabB[0]	+ (-1) * sin(centerAngle / 2) * vecOabB[1] + Oab[0];
				midAB_Point[1] = sin(centerAngle / 2) * vecOabB[0]	+ cos(centerAngle / 2) * vecOabB[1] + Oab[1];
			} else { //乘旋转矩阵,顺时针
				double centerAngle = (-1) * AngleAOB;
				midAB_Point[0] = cos(centerAngle / 2) * vecOabB[0]	+ (-1) * sin(centerAngle / 2) * vecOabB[1] + Oab[0];
				midAB_Point[1] = sin(centerAngle / 2) * vecOabB[0]	+ cos(centerAngle / 2) * vecOabB[1] + Oab[1];
			}

			A1 = Oab[0] - Obc[0];
			B1 = Oab[1] - Obc[1];
			C1 = 0.5 * (Obc[0] * Obc[0] + Obc[1] * Obc[1] - Oab[0] * Oab[0]	- Oab[1] * Oab[1] + Rab * Rab - Rbc * Rbc);
			D1 = Rbc * flag2 - Rab * flag1;

			A0 = Oab[1] - midAB_Point[1];
			B0 = midAB_Point[0] - Oab[0];
			C0 = midAB_Point[1] * Oab[0] - midAB_Point[0] * Oab[1];
			D0 = 0;

			Z = flag2 * Rbc;

			//先解方程组
			if (Solvefunctions(A0, B0, C0, D0, A1, B1, C1, D1, Obc, Z, slu,
					slur, slu_cnt, D_ZERO) < 0) {
				return -1;
			}
			//判断解的情况
			for (int i = 0; i < slu_cnt; i++) {
				if (slur[i] > 0) { //当方程解大于0时，判断解位置是否正确
					f2 = (slu[i][0] - Oab[0]) * (Obc[1] - Oab[1]) - (slu[i][1] - Oab[1]) * (Obc[0] - Oab[0]);
					if (f1 * f2 > 0) {
						solve_radius = slur[i];
						Ot[0] = slu[i][0];
						Ot[1] = slu[i][1];
						f4 = 1;
					}
				}
			}
			if (f4 < 1) {
				return -1;
			}
			//圆弧起点坐标
			pnt_start[0] = midAB_Point[0];
			pnt_start[1] = midAB_Point[1];

			//圆弧终点坐标
			OObc = Distance2D(Ot, Obc);
			lamda = Rbc / OObc;
			ProportionalityPoint2D(Ot, Obc, lamda, pnt_end);

			vecOabE[0] = pnt_start[0] - Oab[0];
			vecOabE[1] = pnt_start[1] - Oab[1];

			vecObcF[0] = pnt_end[0] - Obc[0];
			vecObcF[1] = pnt_end[1] - Obc[1];

			angleEOabB = GetAngle2D(vecOabE, vecOabB);
			angleBObcF = GetAngle2D(vecObcB, vecObcF);

		} else if ((tag1 > 0) && (tag2 == 0)) {
			//情况3
			//求圆弧中点
			double midBC_Point[2];
			//旋转矩阵变化求中点，圆心角已知的centerAngle。绕ObcB旋转centerAngle/2的角度。。
			if (circle_clockwiseBC == 1) { //乘旋转矩阵,逆时针
				double centerAngle = AngleBOC;
				midBC_Point[0] = cos(centerAngle / 3) * vecObcB[0]	+ (-1) * sin(centerAngle / 3) * vecObcB[1] + Obc[0];
				midBC_Point[1] = sin(centerAngle / 3) * vecObcB[0]	+ cos(centerAngle / 3) * vecObcB[1] + Obc[1];
			} else { //乘旋转矩阵,顺时针
				double centerAngle = (-1) * AngleBOC;
				midBC_Point[0] = cos(centerAngle / 3) * vecObcB[0]	+ (-1) * sin(centerAngle / 3) * vecObcB[1] + Obc[0];
				midBC_Point[1] = sin(centerAngle / 3) * vecObcB[0]	+ cos(centerAngle / 3) * vecObcB[1] + Obc[1];
			}

			////解方程
			A1 = Oab[0] - Obc[0];
			B1 = Oab[1] - Obc[1];
			C1 = 0.5 * (Obc[0] * Obc[0] + Obc[1] * Obc[1] - Oab[0] * Oab[0]	- Oab[1] * Oab[1] + Rab * Rab - Rbc * Rbc);
			D1 = Rbc * flag2 - Rab * flag1;

			A0 = Obc[1] - midBC_Point[1];
			B0 = midBC_Point[0] - Obc[0];
			C0 = Obc[0] * midBC_Point[1] - Obc[1] * midBC_Point[0];
			D0 = 0;
			Z = flag2 * Rbc;

			//先解方程组
			if (Solvefunctions(A0, B0, C0, D0, A1, B1, C1, D1, Obc, Z, slu,
					slur, slu_cnt, D_ZERO) < 0) {
				return -1;
			}
			//判断解的情况
			for (int i = 0; i < slu_cnt; i++) {
				if (slur[i] > 0) { //当方程解大于0时，判断解位置是否正确
					f2 = (slu[i][0] - Oab[0]) * (Obc[1] - Oab[1]) - (slu[i][1] - Oab[1]) * (Obc[0] - Oab[0]);
					if (f1 * f2 > 0) {
						solve_radius = slur[i];
						Ot[0] = slu[i][0];
						Ot[1] = slu[i][1];
						f4 = 1;
					}
				}
			}

			if (f4 < 1) {
				return -1;
			}
			//圆弧终点坐标
			pnt_end[0] = midBC_Point[0];
			pnt_end[1] = midBC_Point[1];

			//圆弧起点坐标
			OOab = Distance2D(Ot, Oab);
			lamda = Rab / OOab;
			ProportionalityPoint2D(Ot, Oab, lamda, pnt_start);

			vecOabE[0] = pnt_start[0] - Oab[0];
			vecOabE[1] = pnt_start[1] - Oab[1];

			vecObcF[0] = pnt_end[0] - Obc[0];
			vecObcF[1] = pnt_end[1] - Obc[1];

			angleEOabB = GetAngle2D(vecOabE, vecOabB);
			angleBObcF = GetAngle2D(vecObcB, vecObcF);

		} else if ((tag1 == 0) && (tag2 == 0)) {

			//求圆弧中点
			double midBC_Point[2];
			//旋转矩阵变化求中点，圆心角已知的centerAngle。绕ObcB旋转centerAngle/2的角度。。
			if (circle_clockwiseBC == 1) { //乘旋转矩阵,逆时针
				double centerAngle = AngleBOC;
				midBC_Point[0] = cos(centerAngle / 3) * vecObcB[0]	+ (-1) * sin(centerAngle / 3) * vecObcB[1] + Obc[0];
				midBC_Point[1] = sin(centerAngle / 3) * vecObcB[0]	+ cos(centerAngle / 3) * vecObcB[1] + Obc[1];
			} else { //乘旋转矩阵,顺时针
				double centerAngle = (-1) * AngleBOC;
				midBC_Point[0] = cos(centerAngle / 3) * vecObcB[0]	+ (-1) * sin(centerAngle / 3) * vecObcB[1] + Obc[0];
				midBC_Point[1] = sin(centerAngle / 3) * vecObcB[0]	+ cos(centerAngle / 3) * vecObcB[1] + Obc[1];
			}
			//求圆弧AB中点
			double midAB_Point[2];
			//旋转矩阵变化求中点，圆心角已知的centerAngle。绕OabB旋转centerAngle/2的角度。。
			if (circle_clockwiseAB == 1) { //乘旋转矩阵,逆时针
				double centerAngle = AngleAOB;
				midAB_Point[0] = cos(centerAngle / 2) * vecOabB[0]	+ (-1) * sin(centerAngle / 2) * vecOabB[1] + Oab[0];
				midAB_Point[1] = sin(centerAngle / 2) * vecOabB[0]	+ cos(centerAngle / 2) * vecOabB[1] + Oab[1];
			} else { //乘旋转矩阵,顺时针
				double centerAngle = (-1) * AngleAOB;
				midAB_Point[0] = cos(centerAngle / 2) * vecOabB[0]	+ (-1) * sin(centerAngle / 2) * vecOabB[1] + Oab[0];
				midAB_Point[1] = sin(centerAngle / 2) * vecOabB[0]	+ cos(centerAngle / 2) * vecOabB[1] + Oab[1];
			}
			double crossPoint[2],Crition; //求交点，判断限制点

			A0 = Obc[1] - midBC_Point[1];
			B0 = midBC_Point[0] - Obc[0];
			C0 = midBC_Point[1] * Obc[0] - midBC_Point[0] * Obc[1];

			A1 = Oab[1] - midAB_Point[1];
			B1 = midAB_Point[0] - Oab[0];
			C1 = Oab[0] * midAB_Point[1] - Oab[1] * midAB_Point[0];

			Crition = A1 * B0 - A0 * B1;
			if (fabs(Crition) < D_ZERO) {
				return -1;
			}
			//crossPoint[1] = -1*(A1 * C0 - A0 * C1) / (A1 * B0 - A0 * B1);
			crossPoint[1] = -1 * (A1 * C0 - A0 * C1) / Crition;

			if (fabs(A0) > D_ZERO) {
				crossPoint[0] = -1 * (B0 * crossPoint[1] + C0) / A0;
			} else if (fabs(A1) > D_ZERO) {
				crossPoint[0] = -1 * (B1 * crossPoint[1] + C1) / A1;
			} else {
				return -1;
			}

			double ll1 = Distance2D(crossPoint, midAB_Point);
			double ll2 = Distance2D(crossPoint, midBC_Point);
			////情况4，两种状态
			if (ll1 >= ll2) {
				//同情况2
				A1 = Oab[0] - Obc[0];
				B1 = Oab[1] - Obc[1];
				C1 = 0.5 * (Obc[0] * Obc[0] + Obc[1] * Obc[1] - Oab[0] * Oab[0]	- Oab[1] * Oab[1] + Rab * Rab - Rbc * Rbc);
				D1 = Rbc * flag2 - Rab * flag1;

				A0 = Oab[1] - midAB_Point[1];
				B0 = midAB_Point[0] - Oab[0];
				C0 = midAB_Point[1] * Oab[0] - midAB_Point[0] * Oab[1];
				D0 = 0;

				Z = flag2 * Rbc;

				//先解方程组
				if (Solvefunctions(A0, B0, C0, D0, A1, B1, C1, D1, Obc, Z, slu,
						slur, slu_cnt, D_ZERO) < 0) {
					return -1;
				}
				//判断解的情况
				for (int i = 0; i < slu_cnt; i++) {
					if (slur[i] > 0) { //当方程解大于0时，判断解位置是否正确
						f2 = (slu[i][0] - Oab[0]) * (Obc[1] - Oab[1]) - (slu[i][1] - Oab[1]) * (Obc[0] - Oab[0]);
						if (f1 * f2 > 0) {
							solve_radius = slur[i];
							Ot[0] = slu[i][0];
							Ot[1] = slu[i][1];
							f4 = 1;
						}
					}
				}
				if (f4 < 1) {
					return -1;
				}
				//圆弧起点坐标
				pnt_start[0] = midAB_Point[0];
				pnt_start[1] = midAB_Point[1];

				//圆弧终点坐标
				OObc = Distance2D(Ot, Obc);
				lamda = Rbc / OObc;
				ProportionalityPoint2D(Ot, Obc, lamda, pnt_end);

				vecOabE[0] = pnt_start[0] - Oab[0];
				vecOabE[1] = pnt_start[1] - Oab[1];

				vecObcF[0] = pnt_end[0] - Obc[0];
				vecObcF[1] = pnt_end[1] - Obc[1];

				angleEOabB = GetAngle2D(vecOabE, vecOabB);
				angleBObcF = GetAngle2D(vecObcB, vecObcF);

			}else{
				//同情况3
				////解方程
				A1 = Oab[0] - Obc[0];
				B1 = Oab[1] - Obc[1];
				C1 = 0.5 * (Obc[0] * Obc[0] + Obc[1] * Obc[1] - Oab[0] * Oab[0]	- Oab[1] * Oab[1] + Rab * Rab - Rbc * Rbc);
				D1 = Rbc * flag2 - Rab * flag1;

				A0 = Obc[1] - midBC_Point[1];
				B0 = midBC_Point[0] - Obc[0];
				C0 = Obc[0] * midBC_Point[1] - Obc[1] * midBC_Point[0];
				D0 = 0;
				Z = flag2 * Rbc;

				//先解方程组
				if (Solvefunctions(A0, B0, C0, D0, A1, B1, C1, D1, Obc, Z, slu,
						slur, slu_cnt, D_ZERO) < 0) {
					return -1;
				}
				//判断解的情况
				for (int i = 0; i < slu_cnt; i++) {
					if (slur[i] > 0) { //当方程解大于0时，判断解位置是否正确
						f2 = (slu[i][0] - Oab[0]) * (Obc[1] - Oab[1]) - (slu[i][1] - Oab[1]) * (Obc[0] - Oab[0]);
						if (f1 * f2 > 0) {
							solve_radius = slur[i];
							Ot[0] = slu[i][0];
							Ot[1] = slu[i][1];
							f4 = 1;
						}
					}
				}

				if (f4 < 1) {
					return -1;
				}
				//圆弧终点坐标
				pnt_end[0] = midBC_Point[0];
			    pnt_end[1] = midBC_Point[1];

				//圆弧起点坐标
				OOab = Distance2D(Ot, Oab);
				lamda = Rab / OOab;
				ProportionalityPoint2D(Ot, Oab, lamda, pnt_start);

				vecOabE[0] = pnt_start[0] - Oab[0];
				vecOabE[1] = pnt_start[1] - Oab[1];

				vecObcF[0] = pnt_end[0] - Obc[0];
				vecObcF[1] = pnt_end[1] - Obc[1];

				angleEOabB = GetAngle2D(vecOabE, vecOabB);
				angleBObcF = GetAngle2D(vecObcB, vecObcF);
			}
		}

		if ((angleEOabB - fabs(AngleAOB) > LA_ZERO)
				|| (angleBObcF - fabs(AngleBOC / 2) > LA_ZERO)) {
			return -1;
		}

	} else {
		//不处理，情况1
	}

	return 0;
}

//求解三元二次方程组，两条直线方程，一个圆的方程。
int CircleTransition::Solvefunctions(double A0, double B0, double C0,double D0,
		double A1,double B1, double C1, double D1, double* CP, double Z,
		double (*slu)[2],double* slur,int& slu_cnt,const double D_ZERO) {

	/*解方程组	//消元法，将一个变量由另一变量表示，带入另一方程，得到一个一元二次方程
	(y2-y1)x+（x1-x2)y+(x2y1-x1y2)=r*D*flag1;
	(x-Obc(1,1))^2+(y-Obc(1,2))^2=(Rbc+flag2*r)^2
	(x-x2)^2+(y-y2)^2=(r+error)^2;  型如ax +by +c=dr
	*/
	double x, y, r; //方程的解
	slu_cnt = 0; //解的个数初始化0
	double M0, N0, M1, N1, L, K, I, DELTA, TEMP, A3, B3; //解方程组所需的各个参数
    //先解方程组  a0*x+b0*y+c0=d0*r; a1*x+b1*y+c1=d1*r,然后(x-x2)^2+(y-y2)^2=(r+Z)^2;
	double Criterion = A0 * B1 - A1 * B0;

	if (fabs(Criterion) > D_ZERO) {
		//解上述方程  y=m1*r+n1;x=m0*r+n0;
		M1 = (A0 * D1 - A1 * D0) / Criterion; //(a0*b1-a1*b0)判断是否等于0
		N1 = -1 * (A0 * C1 - A1 * C0) / Criterion;

		M0 = (B1 * D0 - B0 * D1) / Criterion;
		N0 = -1 * (B1 * C0 - B0 * C1) / Criterion;

		//代入圆的方程2 求得r的值 l*r^2+k*r+i=0
		L = M0 * M0 + M1 * M1 - 1;
		K = 2 * (M0 * (N0 - CP[0]) + M1 * (N1 - CP[1]) - Z);
		I = (N0 - CP[0]) * (N0 - CP[0]) + (N1 - CP[1]) * (N1 - CP[1]) - Z * Z;

		DELTA = K * K - 4 * L * I;

		if (fabs(L) < LA_ZERO) {  //修正，更改等于0为小于D_ZERO  ,暂定为 LA_ZERO ,为HA_ZERO时候误差在e10-16左右，由于上面的除法造成。//只采用低精度过度，不需要更改
			//只有一个解
			if (fabs(K) < LA_ZERO) {
				return -1;
			}
			r = -1 * (I / K);
			x = M0 * r + N0;
			y = M1 * r + N1;

			slur[slu_cnt] = r;
			slu[slu_cnt][0] = x;
			slu[slu_cnt][1] = y;
			slu_cnt++;

		} else {
			if (DELTA < (-1) * D_ZERO) {        //delta小于0
				return -1;
			} else if (fabs(DELTA) < D_ZERO) {  //delta等于0
				r = -1 * K / (2 * L);
				x = M0 * r + N0;
				y = M1 * r + N1;

				slur[slu_cnt] = r;
				slu[slu_cnt][0] = x;
				slu[slu_cnt][1] = y;
				slu_cnt++;

			} else {                            //delta大于0
				r = (-1 * K + sqrt(DELTA)) / (2 * L);
				x = M0 * r + N0;
				y = M1 * r + N1;
				slur[slu_cnt] = r;
				slu[slu_cnt][0] = x;
				slu[slu_cnt][1] = y;
				slu_cnt++;

				r = (-1 * K - sqrt(DELTA)) / (2 * L);
				x = M0 * r + N0;
				y = M1 * r + N1;
				slur[slu_cnt] = r;
				slu[slu_cnt][0] = x;
				slu[slu_cnt][1] = y;
				slu_cnt++;

			}
		}
	} else if ((fabs(A0) < D_ZERO) && (fabs(A1) < D_ZERO) && (fabs(B0) > D_ZERO)
			&& (fabs(B1) > D_ZERO)) {
		//只有一个r的解
		double Criterion2 = B0 * D1 - B1 * D0;
		if (fabs(Criterion2) < D_ZERO) {
			return -1;
		}
		r = (B0 * C1 - B1 * C0) / Criterion2;
		y = (D0 * r - C0) / B0;
		TEMP = (Z + r) * (Z + r) - (y - CP[1]) * (y - CP[1]);
		if (TEMP > D_ZERO) {
			x = CP[0] + sqrt(TEMP);

			slur[slu_cnt] = r;
			slu[slu_cnt][0] = x;
			slu[slu_cnt][1] = y;
			slu_cnt++;

			x = CP[0] - sqrt(TEMP);

			slur[slu_cnt] = r;
			slu[slu_cnt][0] = x;
			slu[slu_cnt][1] = y;
			slu_cnt++;

		} else if (fabs(TEMP) < D_ZERO) { //等于0
			x = CP[0];

			slur[slu_cnt] = r;
			slu[slu_cnt][0] = x;
			slu[slu_cnt][1] = y;
			slu_cnt++;

		} else {
			return -1;
		}

	} else if ((fabs(B0) < D_ZERO) && (fabs(B1) < D_ZERO) && (fabs(A0) > D_ZERO)
			&& (fabs(A1) > D_ZERO)) {
		double Criterion3 = A0 * D1 - A1 * D0;
		if (fabs(Criterion3) < D_ZERO) {
			return -1;
		}
		r = (A0 * C1 - A1 * C0) / Criterion3;
		x = (D0 * r - C0) / A0;
		TEMP = (Z + r) * (Z + r) - (x - CP[0]) * (x - CP[0]);
		if (TEMP > D_ZERO) {
			y = CP[1] + sqrt(TEMP);

			slur[slu_cnt] = r;
			slu[slu_cnt][0] = x;
			slu[slu_cnt][1] = y;
			slu_cnt++;

			y = CP[1] - sqrt(TEMP);

			slur[slu_cnt] = r;
			slu[slu_cnt][0] = x;
			slu[slu_cnt][1] = y;
			slu_cnt++;

		} else if (fabs(TEMP) < D_ZERO) { //等于0
			y = CP[1];
			slur[slu_cnt] = r;
			slu[slu_cnt][0] = x;
			slu[slu_cnt][1] = y;
			slu_cnt++;
		} else {
			return -1;
		}

	} else {
		double Criterion4 = A0 * D1 - A1 * D0;

		if (fabs(Criterion4) < D_ZERO) {
			return -1;
		}
		r = (A0 * C1 - A1 * C0) / Criterion4;
		A3 = -1 * B0 / A0;
		B3 = (D0 * r - C0) / A0;

		//代入圆的方程 求得r的值 l*r^2+k*r+i=0
		L = A3 * A3 + 1;
		K = 2 * (A3 * (B3 - CP[0]) - CP[1]);
		I = (B3 - CP[0]) * (B3 - CP[0]) + CP[1] * CP[1] - (r + Z) * (r + Z);

		DELTA = K * K - 4 * L * I;

		if (fabs(L) < D_ZERO) {     //L等于0
			//只有一个解
			if (fabs(K) < D_ZERO) {  //K等于0
				return -1;
			}
			y = -1 * (I / K);
			x = A3 * y + B3;
			slur[slu_cnt] = r;
			slu[slu_cnt][0] = x;
			slu[slu_cnt][1] = y;
			slu_cnt++;

		} else {
			if (DELTA < (-1) * D_ZERO) {        //delta小于0
				return -1;
			} else if (fabs(DELTA) < D_ZERO) {  //delta等于0
				y = -1 * K / (2 * L);
				x = A3 * y + B3;
				slur[slu_cnt] = r;
				slu[slu_cnt][0] = x;
				slu[slu_cnt][1] = y;
				slu_cnt++;

			} else {                            //delta大于0
				y = (-1 * K + sqrt(DELTA)) / (2 * L);
				x = A3 * y + B3;
				slur[slu_cnt] = r;
				slu[slu_cnt][0] = x;
				slu[slu_cnt][1] = y;
				slu_cnt++;

				y = (-1 * K - sqrt(DELTA)) / (2 * L);
				x = A3 * y + B3;
				slur[slu_cnt] = r;
				slu[slu_cnt][0] = x;
				slu[slu_cnt][1] = y;
				slu_cnt++;
			}
		}
	}

	return 0;
}



//int CircleTransition::SendCompileData(CompileData* data) {
//	int res = ERROR_NONE;
//	res = m_protection_zone_limit->DoProtectionZoneLimit(data, true);
//	if (res != ERROR_NONE) {
//		return res;
//	}
//
//	res = m_protection_zone_limit->CheckSoftLimit(data);
//	if (res != ERROR_NONE) {
//		return res;
//	}
//
//	res = OutputData(data, m_owner_ptr);
//	return res;
//}

double CircleTransition::Distance(double* pointX, double* pointY) {
//	g_trace_info->PrintTrace(TRACE_INFO, CIRCLE_TRANSITION,
//			"-->Rounding::Distance");
	double res, x, y, z;
	x = pointY[0] - pointX[0];
	y = pointY[1] - pointX[1];
	z = pointY[2] - pointX[2];
	res = sqrt(x * x + y * y + z * z);

//	g_trace_info->PrintTrace(TRACE_INFO, CIRCLE_TRANSITION,
//			"<--Rounding::Distance");
	return res;
}

double CircleTransition::Distance2D(double* pointX, double* pointY) {
//	g_trace_info->PrintTrace(TRACE_INFO, CIRCLE_TRANSITION,
//			"-->Rounding::Distance");
	double res, x, y;
	x = pointY[0] - pointX[0];
	y = pointY[1] - pointX[1];
	res = sqrt(x * x + y * y);

//	g_trace_info->PrintTrace(TRACE_INFO, CIRCLE_TRANSITION,
//			"<--Rounding::Distance");
	return res;
}

void CircleTransition::ProportionalityPoint(double* pstart, double* pend,
		double proportion, double* pres) {
//	g_trace_info->PrintTrace(TRACE_INFO, CIRCLE_TRANSITION,
//			"-->Rounding::ProportionalityPoint");

	pres[0] = (1 - proportion) * pend[0] + proportion * pstart[0];
	pres[1] = (1 - proportion) * pend[1] + proportion * pstart[1];
	pres[2] = (1 - proportion) * pend[2] + proportion * pstart[2];

//	g_trace_info->PrintTrace(TRACE_INFO, CIRCLE_TRANSITION,
//			"<--Rounding::ProportionalityPoint");
}

void CircleTransition::ProportionalityPoint2D(double* pstart, double* pend,
		double proportion, double* pres) {
//	g_trace_info->PrintTrace(TRACE_INFO, CIRCLE_TRANSITION,
//			"-->Rounding::ProportionalityPoint2D");

	pres[0] = (1 - proportion) * pend[0] + proportion * pstart[0];
	pres[1] = (1 - proportion) * pend[1] + proportion * pstart[1];

//	g_trace_info->PrintTrace(TRACE_INFO, CIRCLE_TRANSITION,
//			"<--Rounding::ProportionalityPoint2D");
}

double CircleTransition::GetAngle(double* vec1, double* vec2) {
	double norm1, norm2, cosa, theta;
	double vec_zero[3] = { 0, 0, 0 };
	norm1 = Distance(vec1, vec_zero);
	norm2 = Distance(vec2, vec_zero);

	cosa = DotProd(vec1, vec2) / (norm1 * norm2);
	if (fabs(cosa - 1) < 1e-6) {
		theta = HA_ZERO;
		//printf("Zero Angle!!!\n");
	} else {
		theta = my_acos(cosa);
	}

	return theta;
}

double CircleTransition::GetAngle2D(double* vec1, double* vec2) {
	double norm1, norm2, cosa, theta;
	norm1 = sqrt(vec1[0] * vec1[0] + vec1[1] * vec1[1]);
	norm2 = sqrt(vec2[0] * vec2[0] + vec2[1] * vec2[1]);

	cosa = (vec1[0] * vec2[0] + vec1[1] * vec2[1]) / (norm1 * norm2);
	if (fabs(cosa - 1) < 1e-10) {
		theta = 0;
		//printf("Zero Angle!!\n");
	} else {
	theta = my_acos(cosa);
	}

	return theta;
}

inline void CircleTransition::Rotate2D(double* tgt, double* res, double theta) {
	res[0] = cos(theta) * tgt[0] + (-1) * sin(theta) * tgt[1];
	res[1] = sin(theta) * tgt[0] + cos(theta) * tgt[1];
}

inline double CircleTransition::DotProd(double* vec1, double* vec2) {
	return (vec1[0] * vec2[0] + vec1[1] * vec2[1] + vec1[2] * vec2[2]);
}

inline void CircleTransition::CrossProd(double* vec1, double* vec2,
		double* res) {
	res[0] = vec1[1] * vec2[2] - vec2[1] * vec1[2];
	res[1] = vec1[2] * vec2[0] - vec2[2] * vec1[0];
	res[2] = vec1[0] * vec2[1] - vec2[0] * vec1[1];
}

//给出起点相同的矢量的旋转方向，为向后续发送指令提供依据(矢量夹角为0～pi).
int CircleTransition::GetRotationDirection(double* point_start,
		double* point_end, double* center) {
	double vec_start[3], vec_end[3];
	double vec_zero[3] = { 0, 0, 0 };
	double norm_start, norm_end;
	double cross_prod[3];

	//归一化初位置和末位置矢量
	vec_start[0] = point_start[0] - center[0];
	vec_start[1] = point_start[1] - center[1];
	vec_start[2] = point_start[2] - center[2];
	norm_start = Distance(vec_start, vec_zero);
	vec_start[0] /= norm_start;
	vec_start[1] /= norm_start;
	vec_start[2] /= norm_start;

	vec_end[0] = point_end[0] - center[0];
	vec_end[1] = point_end[1] - center[1];
	vec_end[2] = point_end[2] - center[2];
	norm_end = Distance(vec_end, vec_zero);
	vec_end[0] /= norm_end;
	vec_end[1] /= norm_end;
	vec_end[2] /= norm_end;

	CrossProd(vec_start, vec_end, cross_prod);

	double cross_plus[3] = { cross_prod[1], cross_prod[2], cross_prod[0] };

	if (fabs(DotProd(cross_prod, cross_plus)) > 1e-10) {
		//printf("3D circle arc!!!\n");
		//2017.6 重构更改，参考非总线 张瑞
		return -2;
		//2017.6 重构更改，参考非总线 张瑞
	}

	double sum = cross_prod[0] + cross_prod[1] + cross_prod[2];
	//printf("sum = %f\n", sum);
	if (sum > 1e-10) { //counter clockwise
		return 1;
	} else if (sum < -1e-10) { //clockwise
		return 0;
	} else { //center angle is 0 or pi
		double dot_prod = DotProd(vec_start, vec_end);
		if (dot_prod > 1e-10) {
			//printf("The center angle is 0!!!\n");
			return -1;
		} else if (dot_prod < -1e-10) {
			//printf("The center angle is pi!!!\n");
			return 2;
		} else {
			//printf("0 vec error!!!\n");
			//2017.6 重构更改，参考非总线 张瑞
			return 3;
			//2017.6 重构更改，参考非总线 张瑞
		}
	}
}

//给出圆弧的旋转方向，为向后续发送指令提供依据.
int CircleTransition::GetRotationDirection2D(double* point_start,
		double* point_end, double* center) {
	double vec_start[2], vec_end[2];
	double vec_zero[2] = { 0, 0 };
	double norm;
	//归一化，除去向量长度对最后结果的影响
	vec_start[0] = point_start[0] - center[0];
	vec_start[1] = point_start[1] - center[1];
	norm = Distance2D(vec_start, vec_zero);
	if (fabs(norm) < 1e-10)
		return -1;

	vec_start[0] /= norm;
	vec_start[1] /= norm;

	vec_end[0] = point_end[0] - center[0];
	vec_end[1] = point_end[1] - center[1];
	norm = Distance2D(vec_end, vec_zero);
	if (fabs(norm) < 1e-10)
		return -1;

	vec_end[0] /= norm;
	vec_end[1] /= norm;

	double cross_pord = vec_start[0] * vec_end[1] - vec_start[1] * vec_end[0];

	if (cross_pord > 1e-10) { //叉积为正，则返回逆时针
		return 1;
	} else if (cross_pord < -1e-10) { //叉积为负，返回顺时针
		return 0;
	} else {
//        printf("the 2 vec angle is 0 or pi!!!\n");
		return -1;
	}
}

//判断两段直线加工轨迹是否在同一个平行与坐标平面的平面上,如果该平面不平行与坐标平面，还需设置过渡圆弧法向量
int CircleTransition::IsLineCoplaner(double* pointA, double* pointB,
		double* pointC) {
	double vec_start[3], vec_end[3];
	double vec_zero[3] = { 0, 0, 0 };
	double norm_start, norm_end, norm_cprd;
	double cross_prod[3];
	int zero_cnt = 0;
	int segment_plane;

	//归一化初位置和末位置矢量
	vec_start[0] = pointA[0] - pointB[0];
	vec_start[1] = pointA[1] - pointB[1];
	vec_start[2] = pointA[2] - pointB[2];
	norm_start = Distance(vec_start, vec_zero);
	if (!(norm_start < 1e-10)) {
		vec_start[0] /= norm_start;
		vec_start[1] /= norm_start;
		vec_start[2] /= norm_start;
	}

	vec_end[0] = pointC[0] - pointB[0];
	vec_end[1] = pointC[1] - pointB[1];
	vec_end[2] = pointC[2] - pointB[2];
	norm_end = Distance(vec_end, vec_zero);
	if (!(norm_end < 1e-10)) {
		vec_end[0] /= norm_end;
		vec_end[1] /= norm_end;
		vec_end[2] /= norm_end;
	}

	//计算法向量
	CrossProd(vec_start, vec_end, cross_prod);
	norm_cprd = Distance(cross_prod, vec_zero);
	//2017.5.10 Tan Shiyong 001: CNCC-631 To avoid zero divisor
	if (!(norm_cprd < 1e-10)) {
		cross_prod[0] /= norm_cprd;
		cross_prod[1] /= norm_cprd;
		cross_prod[2] /= norm_cprd;
	}
	//2017.5.10 Tan Shiyong 001: END

	for (int i = 0; i < 3; i++) {
		if (fabs(cross_prod[i]) > 1e-10)
			zero_cnt++;
	}

	//at least 2 zero in cross_prod
	if (zero_cnt >= 2) {
		//printf("3D plane!\n");
		segment_plane = 3;

		return segment_plane;
	}

	if (fabs(cross_prod[2]) > 1e-10) { //XY
		segment_plane = 0;
	} else if (fabs(cross_prod[1]) > 1e-10) { //ZX
		segment_plane = 1;
	} else if (fabs(cross_prod[0]) > 1e-10) { //YZ
		segment_plane = 2;
	} else {
		//printf("the 2 line are at superposition!!!\n");
		return -1;
	}

	return segment_plane;
}

//判断两段直线和圆弧加工轨迹是否在同一个平行与坐标平面的平面上
int CircleTransition::IsLineArcCoplaner(CompileData* pointB, CompileData* pointC) {
	//int plane_segment;
	double vec_line[3], vec_norm[3], A[3], B[3], C[3];

	//初始化变量
	Vector pA = pointB->path->get_start_point();
	A[0] = pA.x();
	A[1] = pA.y();
	A[2] = pA.z();

	Vector pB = pointB->path->get_end_point();
	B[0] = pB.x();
	B[1] = pB.y();
	B[2] = pB.z();

	Vector pC = pointC->path->get_end_point();
	C[0] = pC.x();
	C[1] = pC.y();
	C[2] = pC.z();

	//B[0] = pointB->axis_mov_data.dest_pos[0];
	//B[1] = pointB->axis_mov_data.dest_pos[1];
	//B[2] = pointB->axis_mov_data.dest_pos[2];

	//C[0] = pointC->axis_mov_data.dest_pos[0];
	//C[1] = pointC->axis_mov_data.dest_pos[1];
	//C[2] = pointC->axis_mov_data.dest_pos[2];

	if (pointB->interpolation_type == G01) {
		//2017.6 重构，参考非总线 张瑞
		// 2017.3.30 Tan Shiyong 007: For CNCB-400, 3D arc is not supported for circle transition
		ArcPath* arc_BC = dynamic_cast <ArcPath*> (pointC->path);  //dynamic_cast is a safe way to transform class
		if (arc_BC == NULL) return -1; // check if transform fails
		Vector arc_normal = arc_BC->get_normal();
		Vector start2end = arc_BC->get_end_point() - arc_BC->get_start_point();
		start2end /= start2end.norm();
		double dot = arc_normal * start2end;
		if (fabs(dot) > 1e-8) return -1;  //  helix is not supported.
		if (pointC->interpolation_type == G02_4) return -1; // 3D arc is not supported
		//2017.6 重构，参考非总线 张瑞
		//直线矢量
		vec_line[0] = A[0] - B[0];
		vec_line[1] = A[1] - B[1];
		vec_line[2] = A[2] - B[2];
		//圆弧法向量
		vec_norm[0] = arc_normal[0];
		vec_norm[1] = arc_normal[1];
		vec_norm[2] = arc_normal[2];

		//vec_norm[0] = pointC->extra_mov_data.extra_data[EX_I1];
		//vec_norm[1] = pointC->extra_mov_data.extra_data[EX_J1];
		//vec_norm[2] = pointC->extra_mov_data.extra_data[EX_K1];

		//printf("vec_line: %f, %f, %f\n", vec_line[0], vec_line[1], vec_line[2]);
		//printf("vec_norm: %f, %f, %f\n", vec_norm[0], vec_norm[1], vec_norm[2]);

		if (fabs(DotProd(vec_line, vec_norm)) < 1e-10) {
			//printf("Line and Arc is Coplaner!!!\n");
			//printf("surface_flag: %d\n", pointC->coord_info.surface_flag);
			return pointC->coord_info.surface_flag;
		} else {
			//printf("Line and Arc is not Coplaner!!!\n");
			return -1;
		}
	} else if (pointB->interpolation_type == G02 ||
    		pointB->interpolation_type == G03){
		//2017.6 重构，参考非总线 张瑞
    	// 2017.3.30 Tan Shiyong 007: For CNCB-400, 3D arc is not supported for circle transition
    	ArcPath* arc_AB = dynamic_cast <ArcPath*> (pointB->path);  //dynamic_cast is a safe way to transform class
    	if (arc_AB == NULL) return -1; // check if transform fails
    	Vector arc_normal = arc_AB->get_normal();
    	Vector start2end = arc_AB->get_end_point() - arc_AB->get_start_point();
    	start2end /= start2end.norm();
    	double dot = arc_normal * start2end;
    	if (fabs(dot) > 1e-8) return -1;  //  helix is not supported.
    	if (pointB->interpolation_type == G02_4) return -1; // 3D arc is not supported
    	// 2017.3.30 Tan Shiyong 007: END
    	//2017.6 重构，参考非总线 张瑞
		//直线矢量
		vec_line[0] = C[0] - B[0];
		vec_line[1] = C[1] - B[1];
		vec_line[2] = C[2] - B[2];
		//圆弧法向量
		vec_norm[0] = arc_normal[0];
		vec_norm[1] = arc_normal[1];
		vec_norm[2] = arc_normal[2];

		//vec_norm[0] = pointB->extra_mov_data.extra_data[EX_I1];
		//vec_norm[1] = pointB->extra_mov_data.extra_data[EX_J1];
		//vec_norm[2] = pointB->extra_mov_data.extra_data[EX_K1];

		//printf("vec_line: %f, %f, %f\n", vec_line[0], vec_line[1], vec_line[2]);
		//printf("vec_norm: %f, %f, %f\n", vec_norm[0], vec_norm[1], vec_norm[2]);

		if (fabs(DotProd(vec_line, vec_norm)) < 1e-10) {
			//printf("Line and Arc is Coplaner!!!\n");
			//printf("surface_flag: %d\n", pointB->coord_info.surface_flag);
			return pointB->coord_info.surface_flag;
		} else {
			//printf("Line and Arc is not Coplaner!!!\n");
			return -1;
		}
	}
}

//判断两段圆弧加工轨迹是否在同一个平行与坐标平面的平面上
int CircleTransition::IsArcCoplaner(CompileData* pointB, CompileData* pointC) {
	int plane_segment1, plane_segment2;
	double coord[3];
	//获取两段加工轨迹的平面标识
	plane_segment1 = pointB->coord_info.surface_flag;
	plane_segment2 = pointC->coord_info.surface_flag;
	//printf("plane_segment1: %d\n", plane_segment1);
	//printf("plane_segment2: %d\n", plane_segment2);

	if (plane_segment1 != plane_segment2) {
		//printf("segment AB is not on the same plane of segment BC!!!\n");
		return -1;
	}
	Vector pA = pointB->path->get_start_point();
	Vector pB = pointB->path->get_end_point();
	Vector pC = pointC->path->get_end_point();
	if (plane_segment1 == 0) {    //XY
		coord[0] = pA.z();
		coord[1] = pB.z();
		coord[2] = pC.z();
	} else if (plane_segment1 == 1) {    //ZX
		coord[0] = pA.y();
		coord[1] = pB.y();;
		coord[2] = pC.y();
	} else if (plane_segment1 == 2) {    //YZ
		coord[0] = pA.x();
		coord[1] = pB.x();
		coord[2] = pC.x();
	} else {
		/*printf("coord: %f, %f, %f\n",
		 coord[0], coord[1], coord[2]);
		 printf("on a plane which is not parallel to certain 2D coordinate plane!!!\n");*/

		return 0;
	}

	if (coord[0] == coord[1] && coord[1] == coord[2]) {
		return plane_segment1;
	} else {
		//所在平面平行但不共面
		return -1;
	}
}

//返回圆弧数据段所对的圆心角，这一参数编译器并未给出
//返回值： 错误-- -1；其它 -- 圆心角的弧度值
double CircleTransition::GetArcCenterAngle(double* point_start,
		double* point_end, double* center, int clockwise) {
	double vec_start[3], vec_end[3];
	double vec_zero[3] = { 0, 0, 0 };
	double norm_start, norm_end;
	double cross_prod[3];
	double res;

	//归一化初位置和末位置矢量
	vec_start[0] = point_start[0] - center[0];
	vec_start[1] = point_start[1] - center[1];
	vec_start[2] = point_start[2] - center[2];
	norm_start = Distance(vec_start, vec_zero);
	vec_start[0] /= norm_start;
	vec_start[1] /= norm_start;
	vec_start[2] /= norm_start;

	vec_end[0] = point_end[0] - center[0];
	vec_end[1] = point_end[1] - center[1];
	vec_end[2] = point_end[2] - center[2];
	norm_end = Distance(vec_end, vec_zero);
	vec_end[0] /= norm_end;
	vec_end[1] /= norm_end;
	vec_end[2] /= norm_end;

	CrossProd(vec_start, vec_end, cross_prod);

	double sum = cross_prod[0] + cross_prod[1] + cross_prod[2];

	double dot_prod = DotProd(vec_start, vec_end);

	res = GetAngle(vec_start, vec_end);

	if (fabs(sum) < 1e-10) {    //叉积为0，非0即PI
		if (dot_prod > 1e-10) {
			//printf("The center angle is 0!!!\n");
			return 0;
		} else if (dot_prod < -1e-10) {
			//printf("The center angle is pi!!!\n");
			return PI;
		} else {
			//printf("0 vec error, no angle!!!\n");
			return -1;
		}
	} else if (sum > 1e-10) {
		res = (clockwise == 1) ? res : (2 * PI - res);
	} else {
		res = (clockwise == 0) ? res : (2 * PI - res);
	}
	return res;
}

//根据圆弧所在平面的标识，计算该平面的法向量, 该法向量与圆弧的方向无关
inline void CircleTransition::GetNormalVec(int plane, double* norm_vec) {
	switch (plane) {
	case 0:    //XY
		norm_vec[0] = 0;
		norm_vec[1] = 0;
		norm_vec[2] = 1;
		break;
	case 1:    //ZX
		norm_vec[0] = 0;
		norm_vec[1] = 1;
		norm_vec[2] = 0;
		break;
	case 2:    //YZ
		norm_vec[0] = 1;
		norm_vec[1] = 0;
		norm_vec[2] = 0;
		break;
	default:
		norm_vec[0] = 0;
		norm_vec[1] = 0;
		norm_vec[2] = 0;
		break;
	}
}

//计算圆弧所在平面的法向量
void CircleTransition::GetNormalVec(double* vec_start, double* vec_end,
		double* vec_center, double* res) {
	double rs[3], re[3];
	//构造径向量
	for (int i = 0; i < 3; i++) {
		rs[i] = vec_start[i] - vec_center[i];
		re[i] = vec_end[i] - vec_center[i];
	}
	//径向量归一化
	double norm_rs = norm(rs), norm_re = norm(re);
	for (int i = 0; i < 3; i++) {
		rs[i] /= norm_rs;
		re[i] /= norm_re;
	}
	//计算法向量
	CrossProd(rs, re, res);
	double norm_res = norm(res);
	//最后结果归一化
	for (int i = 0; i < 3; i++) {
		res[i] /= norm_res;
	}
}

inline void CircleTransition::PrintCompileData(CompileData* data) {
	printf("\n");
	printf("CompileData Info:\n");//2017.6 重构，参考非总线 张瑞
	printf("interpolation_type: %d\n", data->interpolation_type);
	printf("surface_flag: %d\n", data->coord_info.surface_flag);
	printf("surface_vec: %f %f %f\n", data->coord_info.surface_vector[0],
			data->coord_info.surface_vector[1],
			data->coord_info.surface_vector[2]);
	printf("mask: %d\n", data->axis_mov_data.mask);
	printf("dest_pos: %f %f %f\n", data->axis_mov_data.dest_pos[0],
			data->axis_mov_data.dest_pos[1], data->axis_mov_data.dest_pos[2]);

	printf("center_pos: %f %f %f\n", data->extra_mov_data.extra_data[EX_I],
			data->extra_mov_data.extra_data[EX_J],
			data->extra_mov_data.extra_data[EX_K]);

	printf("normal_vec: %f %f %f\n", data->extra_mov_data.extra_data[EX_I1],
			data->extra_mov_data.extra_data[EX_J1],
			data->extra_mov_data.extra_data[EX_K1]);

	printf("radius: %f\n", data->extra_mov_data.extra_data[EX_R]);

	printf("center_angle: %f\n", data->extra_mov_data.extra_data[EX_AR]);

	printf("%f, %f\n", data->extra_mov_data.extra_data[EX_Q],
			data->extra_mov_data.extra_data[EX_L]);

	/*printf("Feed Info: %d %d %d %d %f %f %f %f %d\n",
	 data->feed_info.feed_unit,
	 data->feed_info.speed_ctrl_mode,
	 data->feed_info.dwell_flag,
	 data->feed_info.no_need_lookahead,
	 data->feed_info.usr_target_feed_speed,
	 data->feed_info.calc_target_feed_speed,
	 data->feed_info.end_feed_speed,
	 data->feed_info.cur_speed,
	 data->feed_info.dwell_value);*/
	printf("\n");
}

//检测一段2维圆弧始末半径误差是否在允许的误差范围之内
bool CircleTransition::CheckArcPath2D(double* start, double* end,
		double* center, double arc_error) {
	bool res = false;

	double rs = Distance2D(start, center);
	double re = Distance2D(end, center);
	double r_err = fabs(rs - re);

	if (r_err < arc_error) {
		res = true;
	}

	return res;
}

inline double CircleTransition::norm(double* vec) {
	double res = sqrt(pow(vec[0], 2) + pow(vec[1], 2) + pow(vec[2], 2));
	if (fabs(res) < 1e-10) {
		res = 0;
	}
	return res;
}

inline double CircleTransition::max(double x, double y) {
	return (x > y) ? x : y;
}

inline double CircleTransition::min(double x, double y) {
	return (x < y) ? x : y;
}

inline int CircleTransition::MakePathInfo(CompileData* dest,
		Vector startVec) {
	int res = ERROR_NONE;
	//如果原有path指针不为空，则删除原有path指针指向的Path类对象
	if (dest->path != NULL) {
		delete dest->path;
		dest->path = NULL;
	}

//	Vector startVec(start->axis_mov_data.dest_pos[0],
//			start->axis_mov_data.dest_pos[1], start->axis_mov_data.dest_pos[2]);
	if (dest->interpolation_type == G02 || dest->interpolation_type == G03) {
		//如果是G02或者G03指令，强制用圆心构造圆弧而不用半径构造。因为用半径构造时可能会出错（用户指定了半径值为负，但是到此模块已经没有负值的半径）
		dest->extra_mov_data.SetMask(EX_R, 0);
	}

	//生成新的Path类对象
	res = dest->GeneratePath(startVec);
	return res;
}
