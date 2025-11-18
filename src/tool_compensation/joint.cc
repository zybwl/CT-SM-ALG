/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file joint.cc
 * @author 陈晓颖
 * @date 2013-12-9
 * @brief 本源文件包含刀具半径补偿转接抽象类定义。
 *
 */
#include "joint.h"
#include "vector.h"
#include "path.h"
#include "arc_path.h"
#include "math_common.h"

const double Joint::m_shorten_type_limit = sin(PI / 180);

//判断两条路径的转接类型
Joint::JointType Joint::JudgeJointType(const Path* path1, const Path* path2, const Vector& normal, bool is_normal_reversed) {
	//第一条路径的终点切线方向
	Vector end_tangent1 = path1->get_end_tangent();
	//第二条路径的起点切线方向
	Vector start_tangent2 = path2->get_start_tangent();

	Vector act_normal(normal);
	if(is_normal_reversed) {
		act_normal.negate();
	}
	//在刀补平面内与第一条路径终点切线垂直的向量
	Vector vertical1 = act_normal.cross(end_tangent1);
	double cos_vertical_angle = vertical1 * start_tangent2;

	//首先校验特殊情况
	if(fabs(cos_vertical_angle) < m_shorten_type_limit) {
		double cos_angle = end_tangent1 * start_tangent2;
		//自然过渡
		if(cos_angle >= 0.0) {
			return SMOOTHING;
		}else {
			//两段直线则均为插入型，其它情况缩短或插入取决与刀补方向
			if(path1->GetId() == LINE_ID && path2->GetId() == LINE_ID){
				return INSERTION;
			}else if(path1->GetId() == LINE_ID && path2->GetId() == ARC_ID) {
				ArcPath* arc_path2 = (ArcPath*)(path2);
				Vector normal2 = arc_path2->get_normal();
				return normal2.equal(act_normal, kMachineZero) ? INSERTION : SHORTEN;
			}else if(path1->GetId() == ARC_ID && path2->GetId() == LINE_ID) {
				ArcPath* arc_path1 = (ArcPath*)(path1);
				Vector normal1 = arc_path1->get_normal();
				return normal1.equal(act_normal, kMachineZero) ? INSERTION : SHORTEN;
			}else if(path1->GetId() == ARC_ID && path2->GetId() == ARC_ID){
				ArcPath* arc_path1 = (ArcPath*)(path1);
				ArcPath* arc_path2 = (ArcPath*)(path2);
				Vector normal1 = arc_path1->get_normal();
				Vector normal2 = arc_path2->get_normal();
				if(normal1.equal(normal2, kMachineZero)) {
					return normal1.equal(act_normal, kMachineZero) ? INSERTION : SHORTEN;
				}else {
					double radius1 = arc_path1->get_radius();
					double radius2 = arc_path2->get_radius();
					if(fabs(radius1-radius2) < kMachineZero) {
						//此时两段圆弧半径相等
						return INSERTION;
					}else {
						//按曲率更大的一段为准判断插入型还是缩短型
						if(radius1 > radius2) {
							return normal2.equal(act_normal, kMachineZero) ? INSERTION : SHORTEN;
						}else {
							return normal1.equal(act_normal, kMachineZero) ? INSERTION : SHORTEN;
						}
					}
				}
			}
		}
	}

	if(cos_vertical_angle > m_shorten_type_limit) {
		return SHORTEN;
	}
	else {
		double cos_angle = end_tangent1 * start_tangent2;
		if(cos_vertical_angle > 0 && cos_angle > 0) {
			return SHORTEN;
		}
		if(cos_angle >= 0.0) {
			return ELONGATION;
		}
		else {
			return INSERTION;
		}
	}
}
