/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file linear_joint.h
 * @author 陈晓颖
 * @date 2013-12-9
 * @brief 本源文件包含刀具半径补偿直线转接类声明。
 *
 */
#ifndef LINEAR_JOINT_H_
#define LINEAR_JOINT_H_

#include "joint.h"
#include "path.h"
/**
 * @brief：刀具半径补偿直线转接类
 */
class LinearJoint : public Joint {
public:
	/**
	 * @brief 将两条路径用直线转接
	 * @param Path* path1：第一条路径
	 * @param Path* path2：第二条路径
	 * @param Vector& normal：半径补偿的法向量方向
	 * @param Path** joint_pathes：两条路径中间的直线转接路径
	 * @param bool is_normal_reversed：标识刀补向量是否需要反向
	 * @return 转接路径的个数；-1表示转接失败
	 */
	int Join(Path* path1, Path* path2, Vector& normal, Path**& pathes, Joint::JointType joint_type);
private:

};

#endif /* LINEAR_JOINT_H_ */
