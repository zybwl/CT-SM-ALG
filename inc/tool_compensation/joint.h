/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file joint.h
 * @author 陈晓颖
 * @date 2013-12-9
 * @brief 本源文件包含刀具半径补偿转接抽象类声明。
 *
 */
#ifndef JOINT_H_
#define JOINT_H_

namespace mathlib {
	class Path;
	class Vector;
};
using namespace mathlib;
/**
 * @brief：刀具半径补偿转接抽象类
 */
class Joint {
public:
	//转接类型枚举类
	enum JointType {
		ELONGATION,		//伸长型
		SHORTEN,		//缩短型
		INSERTION,		//插入型
		SMOOTHING		//平滑型
	};

	virtual ~Joint() {}
	/**
	 * @brief 判断两条路径的转接类型
	 * @param Path* path1：第一条路径
	 * @param Path* path2：第二条路径
	 * @param Vector& normal：半径补偿的法向量方向
	 * @param bool is_normal_reversed：标识刀补向量是否需要反向
	 * @return 无
	 */
	static JointType JudgeJointType(const Path* path1, const Path* path2, const Vector& normal, bool is_normal_reversed);
private:
	//在判断转接类型时，如果两条直线的内边夹角在1度以内，本来应该为缩短型，但是按照插入型处理
	static const double m_shorten_type_limit;
};

#endif /* JOINT_H_ */
