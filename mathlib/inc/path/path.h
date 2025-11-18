/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file path.h
 * @author 陈晓颖
 * @date 2013-9-24
 * @brief 本头文件包含路径抽象类的声明
 */

#ifndef PATH_H_
#define PATH_H_

#include "vector.h"
#include "math_set.h"

namespace mathlib {
/**
 * @brief 曲线路径类，表示有边界的曲线
 */
class Path {
public:
	virtual ~Path() {};

	//复制一个路径实例
	virtual Path* Clone() const = 0;
	//将曲线沿一向量平移
	virtual Path* Translate(const Vector& vector) = 0;
	//指定平面法向量，将曲线上每个点沿切线垂直的方向平移指定的距离
	virtual Path* Translate(const Vector& normal, double distance, int& result) = 0;

	//得到路径的长度
	virtual double GetLength() = 0;
	//根据曲线参数（长度）获取曲线上点的位置
	virtual Vector GetPosByParam(double param) const = 0;
	//根据路径的长度计算对应的位置坐标
	virtual Vector GetPosByLength(double length) const = 0;
	//获取曲线参数的取值范围的集合
	virtual Set<double> GetRangeSet() = 0;
	//获取曲线参数的取值范围
	virtual double GetRange() = 0;
	//将类的成员变量按照一定顺序存放到数组中
	virtual void GetMemberData(double data[]) const = 0;
	//获取曲线的id
	virtual int GetId() const = 0;
	//计算路径的可选参数
	virtual void CompletePathInfo() = 0;
	//获取曲线起点切线方向
	virtual const Vector& get_start_tangent() const = 0;
	//获取曲线终点切线方向
	virtual const Vector& get_end_tangent() const = 0;
	//得到曲线路径的起点
	virtual const Vector& get_start_point() const = 0;
	//得到曲线路径的终点
	virtual const Vector& get_end_point() const = 0;

	//设置起点坐标
	virtual bool SetStartPoint(const Vector& point, bool is_point_on_path = true) = 0;
	//设置终点坐标
	virtual bool SetEndPoint(const Vector& point, bool is_point_on_path = true) = 0;
	//根据给定坐标计算对应的参数值
	virtual double CalcParamForPos(const Vector& pos) = 0;
	//20170322 Li Zhe 001: 增加路径生成标记，表示该路径是用户NC代码生成还是刀补
	//模块生成，该标记当前仅限刀补模块使用。
	//标记该路径是否刀补模块生成
	void SetMIsCreateByToolCompensation(bool is_create_by_tool_compensation) {
		m_is_create_by_tool_compensation = is_create_by_tool_compensation;
	}
	//显示该路径是否刀补模块生成
	bool GetMIsCreateByToolCompensation() {
		return m_is_create_by_tool_compensation;
	}
private:
	//路径生成标记，用户NC代码生成，取0；半径补偿模块生成，取1；仅限刀补模块使用
	bool m_is_create_by_tool_compensation;
	//20170322 Li Zhe 001: End
};
}
#endif /* PATH_H_ */
