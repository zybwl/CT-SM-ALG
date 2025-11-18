/**Copyright(C) 2017 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file bezier_path.h
 * @author Tan Shiyong
 * @date 2017-3-2
 * @brief This header file contains the declaration of BezierPath Class
 */

#ifndef BEZIER_PATH_H_
#define BEZIER_PATH_H_

#include "math_common.h"
#include "path.h"

namespace mathlib {
/**
 * @brief Bezier路径类,六控制点，用于拐角过渡
 */
class BezierPath : public Path {
public:
	/**
	 * @brief Bezier路径类构造函数
	 * @param Vector& control_points address pointing to six vectors of control points
	 * @return 无
	 */
	BezierPath(Vector* control_points);
	/**
	 * @brief 析构函数
	 * @param 无
	 * @return 无
	 */
	virtual ~BezierPath();
	/**
	 * @brief get control points
	 * @param 无
	 * @return 无
	 */
	Vector* GetControlPoints() const;
	/**
	 * @brief 复制一个路径实例
	 * @param 无
	 * @return 路径实例
	 */
	virtual BezierPath* Clone() const;
	/**
	 * @brief 将路径沿一向量平移
	 * @param Vector& vector：平移方向向量
	 * @return 平移后的路径
	 */
	virtual BezierPath* Translate(const Vector& vector);
	//指定平面法向量，将曲线上每个点沿切线垂直的方向平移指定的距离
	virtual BezierPath* Translate(const Vector& normal, double distance, int& result) { return this; };
	//得到路径的长度
	virtual double GetLength() { return 0.0; };
	/**
	 * @brief 根据参数（长度）获取曲线上点的位置
	 * @param double param 参数
	 * @return 曲线上点的位置
	 */
	virtual Vector GetPosByParam(double param) const;
	//根据路径的长度计算对应的位置坐标
	virtual Vector GetPosByLength(double length) const { return NULL; };
	//获取曲线参数的取值范围的集合
	virtual Set<double> GetRangeSet() { return Set<double>(0.0, 1.0); };
	//获取曲线参数的取值范围
	virtual double GetRange() { return 0.0; };
	//将类的成员变量按照一定顺序存放到数组中
	virtual void GetMemberData(double data[]) const {};
	/**
	 * @brief 获取Bezier的id
	 * @param 无
	 * @return Bezier的id
	 */
	virtual int GetId() const;
	//计算路径的可选参数
	virtual void CompletePathInfo() {};
	//获取曲线起点切线方向
	virtual const Vector& get_start_tangent() const { return NULL; };
	//获取曲线终点切线方向
	virtual const Vector& get_end_tangent() const { return NULL; };
	/**
	 * @brief 得到路径的起点
	 * @param 无
	 * @return 路径的起点
	 */
	virtual const Vector& get_start_point() const;
	/**
	 * @brief 得到路径的终点
	 * @param 无
	 * @return 路径的终点
	 */
	virtual const Vector& get_end_point() const;
	//设置起点坐标
	virtual bool SetStartPoint(const Vector& point, bool is_point_on_path = true) { return NULL; };
	//设置终点坐标
	virtual bool SetEndPoint(const Vector& point, bool is_point_on_path = true) { return NULL; };
	//根据给定坐标计算对应的参数值
	virtual double CalcParamForPos(const Vector& pos) { return 0.0; };
private:
	Vector* m_control_points; //pointer to six vectors of control points
};

}


#endif /* BEZIER_PATH_H_ */
