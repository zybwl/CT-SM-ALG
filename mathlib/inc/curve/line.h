/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file line.h
 * @author 陈晓颖
 * @date 2013-9-24
 * @brief 本头文件包含直线类的声明
 */

#ifndef LINE_H_
#define LINE_H_

#include "curve.h"

namespace mathlib {
/**
 * @brief 直线接口类，表示空间一条无限延伸的直线
 */
class Line : public Curve {
public:
	/**
	 * @brief 直线类构造函数
	 * @param Vector& point：直线上的一点
	 * @param Vector& direction：直线的单位方向矢量
	 * @return 无
	 */
	Line(const Vector& point, const Vector& direction);
	/**
	 * @brief 将直线沿一向量平移
	 * @param Vector& vector：平移方向向量
	 * @return 平移后的直线
	 */
	virtual Line* Translate(const Vector& vector);
	/**
	 * @brief 指定平面法向量，将直线沿线上每一个点的切线的垂线方向平移指定的距离
	 * @param Vector& normal：指定平面法向量
	 * @param double distance：平移方向的距离
	 * @return 平移后的直线
	 */
	virtual Line* Translate(const Vector& normal, double distance);
	/**
	 * @brief 得到直线的方向向量
	 * @param 无
	 * @return 直线的方向向量
	 */
	inline const Vector& GetDirection() const { return m_direction;}
	/**
	 * @brief 得到直线上的一点坐标
	 * @param 无
	 * @return 直线上的一点坐标
	 */
	inline const Vector& GetPoint() const { return m_point; };
private:
	Vector m_point;	//起点坐标
	Vector m_direction;		//单位方向向量
};
}
#endif /* LINE_H_ */
