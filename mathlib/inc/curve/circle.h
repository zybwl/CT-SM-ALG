/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file circle.h
 * @author 陈晓颖
 * @date 2013-9-24
 * @brief 本头文件包含圆的声明
 */
#ifndef CIRCLE_H_
#define CIRCLE_H_

#include "curve.h"

namespace mathlib {
/**
 * @brief 圆，包含圆的位置和方向
 */
class Circle : public Curve {
public:
	/**
	 * @brief 圆弧类构造函数
	 * @param Vector& center：圆弧圆心
	 * @param Vector& normal：圆弧法向量
	 * @param double radius：圆弧半径
	 * @return 无
	 */
	Circle(const Vector& center, const Vector& normal, double radius);
	/**
	 * @brief 将圆弧沿一向量平移
	 * @param Vector& vector：平移方向向量
	 * @return 平移后的圆弧
	 */
	virtual Circle* Translate(const Vector& vector);
	/**
	 * @brief 指定法向量，将圆弧沿线上每一个点的切线的垂线方向平移指定的距离
	 * @param Vector& normal：指定平面法向量
	 * @param double distance：平移方向的距离
	 * @return 平移后的圆弧
	 */
	virtual Circle* Translate(const Vector& normal, double distance);
	/**
	 * @brief 返回圆的圆心位置
	 * @param 无
	 * @return 圆的圆心位置坐标
	 */
	inline Vector& GetCenter() { return m_center; }
	/**
	 * @brief 返回圆的半径
	 * @param 无
	 * @return 圆的半径大小
	 */
	inline double GetRadius() const { return m_radius; }
	/**
	 * @brief 返回圆的旋转法向量
	 * @param 无
	 * @return 圆的旋转法向量
	 */
	inline const Vector& GetNormal() const { return m_normal; }
	/**
	 * @brief 得到圆上给定点的半径方向矢量
	 * @param Vector& point 给定点的位置坐标
	 * @return 圆上给定点的半径方向矢量
	 */
	inline Vector GetRadiusDirection(Vector& point) {
		if(m_radius > kZeroDouble) {
			return (point - m_center) / m_radius;
		}
		return Vector(0.0, 0.0, 0.0);
	}
	/**
	 * @brief 得到圆上给定点的切线方向
	 * @param Vector& point 给定点的位置坐标
	 * @return 圆上给定点的切线方向
	 */
	inline Vector GetTangent(Vector& point) {
		if(m_radius > kZeroDouble) {
			Vector radius_direction = (point - m_center) / m_radius;
			return m_normal.cross(radius_direction);
		}
		return Vector(0.0, 0.0, 0.0);
	}
	/**
	 * @brief 设置圆弧的半径
	 * @param double radius 设置的半径值大小
	 * @return 无
	 */
	inline void SetRadius(double radius) { m_radius = radius; }
	/**
	 * @brief 设置圆弧的圆心
	 * @param const Vector& center 设置的圆弧的圆心坐标
	 * @return 无
	 */
	inline void SetCenter(const Vector& center) { m_center = center; }
private:
	Vector m_center;		//圆心坐标
	Vector m_normal;		//圆弧法向量，有顺时针和逆时针之分
	double m_radius;		//圆弧半径
};
}

#endif /* CIRCLE_H_ */
