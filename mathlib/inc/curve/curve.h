/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file curve.h
 * @author 陈晓颖
 * @date 2013-9-24
 * @brief 本头文件包含曲线抽象类的声明
 */
#ifndef CURVE_H_
#define CURVE_H_

#include "vector.h"

namespace mathlib {
/**
 * @brief 曲线接口类，表示没有边界的曲线
 */
class Curve {
public:
	virtual ~Curve() {};
	/**
	 * @brief 将曲线沿一向量平移
	 * @param const Vector& vector 平移的向量大小
	 * @return 平移之后的曲线
	 */
	virtual Curve* Translate(const Vector& vector) = 0;
	/**
	 * @brief 指定平面法向量，将曲线沿线上每一个点的切线的垂线方向平移指定的距离
	 * @param const Vector& normal 指定的法向量
	 * @param double distance 平移的距离
	 * @return 平移之后的曲线
	 */
	virtual Curve* Translate(const Vector& normal, double distance) = 0;
};
}
#endif /* CURVE_H_ */
