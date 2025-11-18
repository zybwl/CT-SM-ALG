/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file zone.h
 * @author 陈晓颖
 * @date 2013-9-24
 * @brief 本头文件包含区域抽象类的声明
 *
 */
#ifndef ZONE_H_
#define ZONE_H_

#include "math_common.h"
#include "vector.h"

namespace mathlib {

class Path;
/**
 * @brief 区域接口类，区域由不同的曲面围成
 */
class Zone {
public:
	/**
	 * @brief 析构函数
	 * @param 无
	 * @return 无
	 */
	virtual ~Zone() {};
	/**
	 * @brief 判断指定路径是否在区域内
	 * @param Path* path 指定曲线路径
	 * @param double deviation 判断曲线路径的端点是否在长方体区域边界面上的误差限制
	 * @return 曲线路径是否在区域内部
	 */
	bool IsInside(Path* path, double deviation = 0.0);
	/**
	 * @brief 判断指定路径是否在长方体区域外
	 * @param Path* path 指定曲线路径
	 * @param double deviation 判断曲线路径的端点是否在长方体区域边界面上的误差限制
	 * @return 曲线路径是否在长方体区域内部
	 */
	bool IsOutside(Path* path, double deviation = 0.0);
	/**
	 * @brief 判断指定点是否在长方体区域内
	 * @param const Vector& point 指定点坐标
	 * @param double deviation 判断点是否在长方体区域边界面上的误差限制
	 * @return 曲线路径是否在长方体区域内部
	 */
	virtual bool IsInside(const Vector& point, double deviation = 0.0) = 0;
	/**
	 * @brief 判断点是否在区域外
	 * @param Vector& point 点的坐标
	 * @param double deviation 偏差
	 * 如果点在区域内但是在偏差范围内，则可以认为点在区域外
	 * @return 点是否在区域外部
	 */
	bool IsOutside(Vector& point, double deviation = 0.0);
private:
	/**
	 * @brief 得到路径在区域内的集合
	 * @param Path* path 指定路径
	 * @param double deviation 路径是否在长方体区域边界面上的误差限制
	 * @return 路径在区域内的集合
	 */
	virtual Set<double> GetInsidePart(Path* path, double deviation = 0.0) = 0;
};
}
#endif /* ZONE_H_ */
