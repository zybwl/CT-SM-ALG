/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file flat_surface.h
 * @author 陈晓颖
 * @date 2013-9-24
 * @brief 本头文件包含平面类的声明
 *
 */

#ifndef FLAT_SURFACE_H_
#define FLAT_SURFACE_H_

#include "math_common.h"
#include "vector.h"
#include "surface.h"

namespace mathlib {
/**
 * @brief 平面类
 */
class FlatSurface : public Surface {
public:
	/**
	 * @brief 构造函数
	 * @param const Vector& point 平面上的一点
	 * @param const Vector& normal 平面的法向量
	 * @return 无
	 */
	FlatSurface(const Vector& point, const Vector& normal) {
		m_normal = normal;
		m_point = point;
	};
	/**
	 * @brief 求直线与平面法向量指向的一侧空间的交集，用直线参数作为集合范围
	 * @param const LinePath* line_path 直线路径
	 * @param double deviation 偏差
	 * 	如果路径不在平面的前方，但是在误差范围内，可以认为路径在平面的前方；
	 * 	偏差可以为负，为负时表示相反的意思，即路径即使在平面前方，但是在边界偏差范围内，
	 * 	认为路径不在平面前方
	 * @return 直线路径在平面前方的取值范围（用直线参数表示）
	 */
	virtual Set<double> GetLineFrontPart(LinePath* line, double deviation = 0.0) const;
	/**
	 * @brief 求圆弧与平面法向量指向的一侧空间的交集，用圆弧的张角作为集合范围
	 * @param const ArcPath* arc_apth 圆弧路径
	 * @param double deviation 偏差
	 * 	如果路径不在平面的前方，但是在误差范围内，可以认为路径在平面的前方；
	 * 	偏差可以为负，为负时表示相反的意思，即路径即使在平面前方，但是在边界偏差范围内，
	 * 	认为路径不在平面前方
	 * @return 圆弧路径在平面前方的取值范围（用圆弧参数表示）
	 */
	virtual Set<double> GetArcFrontPart(ArcPath* arc_path, double deviation = 0.0) const;
	/**
	 * @brief 求螺旋线与面法向量指向的一侧空间的交集，用圆弧的张角作为集合范围
	 * @param const ArcPath* arc_apth 螺旋线路径
	 * @param double deviation 偏差
	 * 	如果路径不在面的前方，但是在误差范围内，可以认为路径在面的前方；
	 * 	偏差可以为负，为负时表示相反的意思，即路径即使在面前方，但是在边界偏差范围内，
	 * 	认为路径不在面前方
	 * @return 螺旋线路径在面前方的取值范围（用圆弧参数表示）
	 */
	virtual Set<double> GetHelixFrontPart(HelixPath* helix_path, double deviation = 0.0) const;
	/**
	 * @brief 求螺线与面法向量指向的一侧空间的交集，用圆弧的张角作为集合范围
	 * @param const ArcPath* arc_apth 螺线路径
	 * @param double deviation 偏差
	 * 	如果路径不在面的前方，但是在误差范围内，可以认为路径在面的前方；
	 * 	偏差可以为负，为负时表示相反的意思，即路径即使在面前方，但是在边界偏差范围内，
	 * 	认为路径不在面前方
	 * @return 螺线路径在面前方的取值范围（用圆弧参数表示）
	 */
	virtual Set<double> GetSpiralFrontPart(SpiralPath* spiral_path, double deviation = 0.0) const;
	/**
	 * @brief 判断点是否在平面的内侧
	 * @param Vector& vector 点的坐标
	 * @param double deviation 偏差
	 * 如果给定点在指定区域边界外偏差范围内，则认为点在指定区域内
	 * @return 点是否在平面内侧
	 */
	virtual bool IsInFront(const Vector& point, double deviation = 0.0) const;
private:
	Vector m_normal;
	Vector m_point;

	/**
	 * @brief 得到从螺线起点开始搜索的区域
	 * @param double& theta：OQ与起点径向量的夹角
	 * @param int interval_num：区域的编号
	 * @param double sides[]：区域左右边界存储数组
	 * @return 空
	 */
	inline static void GetStartinterval(double& theta, double& total_angle, int interval_num, double sides[]);
	/**
	 * @brief 得到从螺线起点开始搜索的螺线一周区域
	 * @param double& theta：OQ与起点径向量的夹角
	 * @param double sides[]：区域左右边界存储数组
	 * @return 空
	 */
	inline static void GetTotalStartinterval(double& theta, double& total_angle, double sides[]);
	/**
	 * @brief 得到从螺线起点开始搜索的区域
	 * @param double& theta：OQ与终点径向量的夹角
	 * @param double& total_angle：螺线的总旋转角度
	 * @param int interval_num：区域的编号
	 * @param double sides[]：区域左右边界存储数组
	 * @return 空
	 */
	inline static void GetEndinterval(double& theta, double& total_angle, int interval_num, double sides[]);
	/**
	 * @brief 得到从螺线终点开始搜索的螺线一周区域
	 * @param double& theta：OQ与起点径向量的夹角
	 * @param double sides[]：区域左右边界存储数组
	 * @return 空
	 */
	inline static void GetTotalEndinterval(double& theta, double& total_angle, double sides[]);
};
//得到从螺线起点开始搜索的区域
inline void FlatSurface::GetStartinterval(double& theta, double& total_angle, int interval_num, double sides[]) {
	switch(interval_num) {
	case 1:{
		sides[0] = theta - HALF_PI;
		sides[1] = theta;
	}
		break;
	case 2: {
		sides[0] = theta;
		sides[1] = theta + HALF_PI;
	}
		break;
	case 3: {
		sides[0] = theta + HALF_PI;
		sides[1] = theta + PI;
	}
		break;
	default: {
		sides[0] = theta + PI;
		sides[1] = theta + ONE_AND_HALF_PI;
	}
		break;
	}
}
//得到从螺线起点开始搜索的螺线一周区域
inline void FlatSurface::GetTotalStartinterval(double& theta, double& total_angle, double sides[]) {
	sides[0] = theta - HALF_PI;
	sides[1] = theta + ONE_AND_HALF_PI;
}
//得到从螺线终点开始搜索的区域
inline void FlatSurface::GetEndinterval(double& theta, double& total_angle, int interval_num, double sides[]) {
	switch(interval_num) {
	case 1:{
		sides[0] = total_angle - theta;
		sides[1] = total_angle - theta + HALF_PI;
	}
		break;
	case 2: {
		sides[0] = total_angle - theta - HALF_PI;
		sides[1] = total_angle - theta;
	}
		break;
	case 3: {
		sides[0] = total_angle - theta - PI;
		sides[1] = total_angle - theta - HALF_PI;
	}
		break;
	default: {
		sides[0] = total_angle - theta - ONE_AND_HALF_PI;
		sides[1] = total_angle - theta - PI;
	}
		break;
	}
}
//得到从螺线起点开始搜索的螺线一周区域
inline void FlatSurface::GetTotalEndinterval(double& theta, double& total_angle, double sides[]) {
	sides[0] = total_angle - theta - ONE_AND_HALF_PI;
	sides[1] = total_angle - theta + HALF_PI;
}
}
#endif /* FLAT_SURFACE_H_ */
