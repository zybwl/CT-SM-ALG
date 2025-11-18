/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file surface.h
 * @author 陈晓颖
 * @date 2013-9-24
 * @brief 本头文件包含面的抽象类的声明
 *
 */

#ifndef SURFACE_H_
#define SURFACE_H_

#include "path.h"
#include "math_common.h"

namespace mathlib {

class LinePath;
class ArcPath;
class HelixPath;
class SpiralPath;
/**
 * @brief 面类接口，所有面继承此接口
 */
class Surface {
public:
	virtual ~Surface() {}
	/**
	 * @brief 	求指定曲线在面一侧的点的集合，用曲线的参数表示
	 * @param	Path* path：指定
	 * @param double deviation：偏差
	 * 	如果路径不在面的前方，但是在误差范围内，可以认为路径在面的前方；
	 * 	偏差可以为负，为负时表示相反的意思，即路径即使在面前方，但是在边界偏差范围内，
	 * 	认为路径不在面前方
	 * @return	曲线上的点在面一侧的参数集合
	 */
	Set<double> GetFrontPart(Path* path, double deviation = 0.0) const;
	/**
	 * @brief 求直线与面法向量指向的一侧空间的交集，用直线参数作为集合范围
	 * @param const LinePath* line_path 直线路径
	 * @param double deviation 偏差
	 * 	如果路径不在面的前方，但是在误差范围内，可以认为路径在面的前方；
	 * 	偏差可以为负，为负时表示相反的意思，即路径即使在面前方，但是在边界偏差范围内，
	 * 	认为路径不在面前方
	 * @return 直线路径在面前方的取值范围（用直线参数表示）
	 */
	virtual Set<double> GetLineFrontPart(LinePath* line, double deviation = 0.0) const = 0;
	/**
	 * @brief 求圆弧与面法向量指向的一侧空间的交集，用圆弧的张角作为集合范围
	 * @param const ArcPath* arc_apth 圆弧路径
	 * @param double deviation 偏差
	 * 	如果路径不在面的前方，但是在误差范围内，可以认为路径在面的前方；
	 * 	偏差可以为负，为负时表示相反的意思，即路径即使在面前方，但是在边界偏差范围内，
	 * 	认为路径不在面前方
	 * @return 圆弧路径在面前方的取值范围（用圆弧参数表示）
	 */
	virtual Set<double> GetArcFrontPart(ArcPath* circle, double deviation = 0.0) const = 0;
	/**
	 * @brief 求螺旋线与面法向量指向的一侧空间的交集，用圆弧的张角作为集合范围
	 * @param const ArcPath* arc_apth 螺旋线路径
	 * @param double deviation 偏差
	 * 	如果路径不在面的前方，但是在误差范围内，可以认为路径在面的前方；
	 * 	偏差可以为负，为负时表示相反的意思，即路径即使在面前方，但是在边界偏差范围内，
	 * 	认为路径不在面前方
	 * @return 螺旋线路径在面前方的取值范围（用圆弧参数表示）
	 */
	virtual Set<double> GetHelixFrontPart(HelixPath* helix, double deviation = 0.0) const = 0;
	/**
	 * @brief 求螺线与面法向量指向的一侧空间的交集，用圆弧的张角作为集合范围
	 * @param const ArcPath* arc_apth 螺线路径
	 * @param double deviation 偏差
	 * 	如果路径不在面的前方，但是在误差范围内，可以认为路径在面的前方；
	 * 	偏差可以为负，为负时表示相反的意思，即路径即使在面前方，但是在边界偏差范围内，
	 * 	认为路径不在面前方
	 * @return 螺线路径在面前方的取值范围（用圆弧参数表示）
	 */
	virtual Set<double> GetSpiralFrontPart(SpiralPath* spiral, double deviation = 0.0) const = 0;
	/**
	 * @brief 判断点是否在面的内侧
	 * @param Vector& vector 点的坐标
	 * @param double deviation 偏差
	 * 如果给定点在指定区域边界外偏差范围内，则认为点在指定区域内
	 * @return 点是否在面内侧
	 */
	virtual bool IsInFront(const Vector& point, double deviation = 0.0) const = 0;
	/**
	 * @brief 判断点是否在面的外侧
	 * @param Vector& vector：点的坐标
	 * @param double deviation：偏差
	 * 如果给定点在指定区域边界内偏差范围内，则认为点在指定区域内
	 * @return 点是否在面外侧
	 */
	bool IsInBack(const Vector& point, double deviation = 0.0) const;
	/**
	 * @brief 判断点是否在面上
	 * @param Vector& vector：点的坐标
	 * @param double deviation：偏差
	 * 如果给定点不在面上，但是在偏差范围内，则认为点在面上
	 * @return 点是否在面上
	 */
	bool IsOnSurface(const Vector& point, double deviation) const;
};
}
#endif /* SURFACE_H_ */
