/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file cylinder_surface.h
 * @author 陈晓颖
 * @date 2013-9-24
 * @brief 本头文件包含圆柱面类的声明
 *
 */

#ifndef CYLINDERSURFACE_H_
#define CYLINDERSURFACE_H_

#include "surface.h"
#include "line_path.h"
#include "arc_path.h"

namespace mathlib {
/**
 * @brief 柱面类
 */
class CylinderSurface : public Surface {
public:
	/**
	 * @brief 圆柱面构造函数
	 * @param const Vector& direction：圆柱轴线方向，单位矢量
	 * @param const Vector& center：圆柱圆心的坐标
	 * @param double radius：圆柱的半径
	 * @return 	无
	 */
	CylinderSurface(const Vector& center, const Vector& direction, double radius);
	/**
	 * @brief 求直线与柱面法向量指向的一侧空间的交集，用直线参数作为集合范围
	 * @param const LinePath* line_path：直线路径
	 * @param double deviation：偏差
	 * 	如果路径不在平面的前方，但是在误差范围内，可以认为路径在平面的前方；
	 * 	偏差可以为负，为负时表示相反的意思，即路径即使在平面前方，但是在边界偏差范围内，
	 * 	认为路径不在平面前方
	 * @return 直线路径在圆柱面前方的取值范围（用直线参数表示）
	 */
	virtual Set<double> GetLineFrontPart(LinePath* line_path, double deviation = 0.0) const;
	/**
	 * @brief 求圆弧与柱面法向量指向的一侧空间的交集，用圆弧的张角作为集合范围
	 * @param const ArcPath* arc_apth：圆弧
	 * @param double deviation：偏差
	 * 	如果路径不在平面的前方，但是在误差范围内，可以认为路径在平面的前方；
	 * 	偏差可以为负，为负时表示相反的意思，即路径即使在平面前方，但是在边界偏差范围内，
	 * 	认为路径不在平面前方
	 * @return 圆弧路径在圆柱面前方的取值范围（用圆弧参数表示）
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
	virtual Set<double> GetHelixFrontPart(HelixPath* hleix_path, double deviation = 0.0) const {
		return Set<double>();
	};
	/**
	 * @brief 求螺线与面法向量指向的一侧空间的交集，用圆弧的张角作为集合范围
	 * @param const ArcPath* arc_apth 螺线路径
	 * @param double deviation 偏差
	 * 	如果路径不在面的前方，但是在误差范围内，可以认为路径在面的前方；
	 * 	偏差可以为负，为负时表示相反的意思，即路径即使在面前方，但是在边界偏差范围内，
	 * 	认为路径不在面前方
	 * @return 螺线路径在面前方的取值范围（用圆弧参数表示）
	 */
	virtual Set<double> GetSpiralFrontPart(SpiralPath* spiral_path, double deviation = 0.0) const {
		return Set<double>();
	};
	/**
	 * @brief 判断点是否在曲面的内侧
	 * @param Vector& vector：点的坐标
	 * @param double deviation：偏差
	 * 如果给定点在指定区域边界外偏差范围内，则认为点在指定区域内
	 * @return 点是否在曲面内侧
	 */
	virtual bool IsInFront(const Vector& point, double deviation = 0.0) const;
private:
	Line* m_axis;			//圆柱轴线
	double m_radius;		//圆柱半径
};
}
#endif /* CYLINDERSURFACE_H_ */
