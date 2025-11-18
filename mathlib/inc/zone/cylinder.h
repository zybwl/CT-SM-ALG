/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file cylinder.h
 * @author 陈晓颖
 * @date 2013-9-24
 * @brief 本头文件包含圆柱体区域类的声明
 *
 */
#ifndef CYLINDER_H_
#define CYLINDER_H_

#include "zone.h"
#include "flat_surface.h"
#include "cylinder_surface.h"

namespace mathlib {
/**
 * @brief 圆柱体区域
 */
class Cylinder : public Zone {
public:
	//父类同名函数IsInside(Path* path, double deviation = 0.0)不能在调用子类指针时使用，在此
	//声明之后可以使用
	using Zone::IsInside;
	/**
	 * @brief 圆柱体构造函数
	 * @param Vector& center：圆心坐标
	 * @param Vector& direction：圆柱轴线方向
	 * @param double radius：圆柱体半径
	 * @param double high：圆柱体的高度
	 * @return 无
	 */
	Cylinder(Vector& center, Vector& direction, double radius, double high);
	/**
	 * @brief 圆柱体析构函数
	 * @param 无
	 * @return 无
	 */
	virtual ~Cylinder();
	/**
	 * @brief 判断点是否在区域内
	 * @param Vector& point：点的坐标
	 * @param double deviation：偏差
	 * 如果点在区域外，但是在偏差范围内，可以认为点在区域内
	 * @return 点是否在区域内部
	 */
	virtual bool IsInside(const Vector& point, double deviation = 0.0);
private:
	/**
	 * @brief 得到路径在圆柱体内部的集合
	 * @param Path* path：指定路径
	 * @param double deviation：偏差
	 * 	如果路径不在区域内部，但是在误差范围内，可以认为路径在区域内部
	 * 	偏差可以为负，为负时表示相反的意思，即路径即使在区域外部，但是在边界偏差范围内，
	 * 	认为路径不在区域内部
	 * @return 路径在圆柱体区域内的集合
	 */
	virtual Set<double> GetInsidePart(Path* path, double deviation = 0.0);

	FlatSurface* m_top_face;			//上底面
	FlatSurface* m_bottom_face;			//下底面
	CylinderSurface* m_cylinder_face;	//圆柱面
};
}

#endif /* CYLINDER_H_ */
