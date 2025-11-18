/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file cuboid.h
 * @author 陈晓颖
 * @date 2013-9-24
 * @brief 本头文件包含长方体区域类的声明
 *
 */
#ifndef CUBOID_H_
#define CUBOID_H_

#include "zone.h"

namespace mathlib {

class Path;
class Surface;
/**
 * @brief 长方体区域
 */
class Cuboid : public Zone {
public:
	//父类同名函数IsInside(Path* path, double deviation = 0.0)不能在调用子类指针时使用，在此
	//声明之后可以使用
	using Zone::IsInside;
	/**
	 * @brief 通过指定长方体的体对角线上的两个点坐标构造长方体
	 * @param double x1：对角线上第一个点的x坐标
	 * @param double y1：对角线上第一个点的y坐标
	 * @param double z1：对角线上第一个点的z坐标
	 * @param double x1：对角线上第二个点的x坐标
	 * @param double y2：对角线上第二个点的y坐标
	 * @param double z2：对角线上第二个点的z坐标
	 * @return 无
	 */
	Cuboid(double x1, double y1, double z1, double x2, double y2, double z2, bool& is_sucess);
	/**
	 * @brief 根据长方体对角线上的两个点坐标构造长方体
	 * @param 无
	 * @return 无
	 */
	Cuboid(Vector& bottom_left, Vector& top_right, bool& is_sucess);
	/**
	 * @brief 根据长方体对角线上的两个点坐标构造长方体
	 * @param 无
	 * @return 无
	 */
	Cuboid(double bottom_left[], double top_right[], bool& is_sucess);
	/**
	 * @brief 析构函数
	 * @param 无
	 * @return 无
	 */
	virtual ~Cuboid();
	/**
	 * @brief 判断点是否在区域内
	 * @param Vector& point：点的坐标
	 * @param double deviation：偏差
	 * 如果点在区域外但是在偏差范围内，则可以认为点在区域内
	 * @return 点是否在区域内部
	 */
	virtual bool IsInside(const Vector& point, double deviation = 0.0);
private:
	/**
	 * @brief 得到路径在区域内部的集合
	 * @param Path* path：指定路径
	 * @param double deviation：偏差
	 * 	如果路径不在区域内部，但是在误差范围内，可以认为路径在区域内部
	 * 	偏差可以为负，为负时表示相反的意思，即路径即使在区域外部，但是在边界偏差范围内，
	 * 	认为路径不在区域内部
	 * @return 路径在长方体区域内的集合
	 */
	virtual Set<double> GetInsidePart(Path* path, double deviation = 0.0);
	/**
	 * @brief 设置长方体区域的边界
	 * @param Path* path：指定路径
	 * @param double deviation：偏差
	 * 	如果路径不在区域内部，但是在误差范围内，可以认为路径在区域内部
	 * 	偏差可以为负，为负时表示相反的意思，即路径即使在区域外部，但是在边界偏差范围内，
	 * 	认为路径不在区域内部
	 * @return 路径在长方体区域内的集合
	 */
	void SetLimit(Vector& bottom_left, Vector& top_right, bool& is_sucess);
	//围城长方体平面的个数
	static const int kSurfaceNum = 6;
	Surface* m_face[kSurfaceNum];
};
}
#endif /* CUBOID_H_ */
