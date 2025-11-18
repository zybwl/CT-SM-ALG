/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file path_intersect.h
 * @author 陈晓颖
 * @date 2013-9-24
 * @brief 本头文件包含求曲线交点类的声明
 */

#ifndef PATH_INTERSECT_H_
#define PATH_INTERSECT_H_

#include "vector.h"

namespace mathlib {

class Path;
class LinePath;
class ArcPath;
class SpiralPath;

class PathIntersect {
public:
	/**
	 * @brief 得到两条曲线的交点，交点在第一条路径中用参数表示
	 * @param Path* path1：第一条路径
	 * @param Path* path2：第二条路径
	 * @param double** param：得到交点用第一条直线表示的参数数组
	 * @return 交点的个数
	 */
	static int Intersect(Path* path1, Path* path2, double*& param);
	/**
	 * @brief 求两条共面直线的交点
	 * @param LinePath* line_path1：第一条直线
	 * @param LinePath* line_path2：第二条直线
	 * @param double param[]：直线交点在第一条直线中的参数表示
	 * @return 两条直线的交点个数；-1表示重合，0表示无交点，1表示一个交点
	 */
	static int IntersectPath(LinePath* line_path1, LinePath* line_path2, double param[]);
	/**
	 * @brief 求共面的直线与圆弧路径的交点
	 * @param LinePath* line_path：直线路径
	 * @param ArcPath* arc_path：圆弧路径
	 * @param double param[]：直线交点在直线中的参数表示
	 * @return 无
	 */
	static int IntersectPath(LinePath* line_path, ArcPath* arc_path, double param[]);
	/**
	 * @brief 求共面的直线与圆弧路径的交点
	 * @param LinePath* line_path：直线路径
	 * @param ArcPath* arc_path：圆弧路径
	 * @param double param[]：直线交点在圆弧上用参数表示
	 * @return 交点的个数
	 */
	static int IntersectPath(ArcPath* arc_path, LinePath* line_path, double param[]);
	/**
	 * @brief 求共面的两条圆弧路径的交点
	 * @param ArcPath* arc_path1：第一条圆弧路径
	 * @param ArcPath* arc_path2：第二条圆弧路径
	 * @param double param[]：交点在第一条圆弧路径中的参数表示
	 * @return 交点的个数
	 */
	static int IntersectPath(ArcPath* arc_path1, ArcPath* arc_path2, double param[]);
	/**
	 * @brief 求共面的一条螺线与一条直线之间的交点
	 * @param HelixPath* helix_path：螺线路径
	 * @param LinePath* line_path：直线路径
	 * @param double param[]：交点在螺线路径中的表示
	 * @return 交点的个数
	 */
//	static int IntersectPath(SpiralPath* spiral_path, LinePath* line_path, double param[]);
	static double Spiral_Line_P(double param);
	static double Spiral_Line_D(double param);
	static void SetCoeff(double coeff[], int num);
private:
	//用来村数计算交点时的中间变量
	static double m_coeff[10];
};
}

#endif /* PATH_INTERSECT_H_ */
