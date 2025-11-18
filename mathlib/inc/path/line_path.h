/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file line_path.h
 * @author 陈晓颖
 * @date 2013-9-24
 * @brief 本头文件包含直线路径类的声明
 */

#ifndef PATH_LINE_H_
#define PATH_LINE_H_

#include "math_common.h"
#include "path.h"
#include "line.h"

namespace mathlib {
/**
 * @brief 直线路径类，表示有边界的直线
 */
class LinePath : public Path {
public:
	/**
	 * @brief 直线路径类构造函数
	 * @param Vector& start_point：直线路径的起点
	 * @param Vector& end_point：直线路径的终点
	 * @return 无
	 */
	LinePath(const Vector& start_point, const Vector& end_point);
	/**
	 * @brief 直线路径类构造函数
	 * @param Vector& start_point：直线路径的起点
	 * @param Vector direction：直线路径方向向量
	 * @param bool has_length：表示是否指定直线的长度；如果没有指定，直线长度默认为零
	 * @param double length：直线的长度
	 * @return 无
	 */
	LinePath(const Vector& start_point, const Vector& direction, bool has_length, double length = 0.0);
	/**
	 * @brief 直线路径类构造函数
	 * @param Vector& start_point：直线路径的起点
	 * @param Vector end_point：直线路径的终点
	 * @param Vector direction：直线路径方向向量
	 * @return 无
	 */
	LinePath(const Vector& start_point, const Vector& end_point, const Vector& direction);
	/**
	 * @brief 析构函数
	 * @param 无
	 * @return 无
	 */
	virtual ~LinePath() {};
	/**
	 * @brief 复制一个路径实例
	 * @param 无
	 * @return 路径实例
	 */
	virtual LinePath* Clone() const;
	/**
	 * @brief 将直线路径沿一向量平移
	 * @param Vector& vector：平移方向向量
	 * @return 平移后的直线
	 */
	virtual LinePath* Translate(const Vector& vector);
	/**
	 * @brief 指定平面法向量，将直线沿线上每一个点的切线的垂线方向平移指定的距离
	 * @param Vector& normal：指定平面法向量
	 * @param double distance：平移方向的距离
	 * @param int& result：平移的结果。0表示平移成功
	 * @return 平移后的直线
	 */
	virtual LinePath* Translate(const Vector& normal, double distance, int& result);
	/**
	 * @brief 得到路径的长度
	 * @param 无
	 * @return 路径的长度
	 */
	virtual double GetLength();
	/**
	 * @brief 根据直线参数（长度）获取曲线上点的位置
	 * @param double param 直线参数
	 * @return 曲线上点的位置
	 */
	virtual Vector GetPosByParam(double param) const { return GetPosByLength(param); };
	/**
	 * @brief 根据路径的长度计算对应的位置坐标
	 * @param double length 路径的长度
	 * @return 对应的位置坐标
	 */
	virtual Vector GetPosByLength(double length) const;
	/**
	 * @brief 获取直线的id
	 * @param 无
	 * @return 直线的id
	 */
	virtual int GetId() const { return LINE_ID; }
	/**
	 * @brief 计算直线的可选参数
	 * @param 无
	 * @return 无
	 */
	virtual void CompletePathInfo();
	/**
	 * @brief 获取曲线参数的取值范围的集合
	 * @param 无
	 * @return 取值范围的集合
	 */
	virtual Set<double> GetRangeSet() { return Set<double>(0.0, GetLength()); }
	/**
	 * @brief 获取曲线参数的取值范围
	 * @param 无
	 * @return 曲线参数的取值范围
	 */
	virtual double GetRange() { return GetLength(); };
	/**
	 * @brief 将类的成员变量按照一定顺序存放到数组中
	 * @param double data[] 存放成员变量的数组
	 * @return 无
	 */
	virtual void GetMemberData(double data[]) const;
	/**
	 * @brief 获取直线起点切线方向
	 * @param 无
	 * @return 直线起点切线方向
	 */
	virtual const Vector& get_start_tangent() const { return m_direction; }
	/**
	 * @brief 获取直线终点切线方向
	 * @param 无
	 * @return 直线终点切线方向
	 */
	virtual const Vector& get_end_tangent() const { return m_direction; }
	/**
	 * @brief 得到直线路径的起点
	 * @param 无
	 * @return 直线路径的起点
	 */
	virtual const Vector& get_start_point() const { return m_start_point; }
	/**
	 * @brief 得到直线路径的终点
	 * @param 无
	 * @return 直线路径的终点
	 */
	virtual const Vector& get_end_point() const { return m_end_point; }
	/**
	 * @brief 设置起点坐标
	 * @param const Vector& point 新的起点坐标
	 * @param bool is_point_on_path 起点坐标是否在原来直线上
	 * @return 设置结果是否成功
	 */
	virtual bool SetStartPoint(const Vector& point, bool is_point_on_path = true);
	/**
	 * @brief 设置终点坐标
	 * @param const Vector& point 新的终点坐标
	 * @param bool is_point_on_path 终点坐标是否在原来直线上
	 * @return 设置结果是否成功
	 */
	virtual bool SetEndPoint(const Vector& point, bool is_point_on_path = true);
	/**
	 * @brief 获取线段所在的直线
	 * @param 无
	 * @return 线段所在的直线
	 */
	inline Line get_line() const { return Line(m_start_point, m_direction); }
	/**
	 * @brief 获取线段的方向矢量
	 * @param 无
	 * @return 线段的方向矢量
	 */
	inline const Vector& get_direction() const { return m_direction; }
	/**
	 * @brief 根据给定坐标计算对应的参数值
	 * @param 无
	 * @return 给定坐标对应的参数值
	 */
	virtual double CalcParamForPos(const Vector& pos);


	friend class PathIntersect;
	friend class CylinderSurface;
	friend class FlatSurface;
private:
	/**
	 * @brief 计算线段的方向向量
	 * @param 无
	 * @return 无
	 */
	inline void calc_direction();
	Vector m_start_point;	//起点坐标
	Vector m_end_point;		//终点坐标
	Vector m_direction;		//单位方向向量
	//线段参数，用P = S + t * k表示线段上所有的点，其中S表示起点坐标，k表示直线斜率，t表示线段范围。t=0时表示起点坐标，t的大小即为线段的长度
	double m_length;

	bool m_is_select_calc;		//表示可选参数是否已经计算
};
/**
 * @brief 根据直线的起点和终点计算斜率
 * @param 无
 * @return 无
 */
inline void LinePath::calc_direction() {
	Vector start_end(m_end_point - m_start_point);
	m_length = start_end.norm();
	//起点和终点不相等才能构成一条直线
	if(m_length > kZeroDouble) {
		m_direction = start_end / m_length;
	}
	else {
		//如果起点和终点重合，指定直线的方向向量为z轴方向
		m_direction = Vector(0, 0, 1);
		//直线的长度为零
		m_length = 0.0;
	}
	m_is_select_calc = true;
}
}
#endif /* PATH_LINE_H_ */
