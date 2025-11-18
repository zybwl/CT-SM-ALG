/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file spiral.h
 * @author 陈晓颖
 * @date 2013-12-24
 * @brief 本头文件包含螺线路径类的声明
 * 螺线是指在一个平面内，随着旋转角度的增加，半径按照比例增加或者减小的螺线线
 * 螺线的参数为螺线的张角
 */
#ifndef SPIRAL_PATH_H_
#define SPIRAL_PATH_H_

#include "path.h"
#include "math_common.h"

namespace mathlib {
/**
 * @brief 螺线路径类
 */
class SpiralPath : public Path {
public:
	/**
	 * @brief 螺线类构造函数
	 * 当起点和终点相同时指定圆心坐标，构成螺线的圆弧为一个整圆
	 * @param Vector& start_point 起点坐标
	 * @param Vector& end_point 圆弧终点坐标
	 * @param Vector& center 圆弧圆心
	 * @param Vector& normal 圆弧法向量
	 * @param double rev 表示螺线的转数
	 * @return 无
	 */
	SpiralPath(const Vector& start_point,
			   const Vector& end_point,
			   const Vector& center,
			   const Vector& arc_normal,
			   double rev);
	/**
	 * @brief 螺线类构造函数
	 * 当起点和终点相同时指定圆心坐标，构成螺线的圆弧为一个整圆
	 * @param Vector& start_point 起点坐标
	 * @param Vector& end_point 圆弧终点坐标
	 * @param Vector& center 圆弧圆心
	 * @param Vector& normal 圆弧法向量
	 * @param bool& is_success 构造函数是否成功的标志返回值
	 * @param double radius_increment_per_rev 每旋转一周半径的增减值
	 * @param double spiral_error 圆锥螺线线允许的终点误差最大值
	 * @return 无
	 */
	SpiralPath(const Vector& start_point,
			   const Vector& end_point,
			   const Vector& center,
			   const Vector& arc_normal,
			   double radius_increment_per_rev,
			   bool& is_success,
			   double spiral_error = 0.0);
	/**
	 * @brief 析构函数
	 * @param 无
	 * @return 无
	 */
	virtual ~SpiralPath() {};
	/**
	 * @brief 复制一个路径实例
	 * @param 无
	 * @return 复制的新的路径实例
	 */
	virtual SpiralPath* Clone() const;
	/**
	 * @brief 将螺线沿一向量平移
	 * @param const Vector& vector 需要平移的向量
	 * @return 平移之后的路径
	 */
	virtual SpiralPath* Translate(const Vector& vector);
	/**
	 * @brief 指定法向量，将螺线沿线上每一个点的切线的垂线方向平移指定的距离
	 * @param Vector& normal 指定平面法向量
	 * @param double distance 平移方向的距离
	 * @param int& result 平移的结果，0表示平移成功；-1表示平移失败
	 * @return 平移后的螺线
	 */
	virtual SpiralPath* Translate(const Vector& normal, double distance, int& result);
	/**
	 * @brief 得到路径的长度
	 * @param 无
	 * @return 路径的长度
	 */
	virtual double GetLength();
	/**
	 * @brief 根据螺线参数（长度）获取螺线上点的位置
	 * @param double param 螺线的参数，螺线旋转的角度
	 * @return 螺线上点的位置
	 */
	virtual Vector GetPosByParam(double param) const;
	/**
	 * @brief 根据路径的长度计算对应的位置坐标
	 * @param double length 输入的螺线的长度
	 * @return 对应的位置坐标
	 */
	virtual Vector GetPosByLength(double length) const;
	/**
	 * @brief 将类的成员变量按照一定顺序存放到数组中
	 * @param double data[] 用来接收类的成员变量的数组
	 * @return 无
	 */
	void GetMemberData(double data[]) const;

	virtual Set<double> GetRangeSet() { return Set<double>(0.0, m_angle); };
	//获取螺线参数的取值范围
	virtual double GetRange() { return m_angle; };
	//获取螺线的id
	virtual int GetId() const { return SPIRAL_ID; };
	/**
	 * @brief 计算路径的可选参数
	 * @param 无
	 * @return 无
	 */
	virtual void CompletePathInfo();
	/**
	 * @brief 获取螺线起点切线方向
	 * @param 无
	 * @return 螺线起点切线方向
	 */
	virtual const Vector& get_start_tangent() const { return m_start_tangent; };
	/**
	 * @brief 获取螺线终点切线方向
	 * @param 无
	 * @return 螺线终点切线方向
	 */
	virtual const Vector& get_end_tangent() const { return m_end_tangent; };
	/**
	 * @brief 获取螺线路径的起点
	 * @param 无
	 * @return 螺线路径的起点
	 */
	virtual const Vector& get_start_point() const { return m_start_point; };
	/**
	 * @brief 获取螺线路径的终点
	 * @param 无
	 * @return 螺线路径的终点
	 */
	virtual const Vector& get_end_point() const { return m_end_point; };
	/**
	 * @brief 获取螺线起点的圆心
	 * @param 无
	 * @return 螺线起点的圆心
	 */
	inline const Vector& get_center() {return m_center;};
	/**
	 * @brief 获取螺线旋转的角度
	 * @param 无
	 * @return 螺线旋转的角度
	 */
	inline const double get_angle() {return m_angle;};
	/**
	 * @brief 获取螺线旋转的法向量
	 * @param 无
	 * @return 螺线旋转的法向量
	 */
	inline const Vector& get_normal() {return m_normal;};
	/**
	 * @brief 获取螺线旋转的角度
	 * @param 无
	 * @return 螺线旋转的角度
	 */
	virtual const double get_radius() {return m_radius;};
	/**
	 * @brief 获取螺线起点的法向量
	 * @param 无
	 * @return 螺线起点的法向量
	 */
	virtual const Vector& get_start_radius_dir() {return m_start_radius_dir;};
	/**
	 * @brief 获取螺线终点的法向量
	 * @param 无
	 * @return 螺线终点的法向量
	 */
	virtual const Vector& get_end_radius_dir() {return m_end_radius_dir;};
	/**
	 * @brief 获取螺线每旋转一周半径的增减量
	 * @param 无
	 * @return 螺线每旋转一周半径的增减量
	 */
	virtual const double get_radius_angle_ratio() {return m_radius_angle_ratio;};
	/**
	 * @brief 设置起点坐标
	 * @param const Vector& point 新的起点坐标
	 * @param bool is_point_on_path 表示给定新的起点是否在原来的螺线上
	 * @return 设置结果是否成功
	 */
	virtual bool SetStartPoint(const Vector& point, bool is_point_on_path = true);
	/**
	 * @brief 设置终点坐标
	 * @param const Vector& point 新的终点坐标
	 * @param bool is_point_on_path 表示给定新的终点是否在原来的螺线上
	 * @return 设置结果是否成功
	 */
	virtual bool SetEndPoint(const Vector& point, bool is_point_on_path = true);
	/**
	 * @brief 根据给定坐标计算对应的参数值
	 * @param const Vector& point 给定坐标
	 * @param bool is_point_on_path 表示给定新的终点是否在原来的螺线上
	 * @return 对应的参数值
	 */
	virtual double CalcParamForPos(const Vector& pos) { return 0.0; };

	friend class PathIntersect;
	friend class CylinderSurface;
	friend class FlatSurface;
	friend class ConicalHelixPath;
private:
	/**
	 * @brief 空构造函数，用来在克隆实例时用，对成员变量不进行赋值
	 * @param 无
	 * @return 无
	 */
	SpiralPath() {}
	/**
	 * @brief 根据起点，终点，圆心以及法向量计算螺线的半径，张角，起点和终点切向以及半径方向的向量
	 * @param Vector& start_point 起点坐标
	 * @param Vector& end_point 圆弧终点坐标
	 * @param Vector& center 圆弧圆心
	 * @param Vector& arc_normal 圆弧法向量
	 * @return 无
	 */
	bool CalcBasicInfo(const Vector& start_point,
			   	     	 const Vector& end_point,
			   	     	 const Vector& center,
			   	     	 const Vector& arc_normal,
			   	     	 double& end_radius);
	//螺线基本参数信息
	Vector m_start_point;	//螺线起点
	Vector m_end_point;		//螺线终点
	Vector m_center;		//圆心坐标
	Vector m_normal;		//螺线法向量，有顺时针和逆时针之分
	double m_radius;		//螺线半径
	double m_angle;			//螺线张角
	//螺线其他必选参数信息
	Vector m_start_radius_dir;	//螺线圆心指向起点的单位方向矢量
	Vector m_end_radius_dir;	//螺线圆心指向终点的单位方向矢量
	Vector m_start_tangent;		//螺线起点切线方向单位矢量，指向螺线旋转方向
	Vector m_end_tangent;		//螺线终点切线方向单位矢量，指向螺线旋转方向
	//每转一度半径的增减值
	double m_radius_angle_ratio;

	//螺线可选参数信息
	double m_length;			//螺线弧长
	//标志螺线可选计算变量是否已经计算
	bool m_is_select_calc;
};
}


#endif /* SPIRAL_PATH_H_ */
