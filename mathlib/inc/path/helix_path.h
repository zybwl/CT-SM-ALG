/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file helix_path.h
 * @author 陈晓颖
 * @date 2013-12-24
 * @brief 本头文件包含螺旋线路径类的声明
 * 螺旋路径是由一个螺旋线和沿一个螺旋线方向的运动叠加组成的。
 * lizhe:螺旋路径是由一个圆弧和沿一个螺旋线方向的运动叠加组成的。
 * 螺旋线的参数是螺旋线的张角
 */

#ifndef HELIX_PATH_H_
#define HELIX_PATH_H_

#include "path.h"
#include "arc_path.h"
#include "math_common.h"

namespace mathlib {
class Vector;
/**
 * @brief 螺旋线路径类
 */
class HelixPath : public Path {
public:
	/**
	 * @brief 螺旋类构造函数
	 * 当起点和终点相同时指定圆心坐标，构成螺旋的圆弧为一个整圆
	 * @param Vector& start_point 起点坐标
	 * @param Vector& end_point 圆弧终点坐标
	 * @param Vector& center 圆弧圆心
	 * @param Vector& arc_normal 圆弧法向量
	 * @param Vector& axe 从螺旋的底面圆心指向顶面圆心的向量
	 * @param bool& is_success 构造函数是否成功的标志返回值
	 * @param double rev 表示螺旋线的转数
	 * @return 无
	 */
	HelixPath(const Vector& start_point,
			  const Vector& end_point,
			  const Vector& center,
			  const Vector& arc_normal,
			  const Vector& axe_dir,
			  bool& is_success,
			  double rev = 0,
			  double arc_error = kZeroDouble);
	/**
	 * @brief 螺旋类构造函数
	 * 当起点和终点相同时指定圆心坐标，构成螺旋的圆弧为一个整圆
	 * @param Vector& start_point 起点坐标
	 * @param Vector& end_point 圆弧终点坐标
	 * @param double radius 圆弧的半径
	 * @param Vector& arc_normal 圆弧法向量
	 * @param Vector& axe 从螺旋的底面圆心指向顶面圆心的向量
	 * @param bool& is_success 构造函数是否成功的标志返回值
	 * @param double rev 表示螺旋线的转数
	 * @return 无
	 */
	HelixPath(const Vector& start_point,
			  const Vector& end_point,
			  double radius,
			  const Vector& arc_normal,
			  const Vector& axe_dir,
			  bool& is_success,
			  double rev = 0,
			  double arc_error = kZeroDouble);
	/**
	 * @brief 螺旋类析构函数
	 * @param 无
	 * @return 无
	 */
	~HelixPath();
	/**
	 * @brief 复制一个路径实例
	 * @param 无
	 * @return 复制后的路径对象
	 */
	virtual HelixPath* Clone() const;
	/**
	 * @brief 将螺旋线沿一向量平移
	 * @param const Vector& vector 需要平移的向量
	 * @return 平移之后的路径
	 */
	virtual HelixPath* Translate(const Vector& vector);
	/**
	 * @brief 指定法向量，将螺旋线沿线上每一个点的切线的垂线方向平移指定的距离
	 * @param Vector& normal 指定平面法向量
	 * @param double distance 平移方向的距离
	 * @param int& result 平移的结果，0表示平移成功；-1表示平移失败
	 * @return 平移后的螺旋线
	 */
	virtual HelixPath* Translate(const Vector& normal, double distance, int& result);
	/**
	 * @brief 得到路径的长度
	 * @param 无
	 * @return 路径的长度
	 */
	virtual double GetLength();
	/**
	 * @brief 根据螺旋线参数（长度）获取螺旋线上点的位置
	 * @param double param 螺旋线的参数，螺线的旋转角度
	 * @return 对应螺旋线上点的位置
	 */
	virtual Vector GetPosByParam(double param) const;
	/**
	 * @brief 根据路径的长度计算对应的位置坐标
	 * @param double length 输入的螺旋线的长度
	 * @return 对应的位置坐标
	 */
	virtual Vector GetPosByLength(double length) const;
	/**
	 * @brief 将类的成员变量按照一定顺序存放到数组中
	 * @param double data[] 用来接收类的成员变量的数组
	 * @return 无
	 */
	virtual void GetMemberData(double data[]) const;
	/**
	 * @brief 获取螺旋线参数的取值范围的集合
	 * @param 无
	 * @return 螺旋线参数的取值范围的集合
	 */
	virtual Set<double> GetRangeSet() { return Set<double>(0.0, m_angle); };
	/**
	 * @brief 获取螺旋线参数的取值范围
	 * @param 无
	 * @return 螺旋线参数的取值范围
	 */
	virtual double GetRange() { return m_angle; };
	/**
	 * @brief 获取螺旋线的id
	 * @param 无
	 * @return 螺旋线的id
	 */
	virtual int GetId() const { return HELIX_ID; };
	/**
	 * @brief 计算路径的可选参数
	 * @param 无
	 * @return 无
	 */
	virtual void CompletePathInfo();
	/**
	 * @brief 获取螺旋线起点切线方向
	 * @param 无
	 * @return 螺旋线起点切线方向
	 */
	virtual const Vector& get_start_tangent() const { return m_start_tangent; };
	/**
	 * @brief 获取螺旋线终点切线方向
	 * @param 无
	 * @return 螺旋线终点切线方向
	 */
	virtual const Vector& get_end_tangent() const { return m_end_tangent; };
	/**
	 * @brief 得到螺旋线路径的起点
	 * @param 无
	 * @return 螺旋线路径的起点
	 */
	virtual const Vector& get_start_point() const { return m_start_point; };
	/**
	 * @brief 得到螺旋线路径的终点
	 * @param 无
	 * @return 螺旋线路径的终点
	 */
	virtual const Vector& get_end_point() const { return m_end_point; };
	/**
	 * @brief 得到螺旋线轴的方向向量
	 * @param 无
	 * @return 螺旋线轴的方向向量
	 */
	virtual const Vector& get_axe_dir() {return m_axe_dir;};
	/**
	 * @brief 螺旋线可视为一个圆弧运动和一条直线运动的叠加，得到其中的圆弧路径
	 * @param 无
	 * @return 螺旋线中的圆弧路径
	 */
	virtual const double get_line_angle_ratio() {return m_line_angle_ratio;};
	/**
	 * @brief 获取螺旋线起点的圆心
	 * @param 无
	 * @return 螺旋线起点的圆心
	 */
	inline const Vector& get_center() {return m_center;};
	/**
	 * @brief 获取螺旋线轴的长度
	 * @param 无
	 * @return 螺旋线轴的长度
	 */
	inline const double get_axe_length() {return m_axe_length;};
	/**
	 * @brief 获取螺旋线旋转的角度
	 * @param 无
	 * @return 螺旋线旋转的角度
	 */
	inline const double get_angle() {return m_angle;};
	/**
	 * @brief 获取螺旋线旋转的角度
	 * @param 无
	 * @return 螺旋线旋转的角度
	 */
	inline const Vector& get_normal() {return m_normal;};
	/**
	 * @brief 获取螺旋线旋转的角度
	 * @param 无
	 * @return 螺旋线旋转的角度
	 */
	virtual const double get_radius() {return m_radius;};
	/**
	 * @brief 获取螺旋线起点的法向量
	 * @param 无
	 * @return 螺旋线起点的法向量
	 */
	virtual const Vector& get_start_radius_dir() {return m_start_radius_dir;};
	/**
	 * @brief 获取螺旋线终点的法向量
	 * @param 无
	 * @return 螺旋线终点的法向量
	 */
	virtual const Vector& get_end_radius_dir() {return m_end_radius_dir;};
	/**
	 * @brief 设置起点坐标
	 * @param const Vector& point 新的起点坐标
	 * @param bool is_point_on_path 表示给定新的起点是否在原来的螺旋线上
	 * @return 设置结果是否成功
	 */
	virtual bool SetStartPoint(const Vector& point, bool is_point_on_path = true);
	/**
	 * @brief 设置终点坐标
	 * @param const Vector& point 新的终点坐标
	 * @param bool is_point_on_path 表示给定新的终点是否在原来的螺旋线上
	 * @return 设置结果是否成功
	 */
	virtual bool SetEndPoint(const Vector& point, bool is_point_on_path = true);
	/**
	 * @brief 根据给定坐标计算对应的参数值
	 * @param const Vector& pos 给定终点坐标
	 * @return 给定坐标计算对应的参数值
	 */
	virtual double CalcParamForPos(const Vector& pos) {return 0.0;};


	friend class PathIntersect;
	friend class CylinderSurface;
	friend class FlatSurface;
private:
	//空构造函数，用来在克隆实例时用，对成员变量不进行赋值
	HelixPath() {}
	/**
	 * @brief 根据起点，终点，半径计算其他的基本信息，如选择角度，起点和终点处的半径矢量和切线方向矢量
	 * @param double rev 螺旋线旋转的圈数
	 * @param const Vector& axe_dir 螺旋线轴的方向
	 * @return 无
	 */
	void CalcBasicInfo(double rev, const Vector& axe_dir);
	//螺旋线基本参数信息
	Vector m_start_point;	//螺旋线起点
	Vector m_end_point;		//螺旋线终点
	Vector m_center;		//圆心坐标
	Vector m_normal;		//螺旋线法向量，有顺时针和逆时针之分
	double m_radius;		//螺旋线半径
	//螺旋线其他必选参数信息
	double m_angle;				//旋转角度
	Vector m_start_radius_dir;	//螺旋线圆心指向起点的单位方向矢量
	Vector m_end_radius_dir;	//螺旋线圆心指向终点的单位方向矢量
	Vector m_start_tangent;		//螺旋线起点切线方向单位矢量，指向螺旋线旋转方向
	Vector m_end_tangent;		//螺旋线终点切线方向单位矢量，指向螺旋线旋转方向
	Vector m_axe_dir;			//螺旋轴的单位方向矢量
	double m_axe_length;		//螺旋轴的长度
	//表示螺旋线的底面法向量与轴向方向的乘积
	double m_axe_normal_product;
	//每旋转1度，螺旋线直线轴上运行的距离
	double m_line_angle_ratio;

	//螺旋线的总长度
	double m_length;
	//标志螺旋线可选计算变量是否已经计算
	bool m_is_select_calc;
	double m_arc_err;
};
}

#endif /* HELIX_PATH_H_ */
