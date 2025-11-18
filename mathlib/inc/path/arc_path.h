/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file path_arc.h
 * @author 陈晓颖
 * @date 2013-9-24
 * @brief 本头文件包含圆弧路径类的声明
 */

#ifndef PATH_ARC_H_
#define PATH_ARC_H_

#include "path.h"
#include "circle.h"
#include "math_common.h"

namespace mathlib {
/**
 * @brief 圆弧路径类，表示由起点和终点限制的圆弧
 */
class ArcPath : public Path {
public:
	/**
	 * @brief 圆弧类构造函数
	 * 当起点和终点相同时指定圆心坐标，圆弧为一个整圆
	 * @param Vector& start_point：起点坐标
	 * @param Vector& end_point：圆弧终点坐标
	 * @param Vector& center：圆弧圆心
	 * @param Vector& normal：圆弧法向量
	 * @param bool& is_success：构造函数是否成功的标志返回值
	 * @param bool is_full_circle：是否圆弧是一个整圆
	 * @param double arc_error：圆弧起点和终点到圆心的距离允许误差
	 * @return 圆弧路径指针
	 */
	ArcPath(const Vector& start_point, const Vector& end_point, const Vector& center, const Vector& normal, bool& is_success, bool is_full_circle, double arc_error = kZeroDouble);
	/**
	 * @brief 圆弧类构造函数
	 * 当起点和终点相同时指定半径，圆弧的弧度为零
	 * @param Vector& start_point：圆弧起点坐标
	 * @param Vector& end_point：圆弧终点坐标
	 * @param double radius：圆弧半径
	 * @param Vector& normal：圆弧法向量
	 * @param bool& is_success：构造函数是否成功的标志返回值
	 * @return 圆弧路径指针
	 */
	ArcPath(const Vector& start_point, const Vector& end_point, double radius, const Vector& normal, bool& is_success, double radius_error = kZeroDouble);
	/**
	 * @brief 圆弧路径构造函数
	 * 如果起点和终点方向重合，圆弧设定为零度圆弧
	 * @param Vector& start_point：起点坐标
	 * @param Vector& end_point：圆弧终点坐标
	 * @param Vector& center：圆弧圆心
	 * @param Vector& normal：圆弧法向量
	 * @param double radius：圆弧半径
	 * @param bool is_full_circle：当起点和终点重合时，true表示为一个整圆；false表示为零度圆弧
	 * @return 圆弧路径指针
	 */
	ArcPath(const Vector& start_point, const Vector& end_point, const Vector& center, const Vector& normal, double radius, bool is_full_circle = false);
	/**
	 * @brief 圆弧路径构造函数
	 * 如果起点和终点方向重合，圆弧设定为零度圆弧
	 * @param Vector& start_point：起点坐标
	 * @param Vector& end_point：圆弧终点坐标
	 * @param Vector& center：圆弧圆心
	 * @param Vector& normal：圆弧法向量
	 * @param double radius：圆弧半径
	 * @param double angle：圆弧旋转的角度
	 * @return 圆弧路径指针
	 */
	ArcPath(const Vector& start_point, const Vector& end_point, const Vector& center, const Vector& normal, double radius, double angle);
	/**
	 * @brief 圆弧路径构造函数
	 * @param Vector& start_point：起点坐标
	 * @param Vector& end_point：圆弧终点坐标
	 * @param Vector& middle_point：中间点，在圆弧起点和终点上的一点
	 * @return 圆弧路径指针
	 */
	ArcPath(const Vector& start_point, const Vector& end_point, const Vector& middle_point, bool& is_success);
	/**
	 * @brief 圆弧路径类析构函数
	 * @param 无
	 * @return 无
	 */
	virtual ~ArcPath() {};
	/**
	 * @brief 复制一个路径实例
	 * @param 无
	 * @return 路径实例
	 */
	virtual ArcPath* Clone() const;
	/**
	 * @brief 将圆弧沿一向量平移
	 * @param Vector& vector：平移方向向量
	 * @return 平移后的圆弧
	 */
	virtual ArcPath* Translate(const Vector& vector);
	/**
	 * @brief 指定法向量，将圆弧沿线上每一个点的切线的垂线方向平移指定的距离
	 * @param Vector& normal：指定平面法向量
	 * @param double distance：平移方向的距离
	 * @param int& result：平移的结果，0表示平移成功；-1表示平移失败
	 * @return 平移后的圆弧
	 */
	virtual ArcPath* Translate(const Vector& normal, double distance, int& result);
	/**
	 * @brief 获取圆弧的id
	 * @param 无
	 * @return 圆弧的id
	 */
	virtual int GetId() const { return ARC_ID; }
	/**
	 * @brief 计算圆弧的可选参数
	 * @param 无
	 * @return 无
	 */
	virtual void CompletePathInfo();
	/**
	 * @brief 根据曲线参数（长度）获取曲线上点的位置
	 * @param double param 曲线参数
	 * @return 曲线参数对应的位置坐标
	 */
	virtual Vector GetPosByParam(double param) const;
	/**
	 * @brief 根据路径的长度计算对应的位置坐标
	 * @param double length 路径长度
	 * @return 路径长度对应的坐标位置
	 */
	virtual Vector GetPosByLength(double length) const;
	/**
	 * @brief 获得圆弧参数的取值范围
	 * @param 无
	 * @return 圆弧参数的取值范围
	 */
	virtual double GetRange() { return m_param; };
	/**
	 * @brief 获取圆弧起点切线方向
	 * @param 无
	 * @return 圆弧起点切线方向
	 */
	virtual const Vector& get_start_tangent() const { return m_start_tangent; }
	/**
	 * @brief 获取圆弧终点切线方向
	 * @param 无
	 * @return 圆弧终点切线方向
	 */
	virtual const Vector& get_end_tangent() const { return m_end_tangent; }
	/**
	 * @brief 获取圆弧起点坐标
	 * @param 无
	 * @return 圆弧起点坐标
	 */
	virtual const Vector& get_start_point() const { return m_start_point; }
	/**
	 * @brief 获取圆弧终点坐标
	 * @param 无
	 * @return 圆弧终点坐标
	 */
	virtual const Vector& get_end_point() const { return m_end_point; }
	/**
	 * @brief 设置起点坐标
	 * @param 无
	 * @return 设置结果是否成功
	 */
	virtual bool SetStartPoint(const Vector& point, bool is_point_on_path = true);
	/**
	 * @brief 设置终点坐标
	 * @param 无
	 * @return 设置结果是否成功
	 */
	virtual bool SetEndPoint(const Vector& point, bool is_point_on_path = true);
	/**
	 * @brief 得到路径的长度
	 * @param 无
	 * @return 无
	 */
	virtual double GetLength();
	/**
	 * @brief 给定张角余弦值，获得圆弧参数值，一般会得到两个参数值，考虑theta大于和小于180的情况
	 * @param double cos_theta 张角余弦值
	 * @param double param[] 张角对应的圆弧参数值
	 * @return 对应圆弧参数的个数
	 */
	static int GetParamByCos(double cos_theta, double param[]);
	/**
	 * @brief 给定张角的正弦值和余弦值，获得圆弧的参数值，得到唯一的参数值
	 * @param double cos_theta 张角余弦值
	 * @param double sin_theta 张角正弦值
	 * @return 正弦和余弦对应的参数值
	 */
	static double GetParam(double cos_theta, double sin_theta);
	/**
	 * @brief 给定张角的正弦值，得到圆弧参数
	 * @param double sin_theta 张角正弦值
	 * @param double param[] 张角正弦值对应的参数
	 * @return 对应圆弧参数的个数
	 */
	static int GetParamBySin(double sin_theta, double param[]);
	/**
	 * @brief 根据参数计算对应的旋转角度
	 * @param double param 圆弧参数
	 * @param double& angle 圆弧参数对应的张角
	 * @return 计算结果，0表示成功，-1表示失败
	 */
	static int GetAngleByParam(double param, double& angle);
	/**
	 * @brief 获取曲线参数的取值范围的集合
	 * @param 无
	 * @return 曲线参数的取值范围的集合
	 */
	virtual Set<double> GetRangeSet() { return Set<double>(0.0, m_param); }
	/**
	 * @brief 将类的成员变量按照一定顺序存放到数组中
	 * @param double data[] 用来存放类的成员变量的数组
	 * @return 无
	 */
	virtual void GetMemberData(double data[]) const;
	/**
	 * @brief 获取圆弧的张角大小
	 * @param 无
	 * @return 圆弧的张角大小
	 */
	inline double get_angle();
	/**
	 * @brief 获取圆弧的法向量
	 * @param 无
	 * @return 圆弧的法向量
	 */
	inline const Vector& get_normal() const { return m_normal; };
	/**
	 * @brief 获取圆弧的圆心
	 * @param 无
	 * @return 圆弧的圆心
	 */
	inline const Vector& get_center() const { return m_center; };
	/**
	 * @brief 获取圆弧的半径
	 * @param 无
	 * @return 圆弧的半径
	 */
	inline double get_radius() const { return m_radius; };
	/**
	 * @brief 设置圆弧的张角
	 * @param double angle：设置的张角值的大小
	 * @return 无
	 */
	inline void SetAngle(double angle);
	/**
	 * @brief 根据角度计算圆弧对应的位置
	 * @param double angle 给定的角度
	 * @return 角度对应的圆弧上点的位置
	 */
	inline Vector get_pos_by_angle(double angle);
	/**
	 * @brief 根据给定坐标计算对应的参数值，要求给定坐标必须在圆弧所在的圆上，否则返回的结果为错误结果
	 * @param @param const Vector& pos：给定坐标值
	 * @return 给定坐标在圆弧上的参数值
	 */
	virtual double CalcParamForPos(const Vector& pos);

	friend class PathIntersect;
	friend class CylinderSurface;
	friend class FlatSurface;
private:
	/**
	 * @brief 根据圆心，半径，法向量计算起点和终点的半径以及切线方向单位矢量，和张角余弦参数
	 * @param Vector& start_point：起点坐标
	 * @param Vector& end_point：终点坐标
	 * @param Vector& center：圆心坐标
	 * @param Vector& normal：法向量
	 * @param double radius：圆弧半径
	 * @param bool is_a_circle：在起点和终点相同时判断圆弧是整圆还是零度圆弧
	 * @return 无
	 */
	void ComputeRequiredParam(const Vector& start_point, const Vector& end_point, const Vector& center, const Vector& normal, double radius, bool is_a_circle);

	//圆弧基本参数信息
	Vector m_start_point;	//圆弧起点
	Vector m_end_point;		//圆弧终点
	Vector m_center;		//圆心坐标
	Vector m_normal;		//圆弧法向量，有顺时针和逆时针之分
	double m_radius;		//圆弧半径
	//圆弧其他必选参数信息
	double m_param;				//张角的增函数，圆弧张角小于180度时取值为-cos(theta),张角大于180度时取值为2+cos(theta)
	Vector m_start_radius_dir;	//圆弧圆心指向起点的单位方向矢量
	Vector m_end_radius_dir;	//圆弧圆心指向终点的单位方向矢量
	Vector m_start_tangent;		//圆弧起点切线方向单位矢量，指向圆弧旋转方向
	Vector m_end_tangent;		//圆弧终点切线方向单位矢量，指向圆弧旋转方向

	//圆弧可选参数信息
	double m_angle;				//圆弧张角
	double m_length;			//圆弧弧长

	//标志圆弧可选计算变量是否已经计算
	bool m_is_select_calc;
};
inline double ArcPath::get_angle() {
	if(!m_is_select_calc) {
		CompletePathInfo();
	}
	return m_angle;
}
inline void ArcPath::SetAngle(double angle) {
	m_angle = angle;
	m_length = angle * m_radius;
	m_is_select_calc = true;
}
inline Vector ArcPath::get_pos_by_angle(double angle) {
	double cos_angle = cos(angle);
	double sin_angle;
	if(angle < PI) {
		sin_angle = sqrt(1.0 - cos_angle * cos_angle);
	}
	else {
		sin_angle = -sqrt(1.0 - cos_angle * cos_angle);
	}

	Vector pos(m_center + m_start_tangent * (m_radius * cos_angle) + m_end_tangent * (m_radius * sin_angle));
	return pos;
}
}
#endif /* PATH_ARC_H_ */
