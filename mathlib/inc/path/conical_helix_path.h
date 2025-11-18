/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file conical_helix_path.h
 * @author 陈晓颖
 * @date 2013-12-30
 * @brief 本头文件包含圆锥螺线类的声明
 * 圆锥螺线可以看作螺线和沿着圆锥轴运动的直线的的叠加运动
 */

#ifndef CONICAL_HELIX_PATH_H_
#define CONICAL_HELIX_PATH_H_

#include "path.h"
#include "math_common.h"
#include "spiral_path.h"

namespace mathlib {
/**
 * @brief 圆锥螺线路径类
 */
class ConicalHelixPath : public Path {
public:
	/**
	 * @brief 圆锥螺旋线类构造函数
	 * 当起点和终点相同时指定圆心坐标，构成圆锥螺旋线的圆弧为一个整圆
	 * @param Vector& start_point：起点坐标
	 * @param Vector& end_point：圆弧终点坐标
	 * @param Vector& center：圆弧圆心
	 * @param Vector& arc_normal：圆弧法向量
	 * @param Vector& axe：从螺旋的底面圆心指向顶面圆心的向量
	 * @param double rev：表示圆锥螺旋线的转数
	 * @return 无
	 */
	ConicalHelixPath(const Vector& start_point,
				     const Vector& end_point,
				     const Vector& center,
				     const Vector& arc_normal,
				     const Vector& axe,
				     double rev);
	/**
	 * @brief 圆锥螺旋线类构造函数
	 * 当起点和终点相同时指定圆心坐标，构成螺旋的圆弧为一个整圆
	 * @param Vector& start_point：起点坐标
	 * @param Vector& end_point：圆弧终点坐标
	 * @param Vector& center：圆弧圆心
	 * @param Vector& arc_normal：圆弧法向量
	 * @param Vector& axe：从螺旋的底面圆心指向顶面圆心的向量
	 * @param bool& is_success：构造函数是否成功的标志返回值
	 * @param double radius_increment_per_rev：每旋转一周半径的增减值
	 * @param double spiral_error：圆锥螺旋线允许的终点误差最大值
	 * @return 无
	 */
	ConicalHelixPath(const Vector& start_point,
			   	     const Vector& end_point,
			   	     const Vector& center,
			   	     const Vector& arc_normal,
			   	     double radius_increment_per_rev,
			   	     const Vector& axe,
			   	     bool& is_success,
			   	     double spiral_error = kZeroDouble);
	/**
	 * @brief 螺旋类析构函数
	 * @param 无
	 * @return 无
	 */
	virtual ~ConicalHelixPath();
	/**
	 * @brief 复制一个路径实例
	 * @param 无
	 * @return 无
	 */
	virtual ConicalHelixPath* Clone() const;
	/**
	 * @brief 将曲线沿一向量平移
	 * @param const Vector& vector：需要平移的向量
	 * @return 平移之后的路径
	 */
	virtual ConicalHelixPath* Translate(const Vector& vector);
	/**
	 * @brief 指定法向量，将圆锥螺旋线沿线上每一个点的切线的垂线方向平移指定的距离
	 * @param Vector& normal：指定平面法向量
	 * @param double distance：平移方向的距离
	 * @param int& result：平移的结果，0表示平移成功；-1表示平移失败
	 * @return 平移后的圆锥螺旋线
	 */
	virtual ConicalHelixPath* Translate(const Vector& normal, double distance, int& result);
	/**
	 * @brief 得到路径的长度
	 * @param 无
	 * @return 无
	 */
	virtual double GetLength();
	/**
	 * @brief 根据曲线参数（长度）获取曲线上点的位置
	 * @param double param：曲线的参数，圆锥螺旋线旋转的角度
	 * @return 无
	 */
	virtual Vector GetPosByParam(double param) const;
	/**
	 * @brief 根据路径的长度计算对应的位置坐标
	 * @param double length：输入的圆锥螺旋线的长度
	 * @return 无
	 */
	virtual Vector GetPosByLength(double length) const;
	/**
	 * @brief 获取曲线参数的取值范围的集合
	 * @param double length：输入的圆锥螺旋线的长度
	 * @return 无
	 */
	virtual Set<double> GetRangeSet();
	/**
	 * @brief 将类的成员变量按照一定顺序存放到数组中
	 * @param double data[]：用来接收类的成员变量的数组
	 * @return 无
	 */
	virtual void GetMemberData(double data[]) const;
	/**
	 * @brief 获取曲线参数的取值范围
	 * @param 无
	 * @return 无
	 */
	virtual double GetRange();
	/**
	 * @brief 获取曲线的id
	 * @param 无
	 * @return 曲线的id
	 */
	virtual int GetId() const { return CONICAL_HELIX_ID; };
	/**
	 * @brief 计算路径的可选参数
	 * @param 无
	 * @return 无
	 */
	virtual void CompletePathInfo();
	/**
	 * @brief 获取曲线起点切线方向
	 * @param 无
	 * @return 曲线起点切线方向
	 */
	virtual const Vector& get_start_tangent() const { return m_spiral_path->m_start_tangent; };
	/**
	 * @brief 获取曲线终点切线方向
	 * @param 无
	 * @return 曲线终点切线方向
	 */
	virtual const Vector& get_end_tangent() const { return m_spiral_path->m_end_tangent; };
	/**
	 * @brief 获取曲线路径的起点
	 * @param 无
	 * @return 曲线路径的起点
	 */
	virtual const Vector& get_start_point() const { return m_spiral_path->m_start_point; };
	/**
	 * @brief 获取曲线路径的终点
	 * @param 无
	 * @return 曲线路径的终点
	 */
	virtual const Vector& get_end_point() const { return m_end_point; };

	/**
	 * @brief 获取螺线旋转的法向量
	 * @param 无
	 * @return 螺线旋转的法向量
	 */
	inline const Vector& get_normal() {return m_spiral_path->get_normal();};
	/**
	 * @brief 设置起点坐标
	 * @param const Vector& point：新的起点坐标
	 * @param bool is_point_on_path：表示给定新的起点是否在原来的圆锥螺旋线上
	 * @return 无
	 */
	virtual bool SetStartPoint(const Vector& point, bool is_point_on_path = true);
	/**
	 * @brief 设置终点坐标
	 * @param const Vector& point：新的终点坐标
	 * @param bool is_point_on_path：表示给定新的终点是否在原来的圆锥螺旋线上
	 * @return 无
	 */
	virtual bool SetEndPoint(const Vector& point, bool is_point_on_path = true);
	/**
	 * @brief 根据给定坐标计算对应的参数值
	 * @param const Vector& pos 给定的点坐标
	 * @return 给定坐标对应的参数值
	 */
	virtual double CalcParamForPos(const Vector& pos) { return 0.0; };

private:
	/**
	 * @brief 空构造函数，用来在克隆实例时用，对成员变量不进行赋值
	 * @param 无
	 * @return 无
	 */
	ConicalHelixPath() {}
	/**
	 * @brief 根据起点，终点，半径计算其他的基本信息，如选择角度，起点和终点处的半径矢量和切线方向矢量
	 * @param const Vector& start_point 起点坐标
	 * @param const Vector& end_point 终点坐标
	 * @param const Vector& center 圆心坐标
	 * @param const Vector& arc_normal 圆弧旋转法向量
	 * double& end_radius 终点到圆心的半径
	 * @return 无
	 */
	void CalcBasicInfo(const Vector& start_point,
			   	     	 const Vector& end_point,
			   	     	 const Vector& center,
			   	     	 const Vector& arc_normal,
			   	     	 double& end_radius);
	//螺线基本参数信息
	SpiralPath* m_spiral_path;

	Vector m_end_point;			//终点坐标
	Vector m_axe_dir;			//螺旋轴的单位方向矢量
	double m_axe_length;		//螺旋轴的长度
	//每旋转1度，螺旋线直线轴上运行的距离
	double m_line_angle_ratio;

	//螺线可选参数信息
	double m_length;			//螺线弧长
	//标志螺线可选计算变量是否已经计算
	bool m_is_select_calc;
};
}

#endif /* CONICAL_HELIX_PATH_H_ */
