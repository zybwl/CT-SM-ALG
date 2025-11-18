/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file b_spline_path.h
 * @author LiKangNing
 * @date 2017-1-134
 * @brief 本头文件包含B样条路径类的声明
 */
#ifndef B_SPLINE_PATH_H_
#define B_SPLINE_PATH_H_

#include "math_common.h"
#include "path.h"

namespace mathlib {
/**
 * @brief B样条路径类，表示参数值为[0,1]的B样条
 */
class BSplinePath : public Path {
public:
	/**
	 * @brief B样条路径类构造函数
	 * @param int p:B样条的次数，目前只支持三次B样条
	 * @param int n：控制点的个数减1
	 * @param double* knot_vector：节点矢量
	 * @param Vector* control_point：控制点矢量
	 * @return 无
	 */
	BSplinePath(int p,int n,double* knot_vector,Vector* control_point);

	/**
	 * @brief 析构函数
	 * @param 无
	 * @return 无
	 */
	virtual ~BSplinePath();

	/**
	 * @brief 复制一个路径实例
	 * @param 无
	 * @return 路径实例
	 */
	virtual BSplinePath* Clone() const;

	/**
	 * @brief 将B样条路径沿一向量平移
	 * @param Vector& vector：平移方向向量
	 * @return 平移后的B样条
	 */
	virtual BSplinePath* Translate(const Vector& vector);

	/**
	 * @brief 指定平面法向量，将直线沿线上每一个点的切线的垂线方向平移指定的距离。B样条不支持此功能
	 * @param Vector& normal：指定平面法向量
	 * @param double distance：平移方向的距离
	 * @param int& result：平移的结果。0表示平移成功
	 * @return 平移后的B样条
	 */
	virtual BSplinePath* Translate(const Vector& normal, double distance, int& result);

	/**
	 * @brief 得到路径的长度
	 * @param 无
	 * @return 路径的长度
	 */
	virtual double GetLength();

	/**
	 * @brief 根据B样条参数u获取曲线上点的位置
	 * @param double param B样条参数
	 * @return 曲线上点的位置
	 */
	virtual Vector GetPosByParam(double param) const;

	/**
	 * @brief 根据路径的长度计算对应的位置坐标。B样条目前不支持此功能
	 * @param double length 路径的长度
	 * @return 对应的位置坐标
	 */
	virtual Vector GetPosByLength(double length) const;

	/**
	 * @brief 获取B样条的id
	 * @param 无
	 * @return B样条的id
	 */
	virtual int GetId() const { return B_SPLINE_ID; }

	/**
	 * @brief 计算B样条的可选参数
	 * @param 无
	 * @return 无
	 */
	virtual void CompletePathInfo();

	/**
	 * @brief 获取曲线参数的取值范围的集合。B样条目前不支持此功能
	 * @param 无
	 * @return 取值范围的集合
	 */
	virtual Set<double> GetRangeSet() { return Set<double>(0.0, 1.0); }

	/**
	 * @brief 获取曲线参数的取值范围。B样条目前不支持此功能
	 * @param 无
	 * @return 曲线参数的取值范围
	 */
	virtual double GetRange() { return 1.0; }

	/**
	 * @brief 将类的成员变量按照一定顺序存放到数组中。B样条目前不支持此功能
	 * @param double data[] 存放成员变量的数组
	 * @return 无
	 */
	virtual void GetMemberData(double data[]) const;

	/**
	 * @brief 获取B样条起点切线方向
	 * @param 无
	 * @return B样条起点切线方向
	 */
	virtual const Vector& get_start_tangent() const;

	/**
	 * @brief 获取B样条终点切线方向
	 * @param 无
	 * @return B样条终点切线方向
	 */
	virtual const Vector& get_end_tangent() const;

	/**
	 * @brief 得到B样条路径的起点
	 * @param 无
	 * @return B样条路径的起点
	 */
	virtual const Vector& get_start_point() const { return m_control_point[0]; }

	/**
	 * @brief 得到B样条路径的终点
	 * @param 无
	 * @return B样条路径的终点
	 */
	virtual const Vector& get_end_point() const { return m_control_point[m_n]; }

	/**
	 * @brief 设置起点坐标。B样条目前不支持此功能
	 * @param const Vector& point 新的起点坐标
	 * @param bool is_point_on_path 起点坐标是否在原来曲线上
	 * @return 设置结果是否成功
	 */
	virtual bool SetStartPoint(const Vector& point, bool is_point_on_path = true);

	/**
	 * @brief 设置终点坐标。B样条目前不支持此功能
	 * @param const Vector& point 新的终点坐标
	 * @param bool is_point_on_path 终点坐标是否在原来曲线上
	 * @return 设置结果是否成功
	 */
	virtual bool SetEndPoint(const Vector& point, bool is_point_on_path = true);

	/**
	 * @brief 根据给定坐标计算对应的参数值。B样条目前不支持此功能
	 * @param 无
	 * @return 给定坐标对应的参数值
	 */
	virtual double CalcParamForPos(const Vector& pos);

	friend class PathIntersect;
	friend class CylinderSurface;
	friend class FlatSurface;
private:

	/**
	 *@brief    二分法确定参数u所在节点区间的下标i
	 *@param    double u:B样条参数
	 *@param    int n：B样条控制点个数为n+1
	 *@param    int p：B样条次数
	 *@param    double* knot_vector：B样条节点向量
	 *@return   参数u所在节点区间的下标
	 */
	int FindSpan(double u,int n,int p,double* knot_vector) const;

	/**
	 *@brief    计算B样条参数，减轻下位机插补过程的计算负担
	 *@param    int p：B样条次数，目前只支持3次和2次
	 *@param    int n：B样条控制点个数为n+1
	 *@param    double* knot_vector：B样条节点向量
	 *@param    double** b_parameter：B样条参数
	 *@return   无
	 */
	void ComputeBSplineParameter(int p,int n,double* knot_vector,double** b_parameter);

	/**
	 *@brief    辛普森积分法计算B样条曲线长
	 *@param    const double&us：起始积分参数
	 *@param    const double&ue：终止积分参数
	 *@return   B样条长度
	 */
	double SimpsonIntegration(const double &us,const double &ue);

	/**
	 *@brief    自适应辛普森计算B样条曲线长
	 *@param    const double&us：起始积分参数
	 *@param    const double&ue：终止积分参数
	 *@param    double eps：积分误差
	 *@param    int max_recur：最大迭代次数
	 *@return   B样条长度
	 */
	double ComputeLengthBySimpson(const double&us,const double&ue,double eps,int max_recur);

	/**
	 *@brief    求B样条在u处的一阶导矢
	 *@param    const BSplineMovData *b_spline：指向保存B样条基本信息的指针
	 *@return   B样条在u处的一阶导矢
	 */
	Vector FirstDerivative(double u) const;


	double m_length;

	double m_u;//B样条参数
	int m_p;//B样条次数
	int m_n;//控制点的个数减1
	double *m_knot_vector;//节点矢量
	Vector *m_control_point;//控制点矢量
	double **m_b_parameter;//B样条基函数参数，只与B节点矢量有关，故保存起来减少计算量
	double **m_b_parameter_first_derivative;//一阶导参数，只与B节点矢量有关，故保存起来减少计算量

	Vector m_start_tangent; // tangent of the start point
	Vector m_end_tangent; // tangent of the end point
};

}


#endif /* B_SPLINE_PATH_H_ */
