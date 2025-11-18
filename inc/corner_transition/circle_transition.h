/**Copyright(C) 2013 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file:	circle_transition.h
 * @author: 赵楠楠
 * @date: 	2013-1-10
 * @brief: 	本头文件包含实现圆弧过渡算法的类的模块的声明*/

#ifndef CIRCLE_TRANSITION_H_
#define CIRCLE_TRANSITION_H_

#include "data_definition.h"
#include "transition.h"

const double HA_ZERO = 1.0e-16;
const double LA_ZERO = 1.0e-10;


class CircleTransition: public Transition {
public:
	/*
	 * @brief 					圆弧过渡模块构造函数
	 * @param 					channel_config: an entry to the system configuration
	 * @return 					无
	 */
	CircleTransition(NCCSMChannelConfig* channel_config);
	/*
	 * @brief 			圆弧过渡模块析构函数
	 * @param 			无
	 * @return 			无
	 */
	virtual ~CircleTransition() {};

	/*
	 * @brief 			圆弧过渡模块模块对外提供接口
	 * @param data		dataB, dataC in a consequence of NC Code
	 * @return 			0--处理成功;非0--错误码
	 */
	virtual int Transit(CompileData* dataB,CompileData* dataC,
			CompileData* transition_data, bool& trans_complete);
private:
	double max(double x, double y);
	double min(double x, double y);
	/*
	 * @brief 			计算3维向量的模
	 * @param vec		以数组形式给定的3维向量数组的首地址
	 * @return 			以数组形式给定的3维向量的模
	 */
	double norm(double* vec);
	/*
	 * @brief 			计算两点之间的3维距离
	 * @param pointX	给定的第一个点的3维向量数组的首地址
	 * param pointY		给定的第二个点的3维向量数组的首地址
	 * @return			给定的两点的3维距离
	 */
	double Distance(double* pointX, double* pointY);
	/*
	 * @brief 			计算两点之间的2维距离
	 * @param pointX	第一个点的2维向量数组的首地址
	 * param pointY		第二个点的2维向量数组的首地址
	 * @return			给定的两点的2维距离
	 */
	double Distance2D(double* pointX, double* pointY);
	/*
	 * @brief 		计算两个3维向量的夹角，结果范围：0～pi
	 * @param vec1	给定的第一个3维向量数组的首地址
	 * param vec2	给定的第二个3维向量数组的首地址
	 * @return		给定的两向量的夹角
	 */
	double GetAngle(double* vec1, double* vec2);
	/*
	 * @brief 		计算两个2维向量的夹角，结果范围：0～pi
	 * @param vec1	给定的第一个2维向量数组的首地址
	 * param vec2	给定的第二个2维向量数组的首地址
	 * @return		给定的两向量的夹角
	 */
	double GetAngle2D(double* vec1, double* vec2);
	/*
	 * @brief 		计算2维向量旋转给定角度后的结果
	 * @param tgt	给定的2维向量数组的首地址
	 * @param res	保存结果的2维向量数组的首地址
	 * @param theta	给定的旋转角度
	 * @return		无
	 */
	void Rotate2D(double* tgt, double* res, double theta);
	/*
	 * @brief 		计算两个给定向量的内积
	 * @param vec1	给定的第一个3维向量数组的首地址
	 * @param vec2	给定的第二个3维向量数组的首地址
	 * @return		给定的两向量的内积
	 */
	double DotProd(double* vec1, double* vec2);
	/*
	 * @brief 		计算两个给定向量的外积
	 * @param vec1	给定的第一个3维向量数组的首地址
	 * @param vec2	给定的第二个3维向量数组的首地址
	 * @param res	给定的两向量的外积
	 * @return		无
	 */
	void CrossProd(double* vec1, double* vec2, double* res);
	/*
	 * @brief 				计算圆弧段的圆心角
	 * @param point_start	圆弧起点的3维向量数组的首地址
	 * @param point_end		圆弧终点的3维向量数组的首地址
	 * @param center		圆弧圆心的3维向量数组的首地址
	 * @param clockwise		给定的第二个3维向量数组的首地址
	 * @return				由以上参数给定的圆弧的圆心角
	 */
	double GetArcCenterAngle(double* point_start,
            double* point_end, double* center, int clockwise);
	/*
	 * @brief 				计算圆弧所在平面的法向量
	 * @param plane			圆弧所在平面的标识
	 * @param norm_vec		保存圆弧所在平面的法向量的数组的首地址
	 * @return				无
	 */
	void GetNormalVec(int plane, double* norm_vec);
	/*
	 * @brief 				计算圆弧所在平面的法向量
	 * @param vec_start		圆弧起点3维向量数组的首地址
	 * @param vec_end		圆弧终点3维向量数组的首地址
	 * @param vec_center	圆弧圆心3维向量数组的首地址
	 * @param res			保存圆弧所在平面的法向量的数组的首地址
	 * @return				无
	 */
	void GetNormalVec(double* vec_start, double* vec_end, double* vec_center, double* res);
	/*
	 * @brief 				给出圆弧的旋转方向
	 * @param vec_start		圆弧起点2维向量数组的首地址
	 * @param vec_end		圆弧终点2维向量数组的首地址
	 * @param center		圆弧圆心2维向量数组的首地址
	 * @return				圆弧旋转方向： 1 -- 逆时针， 0 -- 顺时针， -1 -- 出现错误
	 */
	int GetRotationDirection2D(double* point_start,
            double* point_end,  double* center);
	/*
	 * @brief 				给出圆弧的旋转方向
	 * @param vec_start		圆弧起点3维向量数组的首地址
	 * @param vec_end		圆弧终点3维向量数组的首地址
	 * @param center		圆弧圆心3维向量数组的首地址
	 * @return				圆弧旋转方向： 1 -- 逆时针， 0 -- 顺时针，2 -- 转角为PI， -1 -- 出现错误
	 */
	int GetRotationDirection(double* point_start,
	        double* point_end, double* center);
	/*
	 * @brief 				计算定比分点坐标
	 * @param pstart		线段起点3维向量数组的首地址
	 * @param pend			线段终点3维向量数组的首地址
	 * @param proportion	定比比例
	 * @param pres			保存定比分点坐标的3维数组首地址
	 * @return				无
	 */
	void ProportionalityPoint(double* pstart, double* pend,
	        double proportion, double* pres);
	/*
	 * @brief 				计算定比分点坐标
	 * @param pstart		线段起点2维向量数组的首地址
	 * @param pend			线段终点2维向量数组的首地址
	 * @param proportion	定比比例
	 * @param pres			保存定比分点坐标的2维数组首地址
	 * @return				无
	 */
	void ProportionalityPoint2D(double* pstart, double* pend,
            double proportion, double* pres);
	/*
	 * @brief 				判断两段直线是否位于平行于坐标平面的平面上
	 * @param pointA		第一个点的3维向量数组的首地址
	 * @param pointB		第二个点的3维向量数组的首地址
	 * @param pointC		第三个点的3维向量数组的首地址
	 * @return				0 --共面且平行与坐标平面XY，
	 *       				1 --共面且平行与坐标平面ZX，
	 *       				2 --共面且平行与坐标平面YZ，
	 *       				3 --共面且不平行于任意坐标平面，
	 *       				-1 --重合
	 */
	int IsLineCoplaner(double* pointA,
	        double* pointB, double* pointC);
	/*
	 * @brief 				判断直线和圆弧是否位于平行于坐标平面的平面上
	 * @param pointB		第二个点的3维向量数组的首地址
	 * @param pointC		第三个点的3维向量数组的首地址
	 * @return				0 --共面且平行与坐标平面XY，
	 *       				1 --共面且平行与坐标平面ZX，
	 *       				2 --共面且平行与坐标平面YZ，
	 *       				3 --共面且不平行于任意坐标平面，
	 *       				-1 --重合
	 */
	int IsLineArcCoplaner(CompileData* pointB, CompileData* pointC);
	/*
	 * @brief 				判断两段圆弧是否位于平行于坐标平面的平面上
	 * @param pointB		第二个点的3维向量数组的首地址
	 * @param pointC		第三个点的3维向量数组的首地址
	 * @return				0 --共面且平行与坐标平面XY，
	 *       				1 --共面且平行与坐标平面ZX，
	 *       				2 --共面且平行与坐标平面YZ，
	 *       				3 --共面且不平行于任意坐标平面，
	 *       				-1 --重合
	 */
	int IsArcCoplaner(CompileData* pointB, CompileData* pointC);
	/*
	 * @brief 				打印输出加工段信息
	 * @param data			加工段数据
	 * @return				无
	 */
	void PrintCompileData(CompileData* data);

	//2017.6 张瑞更改，直线圆弧过度用户指定误差
	int SolveLine2Circle(double* A, double* B, double* C,double* Obc,
			double* Ot, double& solve_radius, double* vec_tanB, double error, double centerAngle,
			int transiton_type, int circle_clockwise, const double D_ZERO, double* pnt_start, double* pnt_end);//求解直线到圆弧的过渡圆心
	int SolveCircle2Line(double* A, double* B, double* C,double* Oab,
			double* Ot, double& solve_radius, double* vec_tanB, double error, double centerAngle,
			int transiton_type, int circle_clockwise, const double D_ZERO, double* pnt_start, double* pnt_end);//求解圆弧到直线的过渡圆心
	//求解圆弧到圆弧的过渡圆心
	int SolveCircle2Circle(double* A, double* B, double* C,double *Oab, double* Obc,
			double* Ot, double& solve_radius, double* vec_tanB, double error, double AngleAOB, double AngleBOC,
			int circle_clockwiseAB, int circle_clockwiseBC, int circle_clockwiseABC, int& circle_clockwise_trans, const double D_ZERO, double* pnt_start, double* pnt_end);

	int Solvefunctions(double A0, double B0, double C0,double D0,
			double A1,double B1, double C1, double D1, double* CP, double Z,
			double (*slu)[2], double* slur, int& slu_cnt, const double ZO); //求解相关方程
	//核心处理函数，dataA，dataB，dataC为A，B，C三点参数；
	//返回值：0--未插入圆弧过渡，1--已插入圆弧过渡；
	/*
	 * @brief 				完成线段与线段的圆弧过渡
	 * @param pointA		第一个点的3维向量数组的首地址
	 * @param pointB		第二个点的3维向量数组的首地址
	 * @param pointC		第三个点的3维向量数组的首地址
	 * @param trans_complete 是否插入圆弧过渡
	 * @return				处理结果；
	 */
	int Line2LineTransition(CompileData* dataB,
			CompileData* dataC, CompileData* transition_data, bool& trans_complete);
	/*
	 * @brief 				完成线段与圆弧的圆弧过渡
	 * @param pointA		第一个点的3维向量数组的首地址
	 * @param pointB		第二个点的3维向量数组的首地址
	 * @param pointC		第三个点的3维向量数组的首地址
	 * @param trans_complete 是否插入圆弧过渡
	 * @return				处理结果；
	 */
	int Line2CircleTransition(CompileData* dataB,
			CompileData* dataC, CompileData* transition_data, bool& trans_complete);
	/*
	 * @brief 				完成圆弧与线段的圆弧过渡
	 * @param pointA		第一个点的3维向量数组的首地址
	 * @param pointB		第二个点的3维向量数组的首地址
	 * @param pointC		第三个点的3维向量数组的首地址
	 * @param trans_complete 是否插入圆弧过渡
	 * @return				处理结果；
	 */
	int Circle2LineTransition(CompileData* dataB,
			CompileData* dataC, CompileData* transition_data, bool& trans_complete);
	/*
	 * @brief 				完成圆弧与圆弧的圆弧过渡
	 * @param pointA		第一个点的3维向量数组的首地址
	 * @param pointB		第二个点的3维向量数组的首地址
	 * @param pointC		第三个点的3维向量数组的首地址
	 * @param trans_complete 是否插入圆弧过渡
	 * @return				处理结果；
	 */
	int Circle2CircleTransition(CompileData* dataB,
        CompileData* dataC, CompileData* transition_data, bool& trans_complete);
	/*
	 * @brief 				终点对应的加工段生成新的path信息
	 * @param dest			终点对应的加工段数据
	 * @return				处理结果
	 */
	int MakePathInfo(CompileData* dest, Vector StartVec);
	/*
	 * @brief				检测2维平面内生成的圆弧段，始末半径误差是否超限
	 * @param start			终点对应的数据
	 * @param end			起点对应的数据
	 * @param center		圆心对应的数据
	 * @param arc_error		圆弧允许误差
	 * @return				处理结果 		true -- 圆弧段参数合理， false -- 圆心计算错误
	 */
	bool CheckArcPath2D(double* start, double* end, double* center, double arc_error);

    NCCSMChannelConfig* m_channel_config;//通道配置参数指针，指向全局配置数据结构
	double m_radius;		//过渡圆弧半径

	double m_circle_norm_vector[3];     //过渡圆弧法向量

};

#endif /* CIRCLE_TRANSITION_H_ */
