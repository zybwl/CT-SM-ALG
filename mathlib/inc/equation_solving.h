/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file equation_solving.h
 * @author 陈晓颖
 * @date 2013-9-24
 * @brief 本头文件包含解方程类的声明
 *
 */
#ifndef EQUATION_SOLVING_H_
#define EQUATION_SOLVING_H_

namespace mathlib {
/**
 * @brief 解方程类
 */
class EquationSolving {
public:
	/**
	 * @brief 解一元二次方程，a * x^2 + b * x + c = 0
	 * @param double a：方程二次项参数
	 * @param double b：方程一次项参数
	 * @param double c：方程常数项参数
	 * @param double result[]：方程的解的指针
	 * @param bool is_return_repeated_root：是否将重根返回，true表示返回重根；false表示去除重根
	 * @return 方程的解的个数
	 */
	static int SolveQuadratic(double a, double b, double c, double result[], bool is_return_repeated_root = false);
	/**
	 * @brief 解一元二次方程，a * x^2 + b * x + c = 0
	 * @param double param[]：方程的参数a，b，c
	 * @param double result[]：方程的解的指针
	 * @param bool is_return_repeated_root：是否将重根返回，true表示返回重根；false表示去除重根
	 * @return 方程的解的个数
	 */
	static int SolveQuadratic(double param[], double result[], bool is_return_repeated_root = false);
	/**
	 * @brief 解一元三次方程，a * x^3 + b * x^2 + c * x + d =0
	 * @param double a：方程三次次项参数
	 * @param double b：方程二次项参数
	 * @param double c：方程一次项参数
	 * @param double d：方程常数项参数
	 * @param double result[]：方程的解的指针
	 * @param bool is_return_repeated_root：是否将重根返回，true表示返回重根；false表示去除重根
	 * @return 方程的解的个数
	 */
	static int SolveCubic(double a, double b, double c, double d, double result[], bool is_return_repeated_root = false);
	/**
	 * @brief 解一元三次方程，a * x^3 + b * x^2 + c * x + d =0
	 * @param double param[]：方程的参数
	 * @param double result[]：方程的解的指针
	 * @param bool is_return_repeated_root：是否将重根返回，true表示返回重根；false表示去除重根
	 * @return 方程的解的个数
	 */
	static int SolveCubic(double param[], double result[], bool is_return_repeated_root = false);
	/**
	 * @brief 解一元四次方程，a * x^4 + b * x^3 + c * x^2 + d * x + e = 0
	 * @param double a：一元一次方程四次项参数
	 * @param double b：一元一次方程三次项参数
	 * @param double c：一元一次方程二次项参数
	 * @param double d：一元一次方程一次项参数
	 * @param double e：一元一次方程常次项参数
	 * @param double result[]：方程的解的指针
	 * @param bool is_return_repeated_root：是否将重根返回，true表示返回重根；false表示去除重根
	 * @return 方程的解的个数
	 */
	static int SolveQuartic(double a, double b, double c, double d, double e, double result[], bool is_return_repeated_root = false);
	/**
	 * @brief 解一元四次方程，a * x^4 + b * x^3 + c * x^2 + d * x + e = 0
	 * @param double param[]：方程的参数
	 * @param double result[]：方程的解的指针
	 * @param bool is_return_repeated_root：是否将重根返回，true表示返回重根；false表示去除重根
	 * @return 方程的解的个数
	 */
	static int SolveQuartic(double param[], double result[], bool is_return_repeated_root = false);
	/**
	 * @brief 牛顿——二分法解方程；方程的要求：在给定区域范围内最多只有一个波峰/波谷，或者区域的左边界和右边界目标函数符号相反
	 * @param Fun function：求解的目标函数
	 * @param double left_side：求值的区域左边界
	 * @param double right_side：求值的区域右边界
	 * @param int value_type：解的类型，0表示求最小解，1表示求最大解
	 * @return 方程的解的个数，0表示无解
	 */
	//目标函数，给定一个参数，得到相应的函数值
	typedef double Fun(double);
	static int NewtonDichotomy(Fun primary, Fun derivative, double theta0, double left_side, double right_side, int value_type, double& solution);
private:
	static const double KMinIterBound;
};
}

#endif /* EQUATION_SOLVING_H_ */
