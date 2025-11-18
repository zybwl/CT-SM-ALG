/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file equation_solving.cc
 * @author 陈晓颖
 * @date 2013-9-24
 * @brief 本头文件包含解方程类的实现
 *
 */
#include <stddef.h>
#include "math_common.h"
#include "equation_solving.h"

namespace mathlib {
const double EquationSolving::KMinIterBound = 1e-8;
//解一元二次方程，a * x^2 + b * x + c = 0
int EquationSolving::SolveQuadratic(double a, double b, double c, double result[], bool is_return_repeated_root) {
	if(fabs(a) < kZeroDouble) {
		if(fabs(b) < kZeroDouble) {
			if(fabs(c) < kZeroDouble) {
				//-1表示有无穷多个解
				return -1;
			}
			else {
				return 0;
			}
		}
		else {
			result[0] = (-c / b);
			return 1;
		}
	}
	double delta = b * b - 4 * a * c;
	if(delta >= 0.0) {
		double a_2 = 2.0 * a;
		double p1 = - b / a_2;
		double p2 = sqrt(delta) / a_2;
		result[0] = p1 - p2;
		result[1] = p1 + p2;
		return 2;
	}
	else {
		if(delta > -kZeroDouble) {
			result[0] = result[1] = - b / (2.0 * a);
			if(is_return_repeated_root) {
				return 2;
			}
			else {
				return 1;
			}
		}
		else {
			return 0;
		}
	}
}
//解一元二次方程，a * x^2 + b * x + c = 0
int EquationSolving::SolveQuadratic(double param[], double result[], bool is_return_repeated_root) {
	return SolveQuadratic(param[0], param[1], param[2], result, is_return_repeated_root);
}
//解一元三次方程，a * x^3 + b * x^2 + c * x + d =0
int EquationSolving::SolveCubic(double a, double b, double c, double d, double result[], bool is_return_repeated_root) {
	//判断是否是三次方程，如果高次项为零，解二次方程
	if(fabs(a) < kZeroDouble) {
		return SolveQuadratic(b, c, d, result, is_return_repeated_root);
	}
	//参考http://zh.wikipedia.org/wiki/%E4%B8%89%E6%AC%A1%E6%96%B9%E7%A8%8B，三次方程求解
	//计算三次方程根的过程中的中间数值，存储下来以便节省计算时间
	double a_squ = a * a;
	double b_squ = b * b;
	double a_3 = 3.0 * a;
	//判别式delta的第一项
	double p = b * c / (6.0 * a_squ) - (b_squ * b) / (27.0 * a_squ * a) - d / (a + a);
	double p_2 = p * p;								//判别式delta的第二项
	double q = c / a_3 - b_squ / (9.0 * a_squ);
	double q_3 =  q * q * q;						//判别式delta
	double delta = p_2 + q_3;
	double part1 = -b / a_3;
	/***********************************************************************************************
	 * 根据一元三次方程的求根公式，方程的三个根的表达式分别为：
	 * x1 = part1 + (p + (p^2 +  q^3)^0.5)^(1.0/3.0)
	 * x2 = part1 + (-1 + 3^0.5 * i) * (p + (p^2 +  q^3)^0.5)^(1.0/3.0) / 2.0 +
	 * 		(-1 - 3^0.5 * i) * (p - (p^2 +  q^3)^0.5)^(1.0/3.0) / 2.0
	 * x2 = part1 + (-1 + 3^0.5 * i) * (p + (p^2 -  q^3)^0.5)^(1.0/3.0) / 2.0 +
	 *		(-1 - 3^0.5 * i) * (p + (p^2 +  q^3)^0.5)^(1.0/3.0) / 2.0
	 * 其中i为虚数
	 * delta = p^2 -  q^3
	 **********************************************************************************************/
	if(delta > kZeroDouble) {
		//delta小于零，方程有一个实根x1和两个复数根x2和x3，只计算实根，返回实根的个数为1
		double delta_sqrt = sqrt(delta);
		double part2 = cubrt(p + delta_sqrt);
		double part3 = cubrt(p - delta_sqrt);

		result[0] = part1 + part2 + part3;
		return 1;
	}
	else if(delta < -kZeroDouble) {
		//如果delta小于等于零，则方程有三个实根
		double s = sqrt(p_2 - delta);
		double s_cubr = cubrt(s);

		/***********************************************************************************
		 * 如果s不为零，则方程有三个不相等实根。(p + (p^2 +  q^3)^0.5)为复数，表示成
		 * s * (cos(arg) + i * sin(arg)) = s * e^(i * arg)的形式，其中i为虚数
		 * s * (cos(arg) + i * sin(arg))的立方根(s * (cos(arg) + i * sin(arg)))^(1.0 / 3.0)
		 * 可以表示成：
		 * s^(1.0/ 3.0) * (cos(arg / 3.0) + i * sin(arg / 3.0))
		 ***********************************************************************************/
		double arg = my_acos(p / s);
		double arg_3 = arg * kOneThird;
		double cos_arg = cos(arg_3);
		double part2 = s_cubr * cos_arg;
		double sin_arg = sqrt(1 - cos_arg * cos_arg);
		double part3 = s_cubr * sin_arg * kSqrtThree;

		result[0] = part1 + part2 + part2;
		result[1] = part1 - part2 + part3;
		result[2] = part1 - part2 - part3;
		return 3;
	}
	else {
		//如果delta等于零，方程有三个实根。当p=0时，方程有三个重根；当p!=0时，方程中两个实根相等
		if(fabs(p) > kZeroDouble) {
			double part2 = cubrt(p);
			result[0] = part1 + 2.0 * part2;
			result[1] = part1 - part2;
			//方程出现一个二重根，根据是否需要返回重根处理
			if(is_return_repeated_root) {
				//最后两个根为重根，一共返回三个解
				result[2] = result[1];
				return 3;
			}
			else {
				return 2;
			}
		}
		else {
			result[0] = part1;
			//方程出现一个三重根，根据是否需要返回重根处理
			if(is_return_repeated_root) {
				//最后两个根为重根，一共返回三个解
				result[1] = result[0];
				result[2] = result[0];
				return 3;
			}
			else {
				return 1;
			}
		}
	}
	return 0;
}
//解一元三次方程，a * x^3 + b * x^2 + c * x + d =0
int EquationSolving::SolveCubic(double param[], double result[], bool is_return_repeated_root) {
	return SolveCubic(param[0], param[1], param[2], param[3], result, is_return_repeated_root);
}
//解一元四次方程，a * x^4 + b * x^3 + c * x^2 + d * x + e = 0
int EquationSolving::SolveQuartic(double a, double b, double c, double d, double e, double result[], bool is_return_repeated_root) {
	/************************************************************************************
	 * 参考资料：http://blog.const.net.cn/a/15458.htm
	 * 解方程a * x^4 + b * x^3 + c * x^2 + d * x + e = 0
	 * 令y = 4 * a * x + b，方程可变形为y^4 + p * y^2 + q * y + r = 0
	 * p = - 6 * b^2 + 16 * c * a
	 * q = 8 * b^3 - 32 * c * b * a + 64 * d * a^2
	 * r = -3 * b^4 + 16 * c * b^2 * a - 64 * d * b * a^2 + 256 * a^3 * e
	 * 方程两侧加上 2 * t * y^2 + t^2，整理得(y^2 + t)^2 = (2 * t - p) * y^2 - q * y + t^2 - r
	 * 方程左侧为完全平方式，右侧也应为完全平方式，则可令右侧多项式的Δ=0
	 * 也即(-q)^2 - 4 * (2 * t - p)(t^2 - r) = 0
	 * 这是关于t的一元三次方程，可按上述办法求解，得到满足t>=0.5p的实数根(避免求解虚系数的方程)
	 * 进而方程转化为关于y的两个一元二次方程，继续求解可得到方程的4个根
	 * 两个一元二次方程为:
	 * 1> y^2 + (2.0 * t - p) ^ 0.5 * y + t - q / (2.0 * (2.0 * t - p)) = 0
	 * 2> y^2 - (2.0 * t - p) ^ 0.5 * y + t + q / (2.0 * (2.0 * t - p)) = 0
	 *************************************************************************************/
	//判断是否是四次方程，如果高次项为零，解三次方程
	if(fabs(a) < kZeroDouble) {
		return SolveCubic(b, c, d, e, result, is_return_repeated_root);
	}
	double a_squ = a * a;
	double b_squ = b * b;
	double c_a = c * a;
	double d_a_a = d * a_squ;
	double p = -6.0 * b_squ + 16.0 * c_a;
	double q = 8.0 * b_squ * b - 32.0 * c_a * b + 64.0 * d_a_a;
	double r = -3.0 * b_squ * b_squ + 16.0 * c_a * b_squ - 64.0 * d_a_a * b + 256.0 * a_squ * a * e;

	//求t的值，t为一元三次方程8 * t^3 - 4 * t^2 * p - 8 * r * t + 4 * r * p - q^2 = 0的解
	double t[3];
	int cubic_num = SolveCubic(8.0, -4.0 * p, -8.0 * r, 4.0 * r * p - q * q, t);
	int quart_num = 0;		//四次方程的根的个数
	//从t的解中搜索满足t > 0.5 * p根
	if(cubic_num > 0) {
		for(int i=0; i<cubic_num; i++) {
			double temp1 = 2.0 * t[i] - p;
			if(temp1 < -kZeroDouble) {
				continue;
			}
			double b1, c1, c2, temp2;
			//如果temp1在零附近，按照零计算
			if(temp1 < kZeroDouble) {
				b1 = 0.0;
				temp2 = t[i] * t[i] - r;
				if(temp2 < -kZeroDouble) {
					continue;
				}
				if(temp2 < kZeroDouble) {
					temp2 = 0.0;
				}
				else {
					temp2 = sqrt(temp2);
				}
			}
			else {
				b1 = sqrt(temp1);
				temp2 = q / (2.0 * b1);
			}
			c1 = t[i] - temp2;
			c2 = t[i] + temp2;

			//一元二次方程的解
			double y[2];
			double a_4 = a * 4.0;
			//解第一个一元二次方程y^2 + (2.0 * t - p) ^ 0.5 * y + t - q / (2.0 * (2.0 * t - p)) = 0的解
			int quad_num = SolveQuadratic(1.0, b1, c1, y, is_return_repeated_root);
			for(int i=0; i< quad_num; i++) {
				result[quart_num] = (y[i] - b) / a_4;
				quart_num++;
			}
			//解第一个一元二次方程y^2 - (2.0 * t - p) ^ 0.5 * y + t + q / (2.0 * (2.0 * t - p)) = 0的解
			quad_num = SolveQuadratic(1.0, -b1, c2, y, is_return_repeated_root);
			for(int i=0; i< quad_num; i++) {
				result[quart_num] = (y[i] - b) / a_4;
				//根据是否要返回重根处理
				if(!is_return_repeated_root) {
					bool has_double_root = false;
					//去重根
					for(int j=0; j<quart_num; j++) {
						if(fabs(result[quart_num] - result[j]) < kZeroDouble) {
							has_double_root = true;
							break;
						}
					}
					//如果没有重根，则当前根为一元四次方程的根
					if(!has_double_root) {
						quart_num++;
					}
				}
				else {
					quart_num++;
				}
			}
			break;
		}
	}
	return quart_num;
}
//解一元四次方程，a * x^4 + b * x^3 + c * x^2 + d * x + e = 0
int EquationSolving::SolveQuartic(double param[], double result[], bool is_return_repeated_root) {
	return SolveQuartic(param[0], param[1], param[2], param[3], param[4], result, is_return_repeated_root);
}
int EquationSolving::NewtonDichotomy(Fun primary, Fun derivative, double x0, double left_side, double right_side, int value_type, double& solution) {
	int solution_num = 0;
	double left_x;
	double right_x;
	double* min_x = &left_x;
	double* max_x = &right_x;
	if(value_type == 0) {
		left_x = left_side;
		right_x = right_side;
	}
	else {
		left_x = right_side;
		right_x = left_side;
		min_x = &right_x;
		max_x = &left_x;
	}
	double left_y = primary(left_x);
	bool is_left_y_positif = (left_y > 0.0);
	double right_y = primary(right_x);
	bool is_right_y_positif = (right_y > 0);

	double x0_y = primary(x0);
	double x0_dev_y = 0.0;
	int iter_times = 0;
	if(is_left_y_positif^is_right_y_positif) {
	    while((fabs(x0_y) > kZeroDouble) && (fabs((right_x - left_x) / x0_y) > KMinIterBound)) {
	        iter_times++;
	        x0_dev_y = derivative(x0);
	        if((x0_y > 0)^is_left_y_positif) {
	            right_x = x0;
	        }
	        else {
	            left_x = x0;
	        }
	        if(fabs(x0_dev_y) > kZeroDouble) {
	        	x0 -= x0_y / x0_dev_y;
	            if(!(x0 > (*min_x) - kZeroDouble && x0 < (*max_x) + kZeroDouble)) {
	            	x0 = (left_x + right_x) * 0.5;
	            }
	        }
	        else {
	            x0 = (left_x + right_x) * 0.5;
	        }
	        x0_y = primary(x0);
	    }
	    //左边界和右边界的函数值异号，并且一次导数单调，则方程在指定区域内有且只有一个解
	    solution_num = 1;
	}
	else {
	    bool is_left_dev_y_positif = (derivative(left_x) > 0);
	    while((fabs(x0_y) > kZeroDouble) && (fabs((right_x - left_x) / x0_y) > KMinIterBound)) {
	        iter_times = iter_times + 1;
	         x0_dev_y = derivative(x0);
	        if((x0_y > 0.0)^is_left_y_positif) {
	            right_x = x0;
	        }
	        else {
	            if((x0_dev_y > 0.0)^is_left_dev_y_positif) {
	                right_x = x0;
	                x0 = (left_x + right_x) * 0.5;
	                x0_y = primary(x0);
	                x0_dev_y = derivative(x0);
	                if(!((x0_dev_y > 0)^is_left_dev_y_positif) && (~((x0_y > 0)^is_left_y_positif))) {
	                    left_x = x0;
	                }
	            }
	            else {
	                left_x = x0;
	            }
	        }
	        if(fabs(x0_dev_y) > kZeroDouble) {
	        	x0 -= x0_y / x0_dev_y;
	            if(x0 > (*min_x) - kZeroDouble && x0 < (*max_x) + kZeroDouble) {
	            	x0_y = primary(x0);
	            }
	            else {
	                x0 = (left_x + right_x) * 0.5;
	                x0_y = primary(x0);
	            }
	        }
	        else {
	            x0 = (left_x + right_x) * 0.5;
	            x0_y = primary(x0);
	        }
	    }
	    //左边界和右边界的函数值同号，并且一次导数单调，则方程在指定区域内有两个解或无解
	    solution_num = 2;
	}
	if(fabs(x0_y) < kZeroDouble) {
	    solution = x0;
	    return solution_num;
	}
	else {
	    solution = x0;
	    return 0;
	}
}
}
