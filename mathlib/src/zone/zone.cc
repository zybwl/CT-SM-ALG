/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file zone.cc
 * @author 陈晓颖
 * @date 2013-9-24
 * @brief 本头文件包含区域父类的实现
 *
 */
#include "zone.h"
#include "path.h"

namespace mathlib {
//判断长方体与曲线路径的关系
bool Zone::IsInside(Path* path, double deviation) {
	if(path->GetLength() < kZeroDouble) {
		return IsInside(path->get_end_point(), deviation);
	}
	Set<double> set(GetInsidePart(path, deviation));	//得到长方体区域内部的路径点集
	//将区域内的路径的点用参数表示的集合路径本身的点的集合比较，如果前者包括后者，路径在区域内
	return set.contain(path->GetRangeSet());
}
//判断长方体与曲线路径的关系
bool Zone::IsOutside(Path* path, double deviation) {
	//因为判断路径是否在区域外部时，偏差为正则外部区域扩大，内部区域减小，所以计算内部区域时偏差取负值
	Set<double> set(GetInsidePart(path, -deviation));
	//求在区域外的路径集合，如果指定路径被区域外的路径包含，则指定路径在区域外
	return (kNullDblSet == (set & path->GetRangeSet()));
}
//判断点是否在区域内
bool Zone::IsOutside(Vector& point, double deviation) {
	return !IsInside(point, -deviation);
}
}
