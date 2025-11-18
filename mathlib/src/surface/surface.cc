/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file surface.h
 * @author 陈晓颖
 * @date 2013-9-24
 * @brief 本头文件包含面的抽象类的定义
 *
 */
#include "surface.h"
#include "line_path.h"
#include "arc_path.h"
#include "helix_path.h"
#include "spiral_path.h"

namespace mathlib {
//求指定曲线在曲面一侧的点的集合，用曲线的参数表示
Set<double> Surface::GetFrontPart(Path* path, double deviation) const {
	switch(path->GetId()) {
	case LINE_ID: {
		return GetLineFrontPart(static_cast<LinePath*> (path), deviation);
	}
	break;
	case ARC_ID: {
		return GetArcFrontPart(static_cast<ArcPath*> (path), deviation);
	}
	break;
	case HELIX_ID: {
		return GetHelixFrontPart(static_cast<HelixPath*> (path), deviation);
	}
	break;
	case SPIRAL_ID: {
		return GetSpiralFrontPart(static_cast<SpiralPath*> (path), deviation);
	}
	break;
	default:
		break;
	}
	return Set<double>();
}
//判断点是否在曲面的外侧
bool Surface::IsInBack(const Vector& point, double deviation) const {
	return !IsInFront(point, -deviation);
}
//判断点是否在曲面上
bool Surface::IsOnSurface(const Vector& point, double deviation) const {
	//如果一个点在曲面上，则它同时在曲面前方误差为deviation范围内和后方误差为deviation的范围内
	return (IsInFront(point, deviation) && (!IsInFront(point, -deviation)));
}
}
