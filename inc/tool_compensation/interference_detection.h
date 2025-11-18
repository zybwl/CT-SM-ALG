/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file interference_detection.h
 * @author 邓应波
 * @date 2017-10-16
 * @brief 本源文件包含刀具半径补偿多段干涉检测类声明。
 *
 */

#ifndef INTERFERENCE_DETECTION_H_
#define INTERFERENCE_DETECTION_H_

#include "data_definition.h"
#include "path_intersect.h"
/**
 * @brief 刀补多段干涉检测类声明
 */
class InterferenceDetection {
public:
	/**
	 * @brief 判断缓冲区内刀补路径是否干涉
	 * @param CircularBuffer<CompileData>* circular_buffer 刀补缓冲区
	 * @return 是否干涉
	 */
	static bool Judge(CircularBuffer<CompileData>* circular_buffer) {
		int buf_len = circular_buffer->BufLen();
		if (buf_len < 3) { //3段及以上才能进行干涉检测,3段以下认为不干涉
			return false;
		}
		if(circular_buffer->ReadDataPtr(buf_len-1)->is_non_move) {
			return false;	//如果新加入的路径为非移动数据，则无须判断干涉
		}
		//有交点偏置矢量的最后一段路径(一般为缓冲区中倒数第二段)
		CompileData* last_data = NULL;
		CompileData* data = NULL;
		int last_data_idx = -1;
		int i = 0, j = 0, k = 0;
		for (i = buf_len - 1; i >= 0; i--) {
			last_data = circular_buffer->ReadDataPtr(i);
			if (last_data != NULL && last_data->joint_vector[0] != NULL) {
				last_data_idx = i;
				break;
			}
		}
		if (last_data == NULL) {
			return false;
		}

		//按顺序判断缓冲区內偏置矢量是否相交1-7，2-7，3-7，4-7，5-7，6-7
		//每次只需与最新写入的data进行判断，之前写入的已判断过
		for (i = 0; i < last_data_idx; i++) {
			data = circular_buffer->ReadDataPtr(i);
			if(data->is_non_move) {
				continue;
			}
			int num = 4;			//偏置矢量最大数量为4
			LinePath* pathj = NULL, *pathk = NULL;
			for (j = 0; j < num; j++) {
				pathj = data->joint_vector[j];
				if (pathj == NULL) {
					break;
				}
				double paramj = pathj->GetRange();
				for (k = 0; k < num; k++) {
					pathk = last_data->joint_vector[k];
					if (pathk == NULL) {
						break;
					}
					double paramk = pathk->GetRange();
					double param[1];
					int result = PathIntersect::IntersectPath(pathj, pathk,	param);
					//如果两条直线有且只有一个交点，则需判断交点是否在线段上
					if (result == 1) {//如果交点在端点上，也认为不相交
						if (param[0] < ZERO || param[0] > paramj - ZERO) {	//线段不相交
							continue;
						}
						Vector intersect_point(pathj->GetPosByParam(param[0]));
						param[0] = pathk->CalcParamForPos(intersect_point);
						if (param[0] < ZERO || param[0] > paramk - ZERO) {	//线段不相交
							continue;
						}

						return true;			//干涉
					} else if (result == 0) {
						//两条直线没有交点
						continue;
					} else {
						//两条直线路径重合，需判断线段是否部分重合
						double params = pathj->CalcParamForPos(pathk->get_start_point());
						double parame = pathj->CalcParamForPos(pathk->get_end_point());
						if ((params < ZERO && parame < ZERO) || (params > paramj - ZERO && parame > paramj - ZERO)) {	//线段不相交
							continue;
						}
						return true;	//干涉
					}
				}
			}
		}
		return false;
	}
};

#endif /* INTERFERENCE_DETECTION_H_ */
