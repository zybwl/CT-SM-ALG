/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file coord_transfer.cc
 * @author 王丽
 * @date 2013-4-8
 * @brief 本文件包含坐标变换模块的类定义，该模块主要用来进行坐标变换。
 */
#include "data_definition.h"
#include "coord_transfer.h"
#include "compute_geometry_param.h"

const uint8_t MAX_FRAME_NUM = MAX_AXIS_NUM / 3 + 1;

//坐标变换类构造函数
CoordTransfer::CoordTransfer(ToolCompensation* tool_compensator,
		int channel_index, NCCSMChannelConfig* config,
		ChannelState* channel_state, ChannelRealtimeState* realtime_state,
		IdentValue (*get_sys_var)(string var_name, int channel_index)) {
	SetChannelIndex(channel_index, config);
	m_channel_state = channel_state;
	m_realtime_state = realtime_state;
//    m_circle_transition = circle_transition;
	m_tool_compensator = tool_compensator;
	//m_protection_zone_limit = protection_zone_limit;
	GetSysVariable = get_sys_var;
}

//坐标变换类析构函数
CoordTransfer::~CoordTransfer() {
	for (int i = 0; i < MAX_COORD_TRANS; i++) {
		if (m_coord_param[i] != NULL) {
			delete m_coord_param[i];
			m_coord_param[i] = NULL;
		}
	}
	for (int i = 0; i < MAX_COORD_TRANS_BACKUP; i++) {
		if (m_coord_info_backup[i] != NULL) {
			delete m_coord_info_backup[i];
			m_coord_info_backup[i] = NULL;
		}
	}
	if (m_compute_geometry != NULL) {
		delete m_compute_geometry;
	}
}
/*
 * @brief 初始化函数
 * @param 无
 * @return 初始化结果，0表示初始化成功，否则表示失败
 */
int CoordTransfer::Init() {
	int res = ERROR_NONE;
	//初始化frames
	for (int i = 0; i < MAX_FRAME_NUM; i++) {
		m_work_coord_frame[i].Init();
		cur_coord_to_machine_frame[i].Init();
	}
	for (int i = 0; i < MAX_COORD_TRANS; i++) {
		m_coord_param[i] = NULL;
	}
	for (int i = 0; i < MAX_COORD_TRANS_BACKUP; i++) {
		m_coord_info_backup[i] = NULL;
	}
	for (int i = 0; i < MAX_AXIS_NUM; i++) {
		m_build_wcs_origin[i] = 0;
		m_wcs_displace[i] = 0;
		m_G52_differ[i] = 0;
	}
	m_count = 0;
	m_last_cancel_coord_cmd = NO_COORD_TYPE;
	m_compute_geometry = new ComputeGeometryParam(m_channel_index,
			m_channel_config, m_channel_state, m_realtime_state);
	//初始化时将数据库中工件坐标系原点拷贝到本地，避免直接修改系统参数
	m_exofs_mask = (uint64_t) 0;
	res = ResetWCSOrigin();
	if(res != ERROR_NONE) {
		return res;
	}
	//初始化极坐标系下极径和极角的值
	m_last_AP = 0.0;
	m_last_RP = 0.0;
	m_last_surface_flag = XY;
	m_is_RP_inc = false;
	m_is_AP_inc = false;
	m_axis_1 = 0;
	m_axis_2 = 1;
	m_axis_3 = 2;
	//初始化当前点位置坐标
	for (int i = 0; i < m_channel_config->axis_number; i++) {
		m_start_point[i] =
				m_channel_config->channel_axis_config[i]->axis_home_pos[0];
		m_start_point_update[i] = 0.0;
	}
	//上电之后默认的坐标系是G54坐标系
	m_coord_id = m_compile_data.coord_info.coord_id = G54_COORD;
	InverseTransfer(m_start_point, (uint64_t) -1, MACHINE_COORD, G54_COORD); //如果有5轴，需将0xf改为0x1F
	//当前坐标系到机床坐标系的转换坐标需要重新计算，即从G54转到机床坐标系的转换矩阵
	GetWorkCoordFrame(cur_coord_to_machine_frame, G54_COORD, (uint64_t) -1);
	res = m_compute_geometry->Init();
	if (res != ERROR_NONE) {
		return res;
	}
	return ERROR_NONE;
}
//实现坐标变换功能
int CoordTransfer::Transfer(CompileData* data, Position* dest_pos) {
	//g_trace_info->PrintTrace(TRACE_INFO, COORD_TRANSFER,
	//		"-->CoordTransfer::Transfer");
//    struct timeval start,stop,diff;
//    gettimeofday(&start, NULL);
	int res = ERROR_NONE;
	int temp_coord_id =
			(data->coord_info.coord_id == MACHINE_COORD) ?
					m_coord_id : data->coord_info.coord_id;
	//如果有坐标系切换，先重获各工件坐标系偏置值
	if (m_coord_id != temp_coord_id) {
		res = ResetWCSOrigin();
		if(res != ERROR_NONE) {
			return res;
		}
		for (int i = 0; i < MAX_AXIS_NUM * 56; i++) {
			m_current_wcs_origin[i] += m_G52_differ[i % MAX_AXIS_NUM];
		}
	}
	//处理建立坐标系
	res = BuildCoordSys(data);
	if(res != ERROR_NONE) {
		return res;
	}

	//获取加工平面法向量
	GetSurfaceVector(data);
//	if(data->interpolation_flag == 1) {
	//首先处理指令中的增量指令和绝对指令
	if (data->axis_data_mode.polar_flag == 0) {
		//增量模式下打开时如果有坐标切换的指令，则需要将上一条的终点坐标转换成当前指令中坐标系下的坐标
		if (m_coord_id != temp_coord_id) {
			InverseTransfer(m_start_point, (uint64_t) -1, m_coord_id,
					temp_coord_id);
		}
		//如果是笛卡尔坐标系，处理增量指令G91，将增量值转化成绝对值
		if (data->axis_data_mode.absolute_flag == INCREMENTAL_CMD) {
			ProcessIncrementCmd(data);
		} else {
			for (int i = 0; i < MAX_AXIS_NUM; i++) {
				if (!data->axis_mov_data.CheckMask(i)) {
					data->axis_mov_data.dest_pos[i] = m_start_point[i];
				}
			}
			if (data->interpolation_type == G02_4) {
				for (int i = EX_I1; i <= EX_K1; i++) {
					if (!data->extra_mov_data.CheckMask(i)) {
						data->extra_mov_data.extra_data[i] = m_start_point[i
								- EX_I1];
					}
				}
			}
		}
		//处理G53下的指令值,转换为上一个工件坐标系的坐标值
		if (data->coord_info.coord_id == MACHINE_COORD) {
			InverseTransfer(data->axis_mov_data.dest_pos,
					data->axis_mov_data.mask, MACHINE_COORD, m_coord_id);
			//三维圆弧中间点转换
			InverseTransfer(data->extra_mov_data.extra_data + EX_I1,
					data->axis_mov_data.mask, MACHINE_COORD, m_coord_id);
		}

		//因为极坐标系下会保存上次的极角值，如果在极坐标系向笛卡尔坐标系转换的时候，应该清除保存的值
		m_last_AP = 0.0;
		m_last_RP = 0.0;
		//取消极坐标之后角度恢复绝对模式
		m_is_AP_inc = false;
	} else if (data->axis_data_mode.polar_flag == 1
			&& (data->interpolation_flag == 1)) {
		//如果是极坐标指令，处理极坐标指令
		ProcessPolarCoord(data);
	}
//	}
	//处理坐标变换
	if (data->usr_coord_trans.coord_type != NO_COORD_TYPE) {
		if (data->usr_coord_trans.coord_type == ALL_COORD_OFF) { //关闭所有的坐标变换功能
			//清除所有的坐标变换记录信息
			for (int i = 0; i < MAX_COORD_TRANS; i++) {
				if (m_coord_param[i] != NULL) {
					delete m_coord_param[i];
					m_coord_param[i] = NULL;
				} else {
					break;
				}
			}
			//将备份坐标转换总矩阵变为单位阵
			m_total_coord_frame.Init();
		} else {
			int last_coord_type = NO_COORD_TYPE;
			//得到变换总数
			for (int i = 0; i < MAX_COORD_TRANS; i++) {
				if (m_coord_param[i] == NULL) {
					m_count = i;
					break;
				}
			}
			//得到最近一次的变换类型
			if (m_count != 0) {
				last_coord_type = m_coord_param[m_count - 1]->coord_type;
			}
			//关闭命令
			if (data->usr_coord_trans.coord_type >= SCALE_OFF
					&& data->usr_coord_trans.coord_type <= TRANS_OFF) {
				if (last_coord_type != (data->usr_coord_trans.coord_type - 4)) {
					//一次可取消多层坐标变换
					while (m_count > 0
							&& m_coord_param[m_count - 1]->coord_type
									== m_last_cancel_coord_cmd) {
						delete m_coord_param[m_count - 1];
						m_coord_param[m_count - 1] = NULL;
						m_count--;
					}
				}
				if (m_count > 0) {
					if (m_coord_param[m_count - 1]->coord_type
							!= (data->usr_coord_trans.coord_type - 4)) {
						//g_trace_info->PrintTrace(TRACE_ERROR, COORD_TRANSFER,
						//		"关闭的坐标变换与最近的坐标变换命令不匹配！");
						return 1;
					}
					m_last_cancel_coord_cmd =
							m_coord_param[m_count - 1]->coord_type;
					delete m_coord_param[m_count - 1];
					m_coord_param[m_count - 1] = NULL;
					m_count--;
				}
			} else {			//开启一个坐标转换命令
				if (m_count == MAX_COORD_TRANS) {
					//g_trace_info->PrintTrace(TRACE_ERROR, COORD_TRANSFER,
					//		"开启的坐标变换功能太多，已经达到上线！");
					return 1;
				}
				m_coord_param[m_count] = new UsrCoordTrans(
						data->usr_coord_trans);
				m_count++;
			}
			//计算总的坐标变换矩阵
			m_total_coord_frame.Init();
			//20140225, GongLihui,调整矩阵顺序，确保按NC代码中的顺序进行矩阵变换，解决CNC1139
			for (int i = 0; i < m_count; i++) {
				m_total_coord_frame = GetCertainTransFrame(m_coord_param[i])
						* m_total_coord_frame;
			}
		}

		//备份这次的坐标变换信息
		//20131210, GongLihui,暂时不用路径回退
//		int backup_count;
//		for(backup_count = 0; backup_count < MAX_COORD_TRANS_BACKUP; backup_count ++){
//			if(m_coord_info_backup[backup_count] == NULL){
//				break;
//			}
//		}
//		if(backup_count == MAX_COORD_TRANS_BACKUP -1){
//			g_trace_info->PrintTrace(TRACE_ERROR, COORD_TRANSFER,
//						"达到了坐标变换命令总数的上线！");
//			return 1;
//		}else{
//			m_coord_info_backup[backup_count] = new CoordInfoBackup(data->line_no,data->usr_coord_trans,m_total_coord_frame);
//		}

	}
//	printf("4:IJ:%f,%f\n",data->extra_mov_data.extra_data[EX_I],data->extra_mov_data.extra_data[EX_J]);

	//得到计算当前坐标系到机床坐标系的转换矩阵
	//20131120, GongLihui, If some axis' destination is not set by user in this line,
	//and the cs of this line is changed, the axis' destination should be transferred
	//to WCS first, because all the axis' destinations will be transferred to MCS after
//    InverseTransfer(data, ~data->axis_mov_data.mask,
//            m_compile_data.coord_info.coord_id);
	//保存当前起点的位置
	m_last_start_point.set_value(m_start_point);
	//保存当前坐标系下的坐标位置

	//开启RTCP功能
	if (data->tool_compensation_info.l_compensation_type == G43_4)
	{
		MACHINE_TYPE m_t = C_A;
		Vector2d angle_array;
		Vector3d workcoord_point;
		workcoord_point[0] = data->axis_mov_data.dest_pos[0];
		workcoord_point[1] = data->axis_mov_data.dest_pos[1];
		workcoord_point[2] = data->axis_mov_data.dest_pos[2];
		printf("workcoord_point: [%f], [%f], [%f] ---------\n", workcoord_point[0], workcoord_point[1] ,  workcoord_point[2] );
		angle_array(0) = data->axis_mov_data.dest_pos[3];
		angle_array(1) = data->axis_mov_data.dest_pos[4];
		Vector3d center_vector1, center_vector2;
		//第一个旋转中心相对刀尖的位移
		center_vector1(0) = 0;
		center_vector1(1) = 0.01;
		// 刀的长度
		//		center_vector1(2) = m_tool_compensation.m_h_code_length;
		center_vector1(2) = 0.06;
		// 第二个旋转中心坐标相对一个旋转中心的位移
		center_vector2 << 0.03,0.01,0;
		Vector3d rtcp_out = rtcp_algorithms(m_t , workcoord_point , angle_array,  center_vector1, center_vector2);
		data->axis_mov_data.dest_pos[0] = rtcp_out[0];
		data->axis_mov_data.dest_pos[1] = rtcp_out[1];
		data->axis_mov_data.dest_pos[2] = rtcp_out[2];
		printf("rtcp_out: [%f], [%f], [%f] ---------\n", rtcp_out[0], rtcp_out[1] ,  rtcp_out[2] );
	}

	for (int i = 0; i < MAX_AXIS_NUM; i++) {
		m_start_point[i] = data->axis_mov_data.dest_pos[i];
	}

	//输出当前坐标系下的终点位置
	memcpy(dest_pos->pos, data->axis_mov_data.dest_pos,
			sizeof(double) * MAX_AXIS_NUM);

	GetWorkCoordFrame(m_work_coord_frame, temp_coord_id, (uint64_t) -1);
	//得到总的变换矩阵
	if ((data->usr_coord_trans.coord_type != NO_COORD_TYPE
			|| (m_coord_id != temp_coord_id))
			|| data->coord_info.build_coord_flag >= 1) {
		//几何轴
		cur_coord_to_machine_frame[0] = m_work_coord_frame[0]
				* m_total_coord_frame;
		//其他轴、旋转轴们
		for (int i = 1; i < MAX_FRAME_NUM; i++) {
			cur_coord_to_machine_frame[i] = m_work_coord_frame[i];
		}
		m_coord_id = temp_coord_id;
	}

    //根据轨迹类型不同，得到终点、中间点，圆心等参数的机床坐标系下坐标，其中注意根据镜像的总轴数改变G02/G03,G42/G43
//	if(data->interpolation_flag){//TODO 20140310庞华冲，可以注掉这个条件
	if (data->interpolation_type == G00 || data->interpolation_type == G01) {
		//得到终点
		for (int i = 0; i < MAX_FRAME_NUM; i++) {
			if (i * 3 + 1 == MAX_AXIS_NUM) {   //MAX_AXIS_NUM==64的最后一组
				Pos dest_pos(data->axis_mov_data.dest_pos[i * 3], 0, 0);
				dest_pos = cur_coord_to_machine_frame[i] * dest_pos;
				//将终点值置回结果包
				data->axis_mov_data.dest_pos[i * 3] = dest_pos.m_x;
			} else if (i * 3 + 2 == MAX_AXIS_NUM) {   //MAX_AXIS_NUM==5的最后一组
				Pos dest_pos(data->axis_mov_data.dest_pos[i * 3],
						data->axis_mov_data.dest_pos[i * 3 + 1], 0);
				dest_pos = cur_coord_to_machine_frame[i] * dest_pos;
				//将终点值置回结果包
				data->axis_mov_data.dest_pos[i * 3] = dest_pos.m_x;
				data->axis_mov_data.dest_pos[i * 3 + 1] = dest_pos.m_y;
			} else if ((i + 1) * 3 == MAX_AXIS_NUM) {
				continue;
			} else {   //正常情况下
				Pos dest_pos(data->axis_mov_data.dest_pos[i * 3],
						data->axis_mov_data.dest_pos[i * 3 + 1],
						data->axis_mov_data.dest_pos[i * 3 + 2]);
				dest_pos = cur_coord_to_machine_frame[i] * dest_pos;
				//将终点值置回结果包
				data->axis_mov_data.dest_pos[i * 3] = dest_pos.m_x;
				data->axis_mov_data.dest_pos[i * 3 + 1] = dest_pos.m_y;
				data->axis_mov_data.dest_pos[i * 3 + 2] = dest_pos.m_z;
			}
		}

	} else if (data->interpolation_type == G02
			|| data->interpolation_type == G03
			|| data->interpolation_type == G02_4) {
		//看有没有缩放指令，若有缩放，同时又是G02/G03，则圆弧运动变为螺线运动，需要增加一个L圈数的量
		for (int i = 0; i < m_count; i++) {
			if (m_coord_param[i] != NULL) {
				if (m_coord_param[i]->coord_type == SCALE_ON) {
					//分两种情况，一种情况是各个轴上缩放比例相等；另外一种情况是各个轴上缩放比例不同
					if ((fabs(
							m_coord_param[i]->coord_param[3]
									- m_coord_param[i]->coord_param[4]) < ZERO)
							&& (data->coord_info.surface_flag == XY)) {
						//比例缩放时半径R值根据缩放比例进行相应的缩放
						if (data->extra_mov_data.CheckMask(EX_R)) {
							data->extra_mov_data.extra_data[EX_R] *=
									m_coord_param[i]->coord_param[3];
						}
						//各个轴上缩放比例相等，Q和R值根据比例进行缩放
						if (data->extra_mov_data.CheckMask(EX_Q)) {
							data->extra_mov_data.extra_data[EX_Q] *=
									m_coord_param[i]->coord_param[3];
						}
					} else if ((fabs(
							m_coord_param[i]->coord_param[4]
									- m_coord_param[i]->coord_param[5]) < ZERO)
							&& (data->coord_info.surface_flag == YZ)) {
						//比例缩放时半径R值根据缩放比例进行相应的缩放
						if (data->extra_mov_data.CheckMask(EX_R)) {
							data->extra_mov_data.extra_data[EX_R] *=
									m_coord_param[i]->coord_param[4];
						}
						//各个轴上缩放比例相等，Q和R值根据比例进行缩放
						if (data->extra_mov_data.CheckMask(EX_Q)) {
							data->extra_mov_data.extra_data[EX_Q] *=
									m_coord_param[i]->coord_param[4];
						}
					} else if ((fabs(
							m_coord_param[i]->coord_param[5]
									- m_coord_param[i]->coord_param[3]) < ZERO)
							&& (data->coord_info.surface_flag == ZX)) {
						//比例缩放时半径R值根据缩放比例进行相应的缩放
						if (data->extra_mov_data.CheckMask(EX_R)) {
							data->extra_mov_data.extra_data[EX_R] *=
									m_coord_param[i]->coord_param[5];
						}
						//各个轴上缩放比例相等，Q和R值根据比例进行缩放
						if (data->extra_mov_data.CheckMask(EX_Q)) {
							data->extra_mov_data.extra_data[EX_Q] *=
									m_coord_param[i]->coord_param[5];
						}
					} else {
						if (data->extra_mov_data.CheckMask(EX_Q)) {
							//如果给出Q值，则根据Q值计算L值，Q值作废
							//首先计算起点到圆心的半径值
							Vector end_point_vect(data->axis_mov_data.dest_pos);
							Vector arc_center_vect(
									data->extra_mov_data.extra_data);
							Vector start_to_center(
									m_last_start_point - arc_center_vect);
							Vector end_to_center(
									end_point_vect - arc_center_vect);
							Vector surface_vector(
									data->coord_info.surface_vector);

							double start_radius =
									(start_to_center
											- surface_vector
													* (start_to_center
															* surface_vector)).norm();
							double end_radius =
									(end_to_center
											- surface_vector
													* (end_to_center
															* surface_vector)).norm();

							data->extra_mov_data.extra_data[EX_L] =
									(int) (end_radius - start_radius)
											/ data->extra_mov_data.CheckMask(
													EX_Q);
							if (data->extra_mov_data.extra_data[EX_L] > 0.0) {
								data->extra_mov_data.extra_data[EX_L] += 1.0;
							} else if (data->extra_mov_data.extra_data[EX_L]
									> -ZERO) {
								data->extra_mov_data.extra_data[EX_L] = 1.0;
							} else {
								//g_trace_info->PrintTrace(TRACE_ERROR,
								//		TOOL_COMPENSATION, "%d行：圆锥或螺线参数指定错误！",
								//		data->sub_line_no);
//								CreateErrorInfo(PARAM_SPIRAL_PARAM_ERROR,
//										ERROR_LEVEL, CLEAR_BY_MCP_RESET, 0xffff,
//										data->sub_line_no);
								return PARAM_SPIRAL_PARAM_ERROR;
							}
							data->extra_mov_data.SetMask(EX_Q, 0);
							data->extra_mov_data.SetMask(EX_L, 1);
						} else if (!data->extra_mov_data.CheckMask(EX_L)) {
							//如果既没有给出Q也没有L，则为圆弧插补
							if (!(data->extra_mov_data.CheckMask(EX_I)
									|| data->extra_mov_data.CheckMask(EX_J)
									|| data->extra_mov_data.CheckMask(EX_K))) {
								//如果是圆弧插补给出R，则根据R计算I，J，K的值，然后进行缩放
								res = data->GeneratePath(m_last_start_point);
								if (res != ERROR_NONE) {
									return res;
								}
								//将R值的mask设置为零，之后不再用R值计算圆弧，改为圆心坐标（I，J，K）
								data->extra_mov_data.mask |= 0x07;
								data->path->GetMemberData(
										data->extra_mov_data.extra_data);
								data->extra_mov_data.SetMask(EX_R, 0);
								data->extra_mov_data.extra_data[EX_I] -=
										m_last_start_point[0];
								data->extra_mov_data.extra_data[EX_J] -=
										m_last_start_point[1];
								data->extra_mov_data.extra_data[EX_K] -=
										m_last_start_point[2];
								delete data->path;
								data->path = NULL;
							}
							data->extra_mov_data.extra_data[EX_L] = 1.0;
							data->extra_mov_data.SetMask(EX_L, 1);
						}
					}
				}
			}
		}

		//得到终点，中间点，圆心，(缩放时)半径增减值
		//得到终点结果包
		for (int i = 0; i < MAX_FRAME_NUM; i++) {
			if (i * 3 + 1 == MAX_AXIS_NUM) {   //MAX_AXIS_NUM==64的最后一组
				Pos dest_pos(data->axis_mov_data.dest_pos[i * 3], 0, 0);
				dest_pos = cur_coord_to_machine_frame[i] * dest_pos;
				//将终点值置回结果包
				data->axis_mov_data.dest_pos[i * 3] = dest_pos.m_x;
			} else if (i * 3 + 2 == MAX_AXIS_NUM) {   //MAX_AXIS_NUM==5的最后一组
				Pos dest_pos(data->axis_mov_data.dest_pos[i * 3],
						data->axis_mov_data.dest_pos[i * 3 + 1], 0);
				dest_pos = cur_coord_to_machine_frame[i] * dest_pos;
				//将终点值置回结果包
				data->axis_mov_data.dest_pos[i * 3] = dest_pos.m_x;
				data->axis_mov_data.dest_pos[i * 3 + 1] = dest_pos.m_y;
			} else if ((i + 1) * 3 == MAX_AXIS_NUM) {
				continue;
			} else {   //正常情况下
				Pos dest_pos(data->axis_mov_data.dest_pos[i * 3],
						data->axis_mov_data.dest_pos[i * 3 + 1],
						data->axis_mov_data.dest_pos[i * 3 + 2]);
				dest_pos = cur_coord_to_machine_frame[i] * dest_pos;
				//将终点值置回结果包
				data->axis_mov_data.dest_pos[i * 3] = dest_pos.m_x;
				data->axis_mov_data.dest_pos[i * 3 + 1] = dest_pos.m_y;
				data->axis_mov_data.dest_pos[i * 3 + 2] = dest_pos.m_z;
			}
		}

		//得到中间点结果包
		if (data->extra_mov_data.CheckMask(EX_I1)
				|| data->extra_mov_data.CheckMask(EX_J1)
				|| data->extra_mov_data.CheckMask(EX_K1)) {
			Pos middle_pos(data->extra_mov_data.extra_data[EX_I1],
					data->extra_mov_data.extra_data[EX_J1],
					data->extra_mov_data.extra_data[EX_K1]);
			middle_pos = cur_coord_to_machine_frame[0] * middle_pos; //中间点、法向量仅与前3轴有关
			//将中间点置回结果包
			data->extra_mov_data.extra_data[EX_I1] = middle_pos.m_x;
			data->extra_mov_data.extra_data[EX_J1] = middle_pos.m_y;
			data->extra_mov_data.extra_data[EX_K1] = middle_pos.m_z;
		}

		//IJ变换
		if (data->extra_mov_data.CheckMask(EX_I)
				|| data->extra_mov_data.CheckMask(EX_J)
				|| data->extra_mov_data.CheckMask(EX_K)) {
			//得到圆心结果包
			Vector centre_vec(data->extra_mov_data.extra_data[EX_I],
					data->extra_mov_data.extra_data[EX_J],
					data->extra_mov_data.extra_data[EX_K]);
			centre_vec = m_total_coord_frame.MultiVector(centre_vec);
			//将圆心置回结果包
			data->extra_mov_data.extra_data[EX_I] = centre_vec[0];
			data->extra_mov_data.extra_data[EX_J] = centre_vec[1];
			data->extra_mov_data.extra_data[EX_K] = centre_vec[2];
		}
	}

	//得到平面法向量结果包
	Vector surface_vector(data->coord_info.surface_vector[0],
			data->coord_info.surface_vector[1],
			data->coord_info.surface_vector[2]);
	surface_vector = cur_coord_to_machine_frame[0].MultiVector(surface_vector);
	//将中间点置回结果包
	surface_vector.normalize();
	data->coord_info.surface_vector[0] = surface_vector[0];
	data->coord_info.surface_vector[1] = surface_vector[1];
	data->coord_info.surface_vector[2] = surface_vector[2];

	//计算镜像轴总数，若为奇数个，则更改G02/G03，G41/G42
	int mirror_count = 0; //用于记录共针对多少个轴做镜像
	for (int i = 0; i < m_count; i++) {
		if (m_coord_param[i]->coord_type == MIRROR_ON) {
			for (int j = 0; j < 3; j++) {
				if (m_coord_param[i]->CheckMask(j)) {
					mirror_count++;
				}
			}
		}
	}
	if (mirror_count % 2 == 1) {	//奇数个镜像轴
		if (data->tool_compensation_info.r_compensation_type == G41) {
			data->tool_compensation_info.r_compensation_type = G42;
		} else if (data->tool_compensation_info.r_compensation_type == G42) {
			data->tool_compensation_info.r_compensation_type = G41;
		}
		//更改G02/G03
		if (data->interpolation_type == G02) {
			data->interpolation_type = G03;
		} else if (data->interpolation_type == G03) {
			data->interpolation_type = G02;
		}
	}

	//计算几何参数的模块挪到坐标变换之后，安全区域保护之前。2013-12-5,陈晓颖
//    if (g_compile_info.restart_phase == NON_RESTART) {
	res = m_compute_geometry->ComputeGeometry(data, m_start_point_update);
//    }else {//加工复位时，直线/圆弧插补均生成直线轨迹
//	    if(data->interpolation_flag != 0) {
//	        res = m_compute_geometry->ComputeGeometry(data, m_start_point_update);
//	    }
//	}

	//CNCC-505的更改，增加对螺旋轴的检查(谭世勇，2017.01.18)
		if (data->path != NULL) {
			Vector circle_normal_vector(data->coord_info.surface_vector[0],
					data->coord_info.surface_vector[1],
					data->coord_info.surface_vector[2]);    //加工圆的法向量
			if (data->interpolation_type == G02_4			//三维圆弧
					&& (circle_normal_vector * 				//螺旋轴上有轴移动
							(data->path->get_end_point() - data->path->get_start_point()) != 0)) {
				return UNSUPPORT_HELIX_AXIS;
			}
		}
	//END：CNCC-505的更改(谭世勇，2017.01.18)

#ifdef AE8100_TEST
	//如果是在测试模式下，将当前数据拷贝到测试坐标变换输出数据中
	memcpy(g_coord_transfer_data, data, sizeof(CompileData));
	g_coord_transfer_data->SavePathToData();
#endif
	if (res != ERROR_NONE) {
		return res;
	}

	//每行更新当前工件坐标系对于G54～G59的偏移
	UpdateTotalDisplace(data);
	for (int i = 0; i < MAX_AXIS_NUM; i++) {
		m_start_point_update[i] = 0.0;
	}
//	if (data->path != NULL) { //只有轴移动的指令才进行刀具位置记录
//		for (int i = 0; i < MAX_AXIS_NUM; i++) {
//			m_last_machine_point[i] = data->axis_mov_data.dest_pos[i]; // 将刀具位置记录
//		}
//	}

	/*添加圆弧过渡模块*/
	res = m_tool_compensator->ToolCompensate(data, m_start_point_update);
	for (int i = 0; i < MAX_AXIS_NUM; i++) {
		m_start_point[i] += m_start_point_update[i];
	}
	if (res != ERROR_NONE) {
		//计算几何参数时出错，返回错误代码
		//CreateErrorInfo((ErrorType)res, ERROR_LEVEL, CLEAR_BY_MCP_RESET, 0xffff, data->sub_line_no);
		return res;
	}

	//软件限位告警在执行时告警，所以此处不对判断结果进行处理
	//20131120, GongLihui, data is in machine cs, so uint matrix should be used
//	m_protection_zone_limit->CheckSoftLimit(&cur_coord_to_machine_frame, data);
	//m_protection_zone_limit->CheckSoftLimit(data);
//	if(res != ERROR_NONE){
//		CreateErrorInfo(DEST_POS_INVALID, ERROR_LEVEL, CLEAR_BY_MCP_RESET, 0xffff, data->sub_line_no);
//		return res;
//	}
	//安全区域告警在执行时告警，所以此处不对判断结果进行处理
	//20131120, GongLihui, data is in machine cs, so uint matrix should be used
//	res = m_protection_zone_limit->DoProtectionZoneLimit(&cur_coord_to_machine_frame, data, false);
	/*res = m_protection_zone_limit->DoProtectionZoneLimit(data, false);
	 if(res != ERROR_NONE) {
	 //安全区域到执行时告警，此处不报警
	 CreateErrorInfo((ErrorType)res, ERROR_LEVEL, CLEAR_BY_MCP_RESET, 0xffff, data->sub_line_no);
	 return res;
	 }
	 res = m_tool_compensator->ToolCompensate(data);
	 if (res != ERROR_NONE) {
	 return res;
	 }*/
	//只有绝对指令模式下才保存坐标系信息
	uint8_t coord_id = temp_coord_id;
	memcpy((char*) &m_compile_data, (char*) data, sizeof(CompileData));
	for (int i = 0; i < MAX_AXIS_NUM; i++) {
		m_compile_data.axis_mov_data.dest_pos[i] *= 1000;   //保存mm单位的轴位置
	}
	m_compile_data.coord_info.coord_id = coord_id;
	END:
//	g_trace_info->PrintTrace(TRACE_INFO, COORD_TRANSFER,
//			"<--CoordTransfer::Transfer");
//    gettimeofday(&stop,NULL);
//    diff.tv_sec = stop.tv_sec - start.tv_sec;
//    diff.tv_usec = stop.tv_usec - start.tv_usec;
//    if(diff.tv_usec < 0) {
//        diff.tv_usec += 1000000;
//        diff.tv_sec --;
//    }
//    printf("<--CoordTransfer::Transfer:%d,%d\n",(int)diff.tv_sec,(int)diff.tv_usec);
	return res;
}

//得到从工件坐标系到机床坐标系的转换矩阵//换成本地成员变量20140306pang
void CoordTransfer::GetWorkCoordFrame(Frame* frame, uint8_t coord_id,
		uint64_t mask, bool inverse_transfer) {
//	IdentValue ident_value;
	int8_t scale = inverse_transfer ? -1 : 1;
	int8_t axis_mask[MAX_AXIS_NUM];
	for (int index = 0; index < MAX_AXIS_NUM; index++) {
		if (mask & (0x1 << index)) {
			axis_mask[index] = scale;
		} else {
			axis_mask[index] = 0;
		}
	}
	if (coord_id == MACHINE_COORD) {
		for (int i = 0; i < MAX_FRAME_NUM; i++) {
			frame[i].Init();
		}
	} else if (coord_id > G5450_COORD) {
//		g_trace_info->PrintTrace(TRACE_ERROR, COORD_TRANSFER,
//				"No such coord id: %d", coord_id);
	} else {
		int coord_index = coord_id - G54_COORD;
		for (int i = 0; i < MAX_FRAME_NUM; i++) {
			double temp_point_1 = 0, temp_point_2 = 0, temp_point_3 = 0;
			if (i * 3 + 1 == MAX_AXIS_NUM) {   //MAX_AXIS_NUM==64的最后一组
				temp_point_1 = m_current_wcs_origin[(i * 3)
						+ coord_index * MAX_AXIS_NUM] * axis_mask[(i * 3)];
			} else if (i * 3 + 2 == MAX_AXIS_NUM) {   //MAX_AXIS_NUM==5的最后一组
				temp_point_1 = m_current_wcs_origin[(i * 3)
						+ coord_index * MAX_AXIS_NUM] * axis_mask[(i * 3)];
				temp_point_2 = m_current_wcs_origin[(i * 3) + 1
						+ coord_index * MAX_AXIS_NUM] * axis_mask[(i * 3) + 1];
			} else if ((i + 1) * 3 == MAX_AXIS_NUM) {
				continue;
			} else {   //正常情况下
				temp_point_1 = m_current_wcs_origin[(i * 3)
						+ coord_index * MAX_AXIS_NUM] * axis_mask[(i * 3)];
				temp_point_2 = m_current_wcs_origin[(i * 3) + 1
						+ coord_index * MAX_AXIS_NUM] * axis_mask[(i * 3) + 1];
				temp_point_3 = m_current_wcs_origin[(i * 3) + 2
						+ coord_index * MAX_AXIS_NUM] * axis_mask[(i * 3) + 2];
			}
			frame[i].assign(
					Frame::MovFrame(temp_point_1, temp_point_2, temp_point_3));
		}
	}
}

//根据坐标变换参数得到特定的坐标变换矩阵
Frame CoordTransfer::GetCertainTransFrame(UsrCoordTrans* usr_coord_trans) {
	double* temp_param = usr_coord_trans->coord_param;
	double trans_x = 0, trans_y = 0, trans_z = 0;
	switch (usr_coord_trans->coord_type) {
	case SCALE_ON:
		return Frame::ScaleFrame(temp_param[0], temp_param[1], temp_param[2],
				temp_param[3], temp_param[4], temp_param[5]);
	case MIRROR_ON:
		return Frame::MirrorFrame(usr_coord_trans->CheckMask(0),
				usr_coord_trans->CheckMask(1), usr_coord_trans->CheckMask(2),
				temp_param[0], temp_param[1], temp_param[2]);
	case ROTATE_ON:
		return Frame::RotFrame(temp_param[0], temp_param[1], temp_param[2],
				temp_param[3], temp_param[4], temp_param[5], temp_param[6]);
	case TRANS_ON:
		if (usr_coord_trans->CheckMask(0)) {
			trans_x = temp_param[0];
		}
		if (usr_coord_trans->CheckMask(1)) {
			trans_y = temp_param[1];
		}
		if (usr_coord_trans->CheckMask(2)) {
			trans_z = temp_param[2];
		}
		return Frame::MovFrame(trans_x, trans_y, trans_z);
	default:
		return Frame();
	}
}

//G92建立工件坐标系、G53建立局部坐标系。将新坐标系的原点偏置赋给成员变量build_cs_origin[]
int CoordTransfer::BuildCoordSys(CompileData* data) {
	if (data->coord_info.build_coord_flag >= 1
			&& data->coord_info.build_coord_flag <= 4) {
		//预备
		Frame cur2mcs_b4_build[MAX_FRAME_NUM];   //建立坐标系前，当前工件坐标系向机床坐标系转换的矩阵
		Frame mcs2cur_aft_build[MAX_FRAME_NUM];	//建立坐标系后，系机床坐标系向当前工件坐标转换的矩阵
		Frame cur2cur[MAX_FRAME_NUM];		//建立坐标系前后，工件坐标系的转换矩阵
		GetWorkCoordFrame(cur2mcs_b4_build, m_compile_data.coord_info.coord_id,
				(uint64_t) -1);

		if (data->coord_info.build_coord_flag == 1) {
			//G92建立工件坐标系
			for (int i = 0; i < MAX_AXIS_NUM; i++) {
				if (data->coord_info.CheckMask(i)) {		//下式中，dest_pos是机床坐标系
					m_build_wcs_origin[i] =
							m_compile_data.axis_mov_data.dest_pos[i] / 1000
									- data->coord_info.build_coord_dest[i]
											/ 1000;
				}
			}

			//计算G92新建的坐标系与上一个工件坐标系的平移矢量
			for (int i = 0; i < MAX_AXIS_NUM; i++) {
				if (data->coord_info.CheckMask(i)) {
					int j = i
							+ MAX_AXIS_NUM
									* (m_compile_data.coord_info.coord_id
											- G54_COORD);
					m_wcs_displace[i] = m_build_wcs_origin[i]
							- m_reserve_wcs_origin[j];
					m_exofs_mask |= (1 << i);        //G92使用的mask
				}
			}
//        printf("%f,%f,%f\n",m_build_wcs_origin[0],m_reserve_wcs_origin[0],m_wcs_displace[0]);
			//计算新的工件坐标系偏置原点
			for (int i = 0; i < MAX_AXIS_NUM * 56; i++) {
				m_current_wcs_origin[i] = m_wcs_displace[i % MAX_AXIS_NUM]
						+ m_reserve_wcs_origin[i];
			}

			//将传下来的数据包中，coord_info.build_wcs_mask的值改为G92的mask，传给下位机。
			data->coord_info.build_wcs_mask = m_exofs_mask;

		} else if (data->coord_info.build_coord_flag == 2) {
			//G52的情形，使新坐标系的原点成为指定坐标
			for (int i = 0; i < MAX_AXIS_NUM; i++) {
				if (data->coord_info.CheckMask(i)) {
					m_G52_differ[i] = data->coord_info.build_coord_dest[i]
							/ 1000.0;
				}
			}
			for (int i = 0; i < MAX_AXIS_NUM * 56; i++) {
				m_current_wcs_origin[i] = m_reserve_wcs_origin[i];
				//G52后仍然要加上G500或G92的偏置偏移
				m_current_wcs_origin[i] += m_wcs_displace[i % MAX_AXIS_NUM];
//				if (data->coord_info.CheckMask(i % MAX_AXIS_NUM)) {
//					m_current_wcs_origin[i] +=
//							data->coord_info.build_coord_dest[i % MAX_AXIS_NUM]
//									/ 1000.0;
//				}
				//dyb 2018.09.18 CNCC-1025 再次调用G52时，未使用的轴应沿用上次的G52偏置，之前的代码相当于对没有使用的轴的G52偏置置零
				m_current_wcs_origin[i] += m_G52_differ[i % MAX_AXIS_NUM];
			}

		} else if (data->coord_info.build_coord_flag == 3) {
			//G10的情形
			int cs_id = CH_CS_WORKPIECE_OFFSET;
			int ext_cs_id = CH_EXT_CS_WORKPIECE_OFFSET;
			if (data->axis_data_mode.absolute_flag == ABOSLUTE_CMD) { //绝对指令下G10数值为新坐标系原点
				if (data->para_entry.para_entry_id == cs_id) {
					for (int i = 0; i < MAX_AXIS_NUM; i++) {
						if (data->para_entry.CheckMask(i)) {
							int j = i
									+ MAX_AXIS_NUM
											* (data->para_entry.para_entry_index
													- G54_COORD);
							m_reserve_wcs_origin[j] =
									data->para_entry.para_entry_values[i]
											/ 1000;
						}
					}
				} else if (data->para_entry.para_entry_id == ext_cs_id) {
					for (int i = 0; i < MAX_AXIS_NUM; i++) {
						if (data->para_entry.CheckMask(i)) {
							int j = i
									+ MAX_AXIS_NUM
											* (data->para_entry.para_entry_index
													- 1 + G59_COORD);
							m_reserve_wcs_origin[j] =
									data->para_entry.para_entry_values[i]
											/ 1000;
						}
					}
				}
			} else {        //增量指令下G10数值为新坐标系相对原坐标系原点的增量
				if (data->para_entry.para_entry_id == cs_id) {
					for (int i = 0; i < MAX_AXIS_NUM; i++) {
						if (data->para_entry.CheckMask(i)) {
							int j = i
									+ MAX_AXIS_NUM
											* (data->para_entry.para_entry_index
													- G54_COORD);
							m_reserve_wcs_origin[j] +=
									data->para_entry.para_entry_values[i]
											/ 1000;
							data->para_entry.para_entry_values[i] =
									m_reserve_wcs_origin[j] * 1000;
						}
					}
				} else if (data->para_entry.para_entry_id == ext_cs_id) {
					for (int i = 0; i < MAX_AXIS_NUM; i++) {
						if (data->para_entry.CheckMask(i)) {
							int j = i
									+ MAX_AXIS_NUM
											* (data->para_entry.para_entry_index
													- 1 + G59_COORD);
							m_reserve_wcs_origin[j] +=
									data->para_entry.para_entry_values[i]
											/ 1000;
							data->para_entry.para_entry_values[i] =
									m_reserve_wcs_origin[j] * 1000;
						}
					}
				}
			}
			//计算新的工件坐标系偏置原点
			for (int i = 0; i < MAX_AXIS_NUM * 56; i++) {
				m_current_wcs_origin[i] = m_wcs_displace[i % MAX_AXIS_NUM]
						+ m_reserve_wcs_origin[i];
			}
			//更新到变量表中，使得坐标系的变更立即生效20151112
			double* cs_value = GetSysVariable(
					"CH_CS_WORKPIECE_OFFSET", m_channel_index).d_ptr;
			double* ext_cs_value = GetSysVariable(
					"CH_EXT_CS_WORKPIECE_OFFSET", m_channel_index).d_ptr;
			for (int i = 0; i < 6; i++) {
				for (int j = 0; j < 3; j++) {
					*(cs_value + i * 3 + j) =
							m_reserve_wcs_origin[MAX_AXIS_NUM * i + j] * 1000.0;
				}
			}
			for (int i = 0; i < 50; i++) {
				for (int j = 0; j < 3; j++) {
					*(ext_cs_value + i * 3 + j) =
							m_reserve_wcs_origin[MAX_AXIS_NUM * (i + 6) + j]
									* 1000.0;
				}
			}
		} else if (data->coord_info.build_coord_flag == 4) {
			//G92.1的情形
			double *value = GetSysVariable(
					"CH_CS_WORKPIECE_OFFSET", m_channel_index).d_ptr;
			double *ext_value = GetSysVariable(
					"CH_EXT_CS_WORKPIECE_OFFSET", m_channel_index).d_ptr;
			double *exof_value = GetSysVariable(
					"CH_EXOFS_OFFSET", m_channel_index).d_ptr;
			//没有指定复位的轴的原点，恢复为内存中系统参数表的数值
			if (value != NULL && ext_value != NULL && exof_value != NULL) {
				for (int i = 0; i < 3; i++) {
					if (data->coord_info.CheckMask(i)) {
						m_wcs_displace[i] = exof_value[i] / 1000;	//清除G92的移动矢量
						m_exofs_mask &= ~(1 << i);		//清除G92使用的mask
						for (int j = 0; j < 6; j++) {//CNCC-478 zhaonannan 取得系统原点坐标的间隔修改为MAX_AXIS_NUM
							m_current_wcs_origin[j * MAX_AXIS_NUM + i] = value[j
									* MAX_AXIS_NUM + i] / 1000
									+ m_wcs_displace[i];
						}

						for (int j = 6; j < 56; j++) {
							m_current_wcs_origin[j * MAX_AXIS_NUM + i] =
									ext_value[(j - 6) * MAX_AXIS_NUM + i] / 1000
											+ m_wcs_displace[i];
						}
					}
				}
			} else {
//				CreateErrorInfo(READ_CONFIG_DATA_FAILED, ERROR_LEVEL,
//						CLEAR_BY_MCP_RESET);
				return READ_CONFIG_DATA_FAILED;
			}

			//将传下来的数据包中，coord_info.build_wcs_mask的值改为G92的mask，传给下位机。
			data->coord_info.build_wcs_mask = m_exofs_mask;
			//printf("smalg build wcs:%ld\n", data->coord_info.build_wcs_mask);

		}

		//处理m_start_point[]
		GetWorkCoordFrame(mcs2cur_aft_build, data->coord_info.coord_id, 0x0f,
				true);
		for (int i = 0; i < MAX_FRAME_NUM; i++) {
			cur2cur[i] = cur2mcs_b4_build[i] * mcs2cur_aft_build[i];
			if (i * 3 + 1 == MAX_AXIS_NUM) {   //MAX_AXIS_NUM==64的最后一组
				Pos dest_pos(data->axis_mov_data.dest_pos[i * 3], 0, 0);
				dest_pos = cur2cur[i] * dest_pos;
				//将终点值置回结果包
				m_start_point[i * 3] = dest_pos.m_x;
			} else if (i * 3 + 2 == MAX_AXIS_NUM) {   //MAX_AXIS_NUM==5的最后一组
				Pos dest_pos(data->axis_mov_data.dest_pos[i * 3],
						data->axis_mov_data.dest_pos[i * 3 + 1], 0);
				dest_pos = cur2cur[i] * dest_pos;
				//将终点值置回结果包
				m_start_point[i * 3] = dest_pos.m_x;
				m_start_point[i * 3 + 1] = dest_pos.m_y;
			} else if ((i + 1) * 3 == MAX_AXIS_NUM) {
				continue;
			} else {   //正常情况下
				Pos dest_pos(data->axis_mov_data.dest_pos[i * 3],
						data->axis_mov_data.dest_pos[i * 3 + 1],
						data->axis_mov_data.dest_pos[i * 3 + 2]);
				dest_pos = cur2cur[i] * dest_pos;
				//将终点值置回结果包
				m_start_point[i * 3] = dest_pos.m_x;
				m_start_point[i * 3 + 1] = dest_pos.m_y;
				m_start_point[i * 3 + 2] = dest_pos.m_z;
			}
		}
	}
	return ERROR_NONE;
}

//获取加工平面法向量
void CoordTransfer::GetSurfaceVector(CompileData* data) {
	//根据平面标志判断平面的法向量
	switch (data->coord_info.surface_flag) {
	case XY: {
		data->coord_info.surface_vector[0] = 0.0;
		data->coord_info.surface_vector[1] = 0.0;
		data->coord_info.surface_vector[2] = 1.0;

		if ((data->axis_mov_data.mask & 0x03) != 0) {
			data->has_arc_end_point = true;
		} else {
			data->has_arc_end_point = false;
		}
	}
		break;
	case ZX: {
		data->coord_info.surface_vector[0] = 0.0;
		data->coord_info.surface_vector[1] = 1.0;
		data->coord_info.surface_vector[2] = 0.0;

		if ((data->axis_mov_data.mask & 0x05) != 0) {
			data->has_arc_end_point = true;
		} else {
			data->has_arc_end_point = false;
		}
	}
		break;
	case YZ: {
		data->coord_info.surface_vector[0] = 1.0;
		data->coord_info.surface_vector[1] = 0.0;
		data->coord_info.surface_vector[2] = 0.0;

		if ((data->axis_mov_data.mask & 0x06) != 0) {
			data->has_arc_end_point = true;
		} else {
			data->has_arc_end_point = false;
		}
	}
		break;
	default:
		break;
	}
}

//数据清零
int CoordTransfer::Reset() {	//每次编译新程序时重置本模块的信息
//	g_trace_info->PrintTrace(TRACE_INFO, COORD_TRANSFER,
//			"-->CoordTransfer::Reset");
	int res = ERROR_NONE;
	for (int i = 0; i < MAX_COORD_TRANS; i++) {
		if (m_coord_param[i] != NULL) {
			delete m_coord_param[i];
			m_coord_param[i] = NULL;
		}
	}

	for (int i = 0; i < MAX_COORD_TRANS_BACKUP; i++) {
		if (m_coord_info_backup[i] != NULL) {
			delete m_coord_info_backup[i];
			m_coord_info_backup[i] = NULL;
		}
	}
	res = ResetWCSOrigin();	//消除G52的影响，但保留G92的影响
	if(res != ERROR_NONE) {
		return res;
	}
	for (int i = 0; i < MAX_AXIS_NUM; i++) {	//清除记录的G52移动矢量
		m_G52_differ[i] = 0;
	}
	m_total_coord_frame.Init();
	for (int i = 0; i < MAX_FRAME_NUM; i++) {
		m_work_coord_frame[i].Init();
		cur_coord_to_machine_frame[i].Init();
	}

	m_compute_geometry->Reset();
	m_tool_compensator->Reset();
	//m_protection_zone_limit->Reset();
	//m_tool_compensator->Reset();
	m_count = 0;
	m_last_cancel_coord_cmd = NO_COORD_TYPE;
	for (int i = 0; i < 3; i++) {
		m_build_wcs_origin[i] = 0;
//        m_wcs_displace[i] = 0;
	}
	m_compile_data.Init();

	//复位之后默认的坐标系是G54坐标系
	m_coord_id = m_compile_data.coord_info.coord_id = G54_COORD;
	//获取正在加工的当前位置，从实时数据中获取的是机床坐标系的位置，转化为G54坐标系下的位置
	for (int i = 0; i < MAX_AXIS_NUM; i++) {
		//获取机床坐标系下的位置
		m_start_point[i] = m_realtime_state->cur_pos.pos[i] / 1000.0;
		m_start_point_update[i] = 0.0;
	}
	InverseTransfer(m_start_point, (uint64_t) -1, MACHINE_COORD, G54_COORD);
	//当前坐标系到机床坐标系的转换坐标需要重新计算，即从G54转到机床坐标系的转换矩阵
	GetWorkCoordFrame(cur_coord_to_machine_frame, G54_COORD, (uint64_t) -1);

	m_last_AP = 0.0;
	m_last_RP = 0.0;
	m_is_RP_inc = false;
	m_is_AP_inc = false;
//	g_trace_info->PrintTrace(TRACE_INFO, COORD_TRANSFER,
//			"<--CoordTransfer::Reset");
	return res;
}

//将本模块中工件坐标系的原点偏置恢复到G92状态
int CoordTransfer::ResetWCSOrigin() {
	//Reset时将数据库中工件坐标系原点拷贝到本地，避免直接修改系统参数
	double *value = GetSysVariable("CH_CS_WORKPIECE_OFFSET", m_channel_index).d_ptr;
	double *ext_value = GetSysVariable(
			"CH_EXT_CS_WORKPIECE_OFFSET", m_channel_index).d_ptr;
	double *exof_value = GetSysVariable("CH_EXOFS_OFFSET", m_channel_index).d_ptr;//EXOFS，外部工件原点偏置
	if (value != NULL && ext_value != NULL && exof_value != NULL) {
		for (int i = 0; i < MAX_AXIS_NUM * 6; i++) {
			uint32_t update_index = m_channel_config->axis_map.map_axis_frm_origin[i
					% MAX_AXIS_NUM];
			if (update_index < MAX_AXIS_NUM) {
				update_index += i / MAX_AXIS_NUM * MAX_AXIS_NUM;
				m_reserve_wcs_origin[update_index] = value[i] / 1000;
			}
		}
		for (int i = MAX_AXIS_NUM * 6; i < MAX_AXIS_NUM * 56; i++) {
			uint32_t update_index = m_channel_config->axis_map.map_axis_frm_origin[i
					% MAX_AXIS_NUM];
			if (update_index < MAX_AXIS_NUM) {
				update_index += i / MAX_AXIS_NUM * MAX_AXIS_NUM;
				m_reserve_wcs_origin[update_index] =
						ext_value[i - 6 * MAX_AXIS_NUM] / 1000;
			}
		}
        for (int i = 0; i < MAX_AXIS_NUM; i++) {
            if ((m_exofs_mask & (1 << i)) == 0) {
                //如果某个轴没有G92，那么复位的时候再读一次EXOFS
                m_wcs_displace[i] = exof_value[i] / 1000;
            }
        }
	} else {
//		CreateErrorInfo(READ_CONFIG_DATA_FAILED, ERROR_LEVEL,
//				CLEAR_BY_MCP_RESET);
		return READ_CONFIG_DATA_FAILED;
	}
	for (int i = 0; i < MAX_AXIS_NUM * 56; i++) {
		uint32_t update_index = m_channel_config->axis_map.map_axis_frm_origin[i
				% MAX_AXIS_NUM];
		if (update_index < MAX_AXIS_NUM) {
			update_index += i / MAX_AXIS_NUM * MAX_AXIS_NUM;
			m_current_wcs_origin[update_index] =
					m_reserve_wcs_origin[update_index]
							+ m_wcs_displace[update_index % MAX_AXIS_NUM];
		}
	}
	//初始化工件坐标系总偏置（已带外部偏置）
	double* wc_total_value = GetSysVariable("WCTOTAL_OFFSET",
			m_channel_index).d_ptr;
	if (wc_total_value != NULL) {
		for (int i = 0; i < MAX_AXIS_NUM; i++) {
			uint32_t update_index = m_channel_config->axis_map.map_axis_frm_origin[i];
			if (update_index < MAX_AXIS_NUM) {
				*(wc_total_value + i) = m_current_wcs_origin[update_index]
						* 1000;
			}
		}
	} else {
//		CreateErrorInfo(READ_CONFIG_DATA_FAILED, ERROR_LEVEL,
//				CLEAR_BY_MCP_RESET);
		return READ_CONFIG_DATA_FAILED;
	}
	return ERROR_NONE;
}

//处理增量指令G91，将增量值转化成绝对值
void CoordTransfer::ProcessIncrementCmd(CompileData* data) {
	//如果是增量指令，需要在增量指令的基础上加上起点位置
	//处理坐标变化指令中的长度参数
	if (data->usr_coord_trans.coord_type > NO_COORD_TYPE
			&& data->usr_coord_trans.coord_type < ALL_COORD_OFF) {
		for (int i = 0; i < 3; i++) {
			data->usr_coord_trans.coord_param[i] += m_start_point[i];
		}
	}
	//处理终点坐标
	for (int32_t i = 0; i < MAX_AXIS_NUM; i++) {
		//只有此行指定位置值的轴才处理
		if (data->axis_mov_data.mask & (0x1 << i)) {
			data->axis_mov_data.dest_pos[i] += m_start_point[i];
		} else {
			data->axis_mov_data.dest_pos[i] = m_start_point[i];
		}
	}

	//只有在三维圆弧的时候才会给出中间点坐标，在此需要根据增量模式计算中间点
	if (data->interpolation_type == G02_4) {
		data->extra_mov_data.extra_data[EX_I1] += m_start_point[0];
		data->extra_mov_data.extra_data[EX_J1] += m_start_point[1];
		data->extra_mov_data.extra_data[EX_K1] += m_start_point[2];
	}
}

//计算当行相对G54～G59的总偏移，并回填到data
int CoordTransfer::UpdateTotalDisplace(CompileData* data) {
/*	uint8_t coord_id = 0;
	if (data->coord_info.coord_id > MACHINE_COORD) {
		coord_id = data->coord_info.coord_id;
	} else {
		//修复G92偏置对G53无效的bug。20160425庞
		IdentValue ident_value = GetSysVariable("BUFG", m_channel_index);
		coord_id = (*(ident_value.i_ptr + 13) - G53) / 10;
	}
	*/
	IdentValue ident_value = GetSysVariable("WCTOTAL_OFFSET",
			m_channel_index);
	if (ident_value.d_ptr != NULL) {
		for (int i = 0; i < MAX_AXIS_NUM; i++) {
			int j = i
					+ MAX_AXIS_NUM
							* (data->coord_info.coord_id - G54_COORD);//当前工件坐标系的对应轴序号
			data->coord_info.wcs_offset_differ[i] = m_current_wcs_origin[j]
					- m_reserve_wcs_origin[j];
			*(ident_value.d_ptr + i) = m_current_wcs_origin[j] * 1000;//更新工件坐标系总偏置
		}
	} else {
//		CreateErrorInfo(READ_CONFIG_DATA_FAILED, ERROR_LEVEL,
//				CLEAR_BY_MCP_RESET);
		return READ_CONFIG_DATA_FAILED;
	}
//    cout<<"\n***************调试打印***********"<<endl;
//    printf(":::differ: %f,%f,%f\n",
//            data->coord_info.wcs_offset_differ[0],\
//            data->coord_info.wcs_offset_differ[1],\
//            data->coord_info.wcs_offset_differ[2]);
//    printf(":::m_current_wcs: %f,%f,%f\n",
//            m_current_wcs_origin[0],\
//            m_current_wcs_origin[1],\
//            m_current_wcs_origin[2]);
//    printf(":::m_RESEVE_wcs: %f,%f,%f\n",
//            m_reserve_wcs_origin[0],\
//            m_reserve_wcs_origin[1],\
//            m_reserve_wcs_origin[2]);
//    cout<<"***************over***********"<<endl;
	return ERROR_NONE;
}

//处理极坐标指令
void CoordTransfer::ProcessPolarCoord(CompileData* data) {
	//首先处理极坐标加工平面标志
	if (data->coord_info.surface_flag != m_last_surface_flag) {
		m_last_surface_flag = data->coord_info.surface_flag;
		switch (data->coord_info.surface_flag) {
		case XY: {
			m_axis_1 = 0;
			m_axis_2 = 1;
			m_axis_3 = 2;
		}
			break;
		case YZ: {
			m_axis_1 = 1;
			m_axis_2 = 2;
			m_axis_3 = 0;
		}
			break;
		default: {
			m_axis_1 = 2;
			m_axis_2 = 0;
			m_axis_3 = 1;
		}
			break;
		}
	}

	double AP_inc = m_last_AP;
	//处理G90/G91指令
	if (data->axis_data_mode.absolute_flag == INCREMENTAL_CMD) {
		//增量指令，G91
		if ((data->extra_mov_data.mask & (1 << EX_RP)) != 0) {
			m_is_RP_inc = true;
			m_last_RP = data->extra_mov_data.extra_data[EX_RP];
		} else {
			//增量模式下如果不指定极径，极径马上变为非增量，极坐标中心为工件坐标系原点
			m_is_RP_inc = false;
		}
		if ((data->extra_mov_data.mask & (1 << EX_AP)) != 0) {
			m_is_AP_inc = true;
			AP_inc = data->extra_mov_data.extra_data[EX_AP];
		} else {
			if (m_is_AP_inc) {
				AP_inc = m_last_AP;
			}
			//没有极角也没有极径时，极角也不增加20160128庞
			if (!data->extra_mov_data.CheckMask(EX_RP)) {
				m_is_AP_inc = false;
			}
		}
		if (data->axis_mov_data.CheckMask(m_axis_3) == 1) {
			//计算除了极坐标平面的轴之外的其他轴的终点坐标
			data->axis_mov_data.dest_pos[m_axis_3] += m_start_point[m_axis_3];
		} else {
			data->axis_mov_data.dest_pos[m_axis_3] = m_start_point[m_axis_3];
		}
		for (int i = 3; i < MAX_AXIS_NUM; i++) {
			if (data->axis_mov_data.CheckMask(i)) {
				data->axis_mov_data.dest_pos[i] += m_start_point[i];
			} else {
				data->axis_mov_data.dest_pos[i] = m_start_point[i];
			}
		}
	} else {
		//非增量指令，G90
		if ((data->extra_mov_data.mask & (1 << EX_RP)) != 0) {
			m_last_RP = data->extra_mov_data.extra_data[EX_RP];
		}
		//只要在G90指令下，极径一定为非增量
		m_is_RP_inc = false;

		if ((data->extra_mov_data.mask & (1 << EX_AP)) != 0) {
			AP_inc = data->extra_mov_data.extra_data[EX_AP];
		}
		//只要在G90指令下，极角一定为非增量20160128庞
		m_is_AP_inc = false;
	}

	if (m_is_AP_inc) {
		//如果极角为增量指令，则在当前角度加增量为旋转之后的角度
		m_last_AP += AP_inc;
	} else {
		//如果极角为绝对指令，则指定角度即为绝对角度
		m_last_AP = AP_inc;
	}
	if (m_is_RP_inc) {
		//如果半径为增量指令，则极坐标中心为起点坐标
		data->axis_mov_data.dest_pos[m_axis_1] = m_start_point[m_axis_1]
				+ m_last_RP * cos(m_last_AP);
		data->axis_mov_data.dest_pos[m_axis_2] = m_start_point[m_axis_2]
				+ m_last_RP * sin(m_last_AP);
	} else {
		//如果半径为绝对指令，则极坐标中心为工件坐标系原点
		data->axis_mov_data.dest_pos[m_axis_1] = m_last_RP * cos(m_last_AP);
		data->axis_mov_data.dest_pos[m_axis_2] = m_last_RP * sin(m_last_AP);
	}
	if (((data->extra_mov_data.mask & (1 << EX_RP)) != 0) ||
			((data->extra_mov_data.mask & (1 << EX_AP)) != 0)) { //只要用户指定了极径或极角，暂时置1，表示以用户指定为准
		data->axis_mov_data.SetMask(m_axis_1);
		data->axis_mov_data.SetMask(m_axis_2);
	}
}

//将给定的坐标值从指定的原来坐标系转换到新的坐标系中
void CoordTransfer::InverseTransfer(double point[MAX_AXIS_NUM], uint64_t mask,
		uint8_t origin_coord_id, uint8_t dest_coord_id) {
	//get the transfer matrix of transferring from origin_coord_id to current cs
	Frame origin_to_mcs[MAX_FRAME_NUM];
	Frame mcs_to_cur_cs[MAX_FRAME_NUM];
	GetWorkCoordFrame(origin_to_mcs, origin_coord_id, mask);
	GetWorkCoordFrame(mcs_to_cur_cs, dest_coord_id, mask, true);
	Frame work_coord_frame[MAX_FRAME_NUM];
	for (int i = 0; i < MAX_FRAME_NUM; i++) {
		work_coord_frame[i] = origin_to_mcs[i] * mcs_to_cur_cs[i];
	}

	//将终点值置回结果包20160921pang（以下假设不知MAX_AXIS_NUM是否被3整除）
	for (int i = 0; i < MAX_FRAME_NUM; i++) {
		if (i * 3 + 1 == MAX_AXIS_NUM) {   //MAX_AXIS_NUM==64的最后一组
			Pos dest_pos(point[i * 3], 0, 0);
			dest_pos = work_coord_frame[i] * dest_pos;
			point[i * 3] = dest_pos.m_x;
		} else if (i * 3 + 2 == MAX_AXIS_NUM) {   //MAX_AXIS_NUM==5的最后一组
			Pos dest_pos(point[i * 3], point[i * 3 + 1], 0);
			dest_pos = work_coord_frame[i] * dest_pos;
			point[i * 3] = dest_pos.m_x;
			point[i * 3 + 1] = dest_pos.m_y;
		} else if ((i + 1) * 3 == MAX_AXIS_NUM) {
			continue;
		} else {   //正常情况下
			Pos dest_pos(point[i * 3], point[i * 3 + 1], point[i * 3 + 2]);
			dest_pos = work_coord_frame[i] * dest_pos;
			point[i * 3] = dest_pos.m_x;
			point[i * 3 + 1] = dest_pos.m_y;
			point[i * 3 + 2] = dest_pos.m_z;
		}
	}
}

//重设本模块的起点
int CoordTransfer::UpdateStartPoint(double* pos) {
	int res = ERROR_NONE;
	//保存当前的终点坐标，作为下一个程序段的起点
	for (int index = 0; index < MAX_AXIS_NUM; index++) {
		m_start_point[index] = pos[index];//单位m
		m_start_point_update[index] = 0.;//20160918庞，重设起点时也要消除刀补影响，否则加工复位起点可能不对
	}
	InverseTransfer(pos, 0xF, m_coord_id, MACHINE_COORD);
	//调用其他模块重设起点
	res = m_compute_geometry->UpdateStartPoint(pos);
	return res;
}

//从g_realtime_state.cur_pos到工件坐标系
void CoordTransfer::RealtimePosInverse2WC(CompileData* data) {
	//先取当前机床位置，单位转为m
	for (int i = 0; i < MAX_AXIS_NUM; i++) {
		data->axis_mov_data.dest_pos[i] = m_realtime_state->cur_pos.pos[i]
				/ 1000.0;
	}
	//转到工件坐标系下，单位m
	InverseTransfer(
			data->axis_mov_data.dest_pos, 0x1f,
			MACHINE_COORD,
			data->coord_info.coord_id);
	//单位转为mm,减去刀具补偿
	IdentValue ident_tool_vec = GetSysVariable("TOOL_VECTOR", m_channel_index);
	for (int i = 0; i < MAX_AXIS_NUM; i++) {
		data->axis_mov_data.dest_pos[i] *= 1000.0;
		if (data->g_temporary_cmd != G53) {
			data->axis_mov_data.dest_pos[i] -= *(ident_tool_vec.d_ptr + i);
		}
	}
}

//返回指定轴当前G52偏置值
double CoordTransfer::GetCurG52Diff(int index){
	if(index >=0  && index <MAX_AXIS_NUM)
		return m_G52_differ[index];
	return 0.0;
}

//设置本模块的通道号
void CoordTransfer::SetChannelIndex(int channel_index, NCCSMChannelConfig* config) {
	m_channel_index = channel_index;
	m_channel_config = config;
//	m_compute_geometry->SetChannelIndex(m_channel_index);
	m_compile_data.SetChannelIndex(m_channel_index);
}

CoordInfoBackup::~CoordInfoBackup() {
}

//其次矩阵类:Frame非内联函数的实现
Frame operator*(const Frame& lhs, const Frame& rhs) {
	return Frame(
			lhs.m_Xx * rhs.m_Xx + lhs.m_Yx * rhs.m_Xy + lhs.m_Zx * rhs.m_Xz,
			lhs.m_Xy * rhs.m_Xx + lhs.m_Yy * rhs.m_Xy + lhs.m_Zy * rhs.m_Xz,
			lhs.m_Xz * rhs.m_Xx + lhs.m_Yz * rhs.m_Xy + lhs.m_Zz * rhs.m_Xz,
			lhs.m_Xx * rhs.m_Yx + lhs.m_Yx * rhs.m_Yy + lhs.m_Zx * rhs.m_Yz,
			lhs.m_Xy * rhs.m_Yx + lhs.m_Yy * rhs.m_Yy + lhs.m_Zy * rhs.m_Yz,
			lhs.m_Xz * rhs.m_Yx + lhs.m_Yz * rhs.m_Yy + lhs.m_Zz * rhs.m_Yz,
			lhs.m_Xx * rhs.m_Zx + lhs.m_Yx * rhs.m_Zy + lhs.m_Zx * rhs.m_Zz,
			lhs.m_Xy * rhs.m_Zx + lhs.m_Yy * rhs.m_Zy + lhs.m_Zy * rhs.m_Zz,
			lhs.m_Xz * rhs.m_Zx + lhs.m_Yz * rhs.m_Zy + lhs.m_Zz * rhs.m_Zz,
			lhs.m_Xx * rhs.m_Tx + lhs.m_Yx * rhs.m_Ty + lhs.m_Zx * rhs.m_Tz
					+ lhs.m_Tx,
			lhs.m_Xy * rhs.m_Tx + lhs.m_Yy * rhs.m_Ty + lhs.m_Zy * rhs.m_Tz
					+ lhs.m_Ty,
			lhs.m_Xz * rhs.m_Tx + lhs.m_Yz * rhs.m_Ty + lhs.m_Zz * rhs.m_Tz
					+ lhs.m_Tz);
}

void Frame::Output() {
//	printf("\t%10.3lf, %10.3lf, %10.3lf, %10.3lf\n",m_Xx,m_Yx,m_Zx,m_Tx);
//	printf("\t%10.3lf, %10.3lf, %10.3lf, %10.3lf\n",m_Xy,m_Yy,m_Zy,m_Ty);
//	printf("\t%10.3lf, %10.3lf, %10.3lf, %10.3lf\n",m_Xz,m_Yz,m_Zz,m_Tz);
	printf("\t%10.4lf, %10.4lf, %10.4lf, %10.4lf\n", m_Xx, m_Yx, m_Zx, m_Tx);
	printf("\t%10.4lf, %10.4lf, %10.4lf, %10.4lf\n", m_Xy, m_Yy, m_Zy, m_Ty);
	printf("\t%10.4lf, %10.4lf, %10.4lf, %10.4lf\n", m_Xz, m_Yz, m_Zz, m_Tz);
}

Pos operator+(const Pos& lpos, const Pos& rpos) {
	return Pos(lpos.m_x + rpos.m_x, lpos.m_y + rpos.m_y, lpos.m_z + rpos.m_z);
}
Pos operator-(const Pos& lpos, const Pos& rpos) {
	return Pos(lpos.m_x - rpos.m_x, lpos.m_y - rpos.m_y, lpos.m_z - rpos.m_z);
}
//齐次矩阵和齐次坐标相乘
Pos operator*(const Frame& frame, const Pos& pos) {
	return Pos(
			frame.m_Xx * pos.m_x + frame.m_Yx * pos.m_y + frame.m_Zx * pos.m_z
					+ frame.m_Tx,
			frame.m_Xy * pos.m_x + frame.m_Yy * pos.m_y + frame.m_Zy * pos.m_z
					+ frame.m_Ty,
			frame.m_Xz * pos.m_x + frame.m_Yz * pos.m_y + frame.m_Zz * pos.m_z
					+ frame.m_Tz);
}

//齐次矩阵和齐次向量相乘，向量最后一位为0
Vector operator*(const Frame& frame, const Vector& pos) {
	return Vector(
			frame.m_Xx * pos.x() + frame.m_Yx * pos.y() + frame.m_Zx * pos.z()
					+ frame.m_Tx,
			frame.m_Xy * pos.x() + frame.m_Yy * pos.y() + frame.m_Zy * pos.z()
					+ frame.m_Ty,
			frame.m_Xz * pos.x() + frame.m_Yz * pos.y() + frame.m_Zz * pos.z()
					+ frame.m_Tz);
}
Pos& Pos::operator=(const Pos& rpos) {
	this->m_x = rpos.m_x;
	this->m_y = rpos.m_y;
	this->m_z = rpos.m_z;
	return *this;
}

void Pos::Output() {
	printf("\t%10.3lf, %10.3lf, %10.3lf\n", m_x, m_y, m_z);
}


Matrix4d CoordTransfer::get_translation_matrix(Vector3d t_v)
{
    Matrix4d matirx_out;
    matirx_out.setIdentity();
    for(int i = 0; i < 3;i++)
    {
        matirx_out(i,3) = t_v(i);
    }
    return matirx_out;
}

Matrix4d CoordTransfer::get_rotation_matrix(ROTATION_AXIS axis_index, double angle)
{
    Matrix4d matirx_out;
    matirx_out.setIdentity();
    double cost = cos(angle / 180.0 * PI);
    double sint = sin(  angle / 180.0 * PI);

    switch (axis_index)
    {
        case A:
                matirx_out(1,1) = matirx_out(2,2) = cost;
                matirx_out(1,2) = -sint;
                matirx_out(2,1) = sint;
        break;
        case B:
                matirx_out(0,0) = matirx_out(2,2) = cost;
                matirx_out(0,2) = sint;
                matirx_out(2,0) = -sint;
        break;
        case C:
                matirx_out(0,0) = matirx_out(1,1) = cost;
                matirx_out(0,1) = -sint;
                matirx_out(1,0) = sint;
        break;
    default:
        break;
    }
    return matirx_out;
}

// center_vector1 是第一个旋转点相对刀尖的位移
//center_vector2 是第二个旋转点相对第一个旋转点的位移
Vector3d CoordTransfer::rtcp_algorithms(MACHINE_TYPE m_t,  Vector3d workcoord_point,   Vector2d angle_array, Vector3d  center_vector1, Vector3d center_vector2)
{
	    Vector3d pos_out;
	    Vector4d  center_pos(center_vector1(0),center_vector1(1),center_vector1(2),1);
	    Matrix4d  T1 = get_translation_matrix(center_vector2);
	    Matrix4d  T2 = get_translation_matrix(workcoord_point);
	    Matrix4d  R1;
	    Matrix4d  R2;
	    double angle1 = 1000.0 * angle_array(0);
	    double angle2 = 1000.0 * angle_array(1);
	    switch (m_t)
	    {
	    case C_A:
	        R1 = get_rotation_matrix(A,angle1);
	        R2 = get_rotation_matrix(C,angle2 + 90.0);
	        break;
	    case C_B:
	        R1 = get_rotation_matrix(B,angle1);
	        R2 = get_rotation_matrix(C,angle2);
	        break;
	    default:
	        break;
	    }
	    Vector4d  transfer_pos = T2 * R2*T1*R1*center_pos;
	    pos_out(0) =  transfer_pos(0);
	    pos_out(1) =  transfer_pos(1);
	    pos_out(2) =  transfer_pos(2);

	    return pos_out;
}
