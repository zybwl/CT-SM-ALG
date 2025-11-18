/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file coord_transfer.h
 * @author 王丽
 * @date 2013-4-8
 * @brief 本头文件包含坐标变换模块的类声明，该模块主要用来进行坐标变换。
 */

#ifndef AE8100_INCLUDE_COORDTRANSFER_H_
#define AE8100_INCLUDE_COORDTRANSFER_H_

#include "frame.h"
#include "tool_compensation.h"
#include <Eigen/Dense>
class ComputeGeometryParam;

using namespace Eigen;
//typedef Matrix<double , 2 , 1> Vector2d;
//typedef Matrix<double , 3 , 1> Vector3d;
//typedef Matrix<double , 4 , 1> Vector4d;
//typedef Matrix<double , 5 , 1>  Vector5d;
//typedef Matrix<double , 4 , 4> Matrix4d;

enum AXIS {
	x_axis = 1, y_axis, z_axis
};

enum ROTATION_AXIS
{
    A = 0,   //旋转轴为X轴
    B = 1,   //旋转轴为Y轴
    C = 2    //旋转轴为Z轴
};

enum MACHINE_TYPE
{
    C_A = 0,
    C_B,
    B_A,
    A_B,
    A1_C1,
    B1_C1,
    A1_B1,
    B1_A1,
    C1_A,
    C1_B,
    A1_B,
    B1_A
};

//齐次坐标类
class Pos {
public:
	inline Pos(double x, double y, double z) :
			m_x(x), m_y(y), m_z(z) {
	}
	friend Pos operator*(const Frame& frame, const Pos& pos); //齐次矩阵和齐次坐标相乘
	friend Pos operator+(const Pos& lpos, const Pos& rpos); //两个向量相加
	friend Pos operator-(const Pos& lpos, const Pos& rpos); //两个向量相减
	Pos& operator=(const Pos& rpos);	//两个向量等
	void Output();

	double m_x;
	double m_y;
	double m_z;
};

struct CoordInfoBackup {
	CoordInfoBackup(uint32_t line_no, UsrCoordTrans usr_coord_param,
			Frame total_coord_frame) :\

			line_no(line_no), m_coord_param_backup(usr_coord_param), m_total_coord_frame_backup(
					total_coord_frame) {
	}
	~CoordInfoBackup();
	uint32_t line_no;
	UsrCoordTrans m_coord_param_backup;
	Frame m_total_coord_frame_backup;
};

/*
 * @brief 坐标变换类
 */
class CoordTransfer {
public:
	/*
	 * @brief 坐标变换类构造函数
	 */
	CoordTransfer(ToolCompensation* tool_compensator, int channel_index,
			NCCSMChannelConfig* config, ChannelState* channel_state,
			ChannelRealtimeState* realtime_state,
			IdentValue (*get_sys_var)(string var_name, int channel_index));

	/*
	 * @brief 坐标变换类析构函数
	 */
	~CoordTransfer();
	/*
	 * @brief 初始化函数
	 * @param 无
	 * @return 初始化结果，0表示初始化成功，否则表示失败
	 */
	int Init();

	/*
	 * @brief 实现坐标变换功能
	 * @param data 变换前数据包
	 * @param dest_pos 变换后终点位置
	 * @return 处理结果：0--处理成功；非0--错误码
	 */
	int Transfer(CompileData* data, Position* dest_pos);

	/*
	 * @brief 将给定的坐标值从指定的原来坐标系转换到新的坐标系中
	 * @param point 指定坐标值
	 * @param mask 轴mask
	 * @param origin_coord_id 源坐标系id
	 * @param dest_coord_id 目的坐标系id
	 * @return 无
	 */
	void InverseTransfer(double point[MAX_AXIS_NUM], uint64_t mask,
			uint8_t origin_coord_id, uint8_t dest_coord_id);

	/*
	 * @brief 数据清零
	 * @param 无
	 * @return 无
	 */
	int Reset();	//每次编译新程序时重置本模块的信息

    /*
     * @重设起点
     * @return: 0:成功；非0：错误
     */
    int UpdateStartPoint(double* pos);

	/*
	 * @MDA下加工复位时，需要将实时的机床坐标转化为工件坐标，经历单位转换、坐标系变化和去除刀补矢量
	 * @param data:需要获得工件坐标的数据实例
	 */
	void RealtimePosInverse2WC(CompileData* data);

	/*
	 * @brief 获取系统变量指针回调函数
	 */
	IdentValue (*GetSysVariable)(string var_name, int channel_index);

	/*
	 * @brief 获取指定轴当前G52偏置
	 */
	double GetCurG52Diff(int index);   //gonghao20181016
private:
	/*
	 * @brief 根据现在的工件坐标系id得到工件坐标系到机床坐标系的转换矩阵
	 * @param frame 变换矩阵
	 * @param coord_id 工件坐标系id
	 * @param mask 轴mask
	 * @param inverse_transfer 是否为逆变换
	 * @return 无
	 */
	void GetWorkCoordFrame(Frame* frame, uint8_t coord_id, uint64_t mask,
			bool inverse_transfer = false);

	/*
	 * @brief 根据坐标变换参数得到特定的坐标变换矩阵
	 */
	Frame GetCertainTransFrame(UsrCoordTrans* usr_coord_trans);

	/*
	 * @brief  处理增量指令G91，将增量值转化成绝对值
	 * @param  data 编译指令数据包
	 * @return 无
	 */
	void ProcessIncrementCmd(CompileData* data);

	/*
	 * @brief  处理极坐标指令
	 * @param  data 编译指令数据包
	 * @return 无
	 */
	void ProcessPolarCoord(CompileData* data);

	/*
	 * @brief 获取加工平面法向量
	 */
	void GetSurfaceVector(CompileData* data);

	/*
	 * @brief G92建立工件坐标系、G52建立局部坐标系
	 */
	int BuildCoordSys(CompileData* data);	//通过平移建立坐标系，得到新坐标系在机床坐标系中的偏置值

	/*
	 * @brief 将本模块中工件坐标系的原点偏置恢复到G92状态
	 */
	int ResetWCSOrigin();	//reset时将工件坐标系原点偏置改回G92状态

	/*
	 * @brief 计算当行相对G54～G59的总偏移，并回填到data
	 */
	int UpdateTotalDisplace(CompileData* data);	//计算当行的总偏置，并向下发送

	/*
	 * @brief 设置本模块的通道号和通道配置
	 */
	void SetChannelIndex(int channel_index, NCCSMChannelConfig* config);

  	/**
	 * @brief 	构造旋转矩阵
     * @param 	axis_index 轴类型    angle 角度
	 * @return	4维旋转矩阵
	 */
	Matrix4d get_rotation_matrix(ROTATION_AXIS axis_index, double angle);

    /**
	 * @brief 	构造平移矩阵
     * @param 	axis_index 轴类型
	 * @return	4维平移矩阵
	 */
    Matrix4d get_translation_matrix(Vector3d t_v);

    /**
	 * @brief 	RTCP转换
	 * @param 	m_t 机床类型例如C_A    
	 * @param 	angle_array 2个旋转角度
	 * @param 	center_vector 旋转中心相对工件坐标系原点的距离
	 * @return	0-2 最后旋转中心相对工件坐标系原点的距离
	 */
    Vector3d  rtcp_algorithms(MACHINE_TYPE m_t, Vector3d workcoord_point, Vector2d angle_array, Vector3d  center_vector1, Vector3d center_vector2);

	uint8_t m_channel_index;	//通道序号
	NCCSMChannelConfig* m_channel_config;	//通道配置参数指针，指向全局配置数据结构
	//在坐标变化之后增加计算几何参数的模块，计算几何参数挪到坐标变换模块之后。2013-12-5，陈晓颖
	ComputeGeometryParam* m_compute_geometry;
	ToolCompensation* m_tool_compensator;
	UsrCoordTrans* m_coord_param[MAX_COORD_TRANS];
	CoordInfoBackup* m_coord_info_backup[MAX_COORD_TRANS_BACKUP];
	Frame m_total_coord_frame;	//与几何轴坐标变换相关的frame
	Frame m_work_coord_frame[MAX_AXIS_NUM / 3 + 1];	//与工件坐标系相关的frame
	Frame cur_coord_to_machine_frame[MAX_AXIS_NUM / 3 + 1];	//与工件坐标系相关的frame
	uint8_t m_coord_id;
	CompileData m_compile_data;
	double m_reserve_wcs_origin[MAX_AXIS_NUM * 56];	//保存初始G54~G59及P1～P50的工件坐标系原点，单位:m
	double m_current_wcs_origin[MAX_AXIS_NUM * 56];	//保存当前G54~G59及P1～P50的工件坐标系原点，单位:m
	double m_build_wcs_origin[MAX_AXIS_NUM];	//保存G92的工件坐标系原点，单位:m
	double m_wcs_displace[MAX_AXIS_NUM];//G92或exofs导致的工件坐标系移动矢量，不包含G52的变化，单位:m
	double m_G52_differ[MAX_AXIS_NUM];	//G52指定的数值，也就是G52导致的移动矢量，单位m
	uint64_t m_exofs_mask;	//G92和exofs互斥的mask。0：被exofs置为（默认）；1：被G92置位
	int m_count; //用于记录当前坐标变换功能的总数
	int m_last_cancel_coord_cmd; //记录最近一次取消的指令
	//上一个指令中路径的终点位置，终点位置取决于上一条指令的坐标系，表示的是在上一条指令中指定的坐标系下的终点位置
	double m_start_point[MAX_AXIS_NUM]; //工件坐标系起点位置
	double m_start_point_update[MAX_AXIS_NUM];
//	double m_last_machine_point[MAX_AXIS_NUM];//记录上一指令的刀具坐标

	Vector m_last_start_point;
	double m_last_AP;		//极坐标系下上一个极角值
	double m_last_RP;		//极坐标系下上一个极径值
	uint8_t m_last_surface_flag;	//表示上一条指令中加工平面，G17/G18/G19
	bool m_is_RP_inc;	//表示极径是否为增量
	bool m_is_AP_inc;	//表示极角是否为增量
	uint8_t m_axis_1, m_axis_2, m_axis_3;//axis_1和axis_2表示极坐标平面的第一个和第二个轴；axis_3表示XYZ三个轴当中非极坐标平面的那个轴
	ChannelState* m_channel_state;
	ChannelRealtimeState* m_realtime_state;
};
#endif // AE8100_INCLUDE_COORDTRANSFER_H_
