#ifndef DATA_DEFINITION_SM_H_
#define DATA_DEFINITION_SM_H_		// 2017.5.3 Tan Shiyong: change the name for the convenience of TestSuite

#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include "vector.h"
#include "path.h"
#include "line_path.h"
#include "config_table.h"

#define SM_ALG_VERSION "2.2.7.181210_beta" //SMALG算法库版本号

using namespace std;
using namespace mathlib;

const int MAX_AXIS_NUM = 64;						//支持的最大轴数，包括主轴
const int MAX_COORD_TRANS = 12;		        //坐标变换次数最大
const int MAX_COORD_TRANS_BACKUP = 50;		//坐标变换备份的变换信息最大次数
const int MAX_M_PER_LINE = 3;	            //支持一行中多个M
const int MAX_CYCLE_ARG_NUM = 16;           //固定循环传参最大个数
const int MAX_EXTRA_DATA_NUMBER = 12;		//每个通道支持最大附加信息个数
const int MAX_FILE_NAME_LEN = 256;
const int G_CODE_GROUP_NUM = 32;		//g代码组个数
//系统保存IO状态个数
const int IO_NUM = 64;

//刀库相关
const int MAX_TOOL_NUM = 100;				//最大刀具数
const int MAX_POT_NUM = 100;				//最大刀套数
const int MAX_D_NUM = 100;					//最大D代码数
const int MAX_H_NUM = 100;					//最大H代码数
const double ZERO = 1.0e-8;					//dobule类型的数据绝对值小于此值则视为零

/**
 * @brief 轴位置数据结构
 */
struct Position {
	double pos[MAX_AXIS_NUM];
};

/*-------------------------------------Basic Structures-----------------------------------*/
/**
 * @brief ProtectZone包含存储行程检测信息
 */
struct ProtectZone {
	ProtectZone();
	void Init();
	void Reset();
	uint8_t protect_zone_enable; //04组 1:G22打开；0：G23关闭
	uint8_t protection_zone_alarm_flag; //安全区超程的标记 第1bit标记安全区域检检查结果，第2bit表示软限位检查结果, 1:超出; 0:没超出
	uint8_t default_zone_flag; //1:没有指定禁止区顶点坐标，采用系统变量预设的禁止区；0:用户指定禁止区顶点
	double zone_start_pos[3];       //ijk，禁止区起点
	double zone_end_pos[3];         //xyz,禁止区终点
};

/**
 * @brief CoordInfo包含坐标系信息
 */
struct CoordInfo { //坐标系信息
	CoordInfo();
	void Init();
	void Reset();
	bool CheckMask(uint8_t index);
	void SetMask(uint8_t index, uint8_t value = 1); //用于设置mask 的第index位为 value值
	double surface_vector[3];	//所选平面的法向量
	double build_coord_dest[MAX_AXIS_NUM]; //建立工件（或机床）坐标系时输入的数据，G92/G52/G10共用
	double wcs_offset_differ[MAX_AXIS_NUM]; //当前工件坐标系相对于G54～G59的偏移，单位：mm
	uint8_t surface_flag; //02组，用于标识选择的平面，0:XY* 1:ZX* 2:YZ*
	uint8_t coord_id; //14组，工件坐标系选择，0:G53机床坐标系 1-6:G54*-G59 工件坐标系
	uint8_t build_coord_flag;   //建立坐标系类型。0:不建立坐标系；1：G92；2：G52 3:G10 4：G92.1复位
	uint64_t build_wcs_mask; //标记G92/G52/G10/G92.1使用的轴
};

/**
 * @brief AxisDataMode包含坐标值及维度信息
 */
struct AxisDataMode { //坐标值及维度信息
	AxisDataMode();
	void Init();
	uint8_t absolute_flag; //03组，绝对和增量标志 0:绝对指令* 1:增量指令*
	uint8_t polar_flag; //17组，0:G15*极坐标指令取消, 1:G16极坐标指令
	uint8_t unit_mode; //06组，公制英制输入。0:G21公制输入 1:G20英制输入
};

/**
 * @brief UsrCoordTrans包含可编程坐标变换信息
 */
struct UsrCoordTrans { //可编程坐标变换信息
	UsrCoordTrans();
	UsrCoordTrans(UsrCoordTrans& usr_coord_trans);
	void Init();
	void Reset();
	bool CheckMask(uint8_t index); //用于检查mask, 可将mirror_mask  或scale mask 传进去检查第index位
	void SetMask(uint8_t index, uint8_t value = 1); //用于设置mask 的第index位为 value值
	int coord_type; //第11组G代码 当行出现的坐标变换功能
	double coord_param[7]; //0-2:旋转中心、缩放中心、平移轴、镜像轴；3-5：旋转轴矢量、缩放轴倍率；6：旋转角
	uint8_t coord_param_mask;
};

/**
 * @brief FeedInfo包含进给单位、方式等信息
 */
struct FeedInfo { //进给单位、方式等信息
	FeedInfo();
	void Init();
	void Reset();
	bool has_f_cmd; //标记当行是否有F指令
	uint8_t feed_unit; //05组，进给单位，0:G94每分钟进给* 1:G95每转进给 2:G93反比时间进给
	uint8_t speed_ctrl_mode; //15组，切削进给下的速度控制，0:G64* 切削方式， 1:G63攻丝方式， 2:G61(G09)准确停止， 3:G62自动拐角倍率
	uint8_t dwell_flag; //00组，两段NC程序间暂停（G04），0：不执行暂停，1：暂停
	bool no_need_lookahead; //为TRUE：该段（走刀段）不需进行前瞻；为FALSE：需要进行前瞻
	double usr_target_feed_speed; //用户给出的进给速度
	double calc_target_feed_speed; //前瞻后的目标速度
	double end_feed_speed; //前瞻后的终点速度
	double cur_speed; //联动速度
	uint32_t dwell_value; //暂停毫秒数或暂停转数
};

/**
 * @brief SpindleInfo包含主轴转速等信息
 */
struct SpindleInfo { //主轴转速等信息
	SpindleInfo();
	void Init();
	void Reset();
	uint8_t circle_speed_ctrl_flag; //13组G 和 S，主轴圆周速度恒定控制标识，0:G97S_*圆周速度恒定控制取消, 1:G96S_打开,2：G97，3：G96
	uint8_t circle_speed_ctrl_direction; //恒线速度切削时的刀尖到旋转轴的半径方向，0：系统默认方向，1：x轴方向，2：y轴，3：z轴，4：第4轴
	uint8_t speed_change_check_flag; //19组,0:G25*主轴速度变动检测OFF, 1:G26主轴速度变动检测ON
	int8_t direction; //旋转方向，1：顺时针; -1：逆时针	M3 M4 每次归零 M系统变量
	double speed; //轴的转速或圆周线速，G96后为圆周线速度，其余为转速	模态	每次归零 S系统变量
	double dest_position; //主轴目标位置	每次归零
	double spindle_max_speed; //主轴最大转速限制
};

/**
 * @brief ToolCompensationInfo包含刀具补偿信息
 */
struct ToolCompensationInfo { //刀具补偿信息
	ToolCompensationInfo();
	void Init();
	void Reset();
	bool has_r_compensation;    //0:没有半径刀补指令 1：有
	bool has_l_compensation;    //0:没有长度刀补指令 1：有
	uint16_t r_compensation_type; //07组，刀具半径补偿类型,G40*(枚举值G40) :刀具半径补偿取消，G41(枚举值G41): 刀具或刀尖半径补偿/左, 2:G42(枚举值G42)刀具或刀尖半径补偿/右
	uint16_t l_compensation_type; //08组，刀具长度补偿类型,G49*(枚举值G49) 刀具长度补偿取消，G43(枚举值G43) 刀具长度补偿+, G44(枚举值G44)刀具长度补偿- 3:G43.2 五轴+ 4:G44.2五轴-
	uint32_t tool_no; //刀具号 T系统变量
	uint32_t h_code; //刀具长度补偿编号 H系统变量
	double tool_length; //刀具长度补偿的长度
	uint32_t d_code; //刀刃编号 D系统变量
	bool has_tool_compensated;		//实际是否进行了刀具长度或者半径补偿
	uint8_t insert_line_no;			//表示进行刀具半径补偿时插入的路径号码
};

/**
 * @brief AxisMovData包含几何轴位置和进给速度等相关信息
 */
struct AxisMovData { //几何轴位置和进给速度等相关信息
	AxisMovData(uint8_t index = 0);
	void Init(uint8_t index);
	void Reset();
	uint8_t CheckMask(uint8_t i);
	uint8_t CheckRadiusModeMask(uint8_t i);
	void SetMask(uint8_t i, uint8_t value = 1);
	void SetRadiusModeMask(uint8_t i, uint8_t value = 1);
	void SetChannelIndex(uint8_t channel_index);   //设置所属通道
	uint64_t mask; //标记本段有哪几个坐标信息，X-C分别对应第0-5比特，其他为特殊轴.该比特为0则无，1则有.每次归0
	double dest_pos[MAX_AXIS_NUM]; //终点， 每次归0 G27 G29
	uint64_t radius_mode_mask; //标记每个轴是半径编程还是直径编程,半径则对应轴位为0,直径为1.共16位,代表16个轴
	uint8_t middle_flag; //记录本次参考点返回是否设了中间点 每次归0
	uint8_t ref_point_index; //记录返回到第几参考点 每次归0
	double middle_pos[MAX_AXIS_NUM]; //用于记录中间点 每次归0 //TODO  待删
	double dist; //当段距离 每次归0
	double cur_speed[MAX_AXIS_NUM]; //当前实际速度 每次归0
	uint8_t dist_processed;			//非几何轴是否已经计算到dist中
	uint8_t channel_index;//gonghao 20170729 所属通道索引
};

/**
 * @brief ExtraMovData包含插补运动的附加信息
 */
struct ExtraMovData { //插补运动的附加信息
	ExtraMovData();
	void Init();
	void Reset();
	uint8_t CheckMask(uint8_t);
	void SetMask(uint8_t i, uint8_t value = 1);

	uint16_t mask; //0-2:IJK 3-5:I1J1K1 6:R 7:AR 8:Q递增量 9：L次数 10:极角 11:极径 12：SF偏移角 13：DITS导入距离 14：DITE导出距离
	double extra_data[MAX_EXTRA_DATA_NUMBER]; //所有的 extra 数据
	uint16_t round_chamfer_state; //倒圆倒角状态，为1：倒圆；为2：倒角（李杰，添加于20120727）
	double round_chamfer_length; //倒圆半径，或者倒角长度（李杰，添加于20120727）
};

//LKN170110
/**
 * @brief BSplineMovData包含B样条插补运动的附加信息
 */
const int MAX_KNOT_VECTOR_NUMBER = 54;//节点矢量最大个数
const int MAX_CONTROL_POINT_NUMBER = 50;//控制点的最大个数，否则LineData会过大
const int MAX_PARA_VECTOR_NUMBER = 100;//参数向量的最大个数，否则LineData会过大 //zhangrui 9/12
struct BSplineMovData{//B样条插补运动的附加信息
	BSplineMovData();
	void Init();
	void Reset();

	uint32_t b_spline_n;//控制点的个数减1
	uint32_t segment_number;//拟合前小线段数量
	Vector b_start_vector;//起点切线向量
	Vector b_end_vector;//终点切线向量
	double knot_vector[MAX_KNOT_VECTOR_NUMBER];//节点矢量
	Vector control_point[MAX_CONTROL_POINT_NUMBER];//控制点矢量
	double para_vector[MAX_PARA_VECTOR_NUMBER];//参数向量 //zhangrui 9/12
};

/**
 * @brief MCommands包含M辅助代码信息
 */
struct MCommands { //M辅助代码信息
	MCommands();
	void Init();
	void Reset();
	void DelCmd(uint32_t);
	uint8_t HasCmd(uint32_t);
	//添加M值，若达到个数限制，则报错，返回false
	bool SetCmd(uint32_t);
	bool InsertCmd(uint32_t cmd);

	int count; //M辅助代码指令的个数,初值为0
	uint32_t m_cmds[MAX_M_PER_LINE]; //M辅助代码指令号 M系统变量
};

/*
 * @brief G10修改系统参数的内容20140308pang
 */
struct ParaEntry {
	ParaEntry();
	void Init();
	void Reset();
	bool CheckMask(uint8_t);
	void SetMask(uint8_t i, uint8_t value = 1);
	uint8_t para_entry_type; //修改参数的类别，见枚举量ParaEntryType
	uint16_t para_entry_index; //数组类型（如轴参数）的参数输入时，要修改的下标号(参数P),从1起计
	uint16_t para_entry_id; //要修改的参数的参数号(参数N)
	double para_entry_value; //修改一个参数值；(参数R)
	double para_entry_values[MAX_AXIS_NUM]; //修改多个参数值（如原点偏置，参数XYZ）
	uint64_t para_entry_values_mask;
};

/**
 * @brief 用于编译过程中记录用户程序中的轴终点位置及附加信息等参数信息
 */
struct TotalCycArg {
	TotalCycArg();
	void Init();
	bool CheckMask(uint8_t index);
	void SetMask(uint8_t index, uint8_t value = 1);
	double cycle_arg[MAX_CYCLE_ARG_NUM]; //0-2:XYZ 3:R 4:Q 5:P 6:F 7:K 8:I 9:J 10:L 11:W 12:V 13:D
	uint32_t cycle_arg_mask;
};
/**
 * @brief FixedCycle包含固定循环信息
 */
struct FixedCycle {
	FixedCycle();
	void Init();
	void Reset();
//	bool fixed_cycle_on;//true:固定循环使能；flase:固定循环取消
	TotalCycArg fixed_cycle_arg; //包含参数数组、参数mask及方法
	uint8_t retreat_level_flag; //1:返回R平面G99；0:返回初始平面G98
};

struct RefCmdRec {
	void Init();
	void Reset();
	uint16_t ref_ret_type;	//0，G27~G30
	uint8_t ref_index;		//参考点序号，0～9
	double mid_pos[MAX_AXIS_NUM];	//G28\G30设定的中间点
	double des_pos[MAX_AXIS_NUM];	//G27\G29的终点
	uint64_t mask;
};
struct LineData {
	char current_file_name[MAX_FILE_NAME_LEN];
	uint8_t has_nc_cmd;	//用于标注是否有NC加工代码
	uint8_t has_fixed_cycle_cmd; //用于标记是否有固定循环指令
	uint32_t line_no; //行号, 开机设为0:无程序段，大于0:相应的程序段号。每行更新
	uint32_t sub_line_no;	//sub program line number
	uint8_t over_flag; //标记程序是否结束 0:没结束 1:结束
	uint8_t protection_zone_alarm_flag; //安全区超程的标记 1:超出安全区; 0:没超出
	uint8_t interpolation_flag; //用于记录此行是否有插补指令
	uint8_t interpolation_stop_flag; //GongLihui,20120514，插补是否停止，0：未停止，1：停止（用户按下暂停键后真正运动停止时，或单段模式下该段最后一个插补点）
	uint8_t rotary_axis_quick_move;	//旋转轴是否快速定位
	uint16_t interpolation_type; //01组，插补类型，值对应于命令的数值乘以10	//模态信息
	uint16_t g_temporary_cmd; //00组G代码，只在一段中有效。值对应于命令的数值乘以10
	uint16_t tool_no;	//刀具号
	CoordInfo coord_info; //坐标系及平面信息*
	AxisDataMode axis_data_mode; //坐标值及维度信息*
	FeedInfo feed_info; //进给单位等信息*
	SpindleInfo spindle_info; //主轴转动信息*
	AxisMovData axis_mov_data; //几何轴位置信息 **
	ExtraMovData extra_mov_data; //插补运动的附加信息 **
	BSplineMovData b_spline_mov_data;//B样条插补运动需要的附加信息//LKN-170110
	MCommands m_commands; //M辅助代码信息*
	ParaEntry para_entry;   //输入参数信息
	uint8_t has_special_cmd; //是否有特殊命令，此标志用户如果NCC-SM将一行数据拆分成多行时，通过此标志告诉NCC-CT,1:被拆分的非最后一行数据，2：最后一行数据
	uint16_t g_code_info[G_CODE_GROUP_NUM];	//G指令模态信息

	double tool_comp_vector[3];	//刀具补偿向量
	bool has_tool_compensated;	//是否进行了刀具补偿
	bool has_G31_cmd ; //是否使用G31跳过功能  //FHH
	uint8_t insert_line_no;			//表示进行刀具半径补偿时插入的路径号码
	uint8_t cur_h_code;		//当前H补偿号
	uint8_t cur_d_code;		//当前D补偿号

	bool is_consider_angle;		//表示当前点是否需要考虑两条线段的夹角，而需要限制终点速度（前瞻模块使用，给插补模块的接口）

	//根据LineData中的指令判断当前行插补完成后是否应该停下
	bool NeedToStop();

	double acc;						//本段的合成加速度
	double dec; //本段的合成停止加速度 dyb 2017.12.15
	double max_centripetal_acc;		//圆弧插补的最大向心加速度
	double jerk;				//系统合成最大加加速度
	uint8_t feedback_flag; //是否要求CT执行本行语句时反馈SM。0：否；1：是
	uint32_t serial_number;	//顺序号
	uint8_t m_channel_index;    //属于哪个通道
	uint8_t m_sync_cmd;  //是否有同步等待指令 FHH
	uint8_t m_sync_data_chn;     //同步指令参数之通道   gonghao 20180508
	uint8_t m_sync_data;             //同步指令参数之数据   gonghao  20180508
};

/*-------------------------------------CompileData------------------------------------*/
/**
 * @brief CompileData包含所有编译结果信息
 */
class CompileData {
public:
	CompileData(uint8_t channel_index = 0);
	~CompileData();
	void Init(); //用于开机和恢复时初始化数据，包括模态信息等。
	bool Reset(); //其他模块用于重置时使用
	void ShowCompileData();
	void SetChannelIndex(uint8_t channel_index){m_channel_index = channel_index;}
	/**
	 * @brief  从CompileData中根据路径的信息生成Path路径实例
	 * @param  Vector& start_point：路径的起点位置
	 * @return 无
	 */
	int GeneratePath(Vector& start_point);
	/**
	 * @brief 将Path路径实例中的几何信息存放到指定的LineData中
	 * @param LineData* line_data：指定的LineData数据
	 * @return 无
	 */
	void SavePathToData(LineData* line_data, CompileData* data = NULL);
	/**
	 * @brief 将Path路径实例中的几何信息存放到CompileData中
	 * @param CompileData* data：编译数据
	 * @return 无
	 */
	void SavePathToData();

	char current_file_name[MAX_FILE_NAME_LEN];
	bool has_nc_cmd;	//用于标注是否有NC加工代码
	uint16_t fixed_cycle_number;	//固定循环号
	bool has_fixed_cycle_cmd; //用于标记是否有固定循环指令
	uint8_t has_special_cmd; //是否有特殊命令，此标志用户如果NCC-SM将一行数据拆分成多行时，通过此标志告诉NCC-CT,1:被拆分的非最后一行数据，2：最后一行数据
	uint32_t line_no; //行号, 开机设为0:无程序段，大于0:相应的程序段号。每行更新
	uint32_t sub_line_no;	//sub program line number
	uint8_t over_flag; //标记程序是否结束 0:没结束 1:结束
	uint8_t interpolation_flag; //用于记录此行是否有插补指令
	uint16_t interpolation_type; //01组，插补类型，值对应于命令的数值乘以10	//模态信息
	uint16_t same_group_interpolation_type; //保存同一行的同组指令类型
	uint16_t usr_interpolation_type;	//用户指定的插补类型
	uint16_t g_temporary_cmd; //00组G代码，只在一段中有效。值对应于命令的数值乘以10
//	uint16_t g_special_process; //特殊加工G代码
	ProtectZone protect_zone; //记录禁止区起点终点
	CoordInfo coord_info; //坐标系及平面信息*
	AxisDataMode axis_data_mode; //坐标值及维度信息*
	UsrCoordTrans usr_coord_trans; //可编程坐标变换信息*
	FeedInfo feed_info; //进给单位等信息*
	SpindleInfo spindle_info; //主轴转动信息*
	ToolCompensationInfo tool_compensation_info; //刀补信息
	AxisMovData axis_mov_data; //几何轴位置信息 **
	ExtraMovData extra_mov_data; //插补运动的附加信息 **
	BSplineMovData b_spline_mov_data;//B样条插补运动需要的附加信息//LKN,2017.03.03
	MCommands m_commands; //M辅助代码信息*
	ParaEntry para_entry;   //输入参数信息
	Path* path;
	uint64_t smooth_path_enable;	//平滑插补路径拟合模块指定轴，对于每个轴，1：开启；0：关闭 全0表示没有此功能	//LKN，2017.02.22
	bool has_G31_cmd ; //是否使用G31跳过功能  //FHH
	bool has_arc_end_point;		//标志圆弧插补指令值否给出了终点位置
	uint8_t set_change_tool_pos;		//是否设置了换刀位置
	RefCmdRec ref_cmd_rec;		//记录参考点相关的指令
	double init_dest_pos[3];		//刀补之前的编程轨迹终点
	uint8_t feedback_flag; //是否要求CT执行本行语句时反馈SM。0：否；1：是
	uint32_t serial_number;	//顺序号
	uint32_t compile_index;	//编译顺序号
//	AxisCouplingInfo axis_coupling_info; //轴耦合信息
	Path* tool_pathes[4];	//刀补后刀具路径
	LinePath* joint_vector[4];	//交点偏置矢量
	//C类型刀具半径补偿时记录第一个点的数据包，C类型的起刀路径应该视为第一个点刀补后的位置，而不是第二个点之后的刀补位置
	CompileData* establish_data1;	//暂时没弄清此变量用法的意义，故仿照之前的用法
	bool is_non_move;	//用于标注是否是刀补平面非移动数据
	uint8_t m_channel_index;	//属于哪个通道
	//bool m_has_wait_cmd;  //是否有同步等待指令 FHH
	bool m_is_nurbs;   //是否开启nurbs FHH
	uint8_t m_sync_cmd;  //同步指令 FHH
	uint8_t m_sync_data_chn;     //同步指令参数之通道   gonghao 20180508
	uint8_t m_sync_data;             //同步指令参数之数据   gonghao  20180508
	uint16_t m_start_channel;//主通道启动哪些从通道
	uint8_t m_init_channel_num;
	char m_init_file_name[MAX_FILE_NAME_LEN];
private:
	/**
	 * @brief 处理G02和G03指令，判断G02和G03指定的曲线是二维圆弧，螺旋线，螺线还是圆锥螺旋线，并将G02或G03指令改为相应的指令
	 * @param const Vector& start_point：起点坐标
	 * @param const Vector& arc_end：给定终点在起点所在的圆弧平面上投影
	 * @param const Vector& axe_vector：轴向移动的向量
	 * @return 无
	 */
	int ProcessG02G03Cmd(const Vector& start_point, Vector& arc_end,
			const Vector& axe_vector, Vector& normal, bool is_full_circle =
					false);

	/**
	 * @brief 根据给定的半径或者圆心的参数生成圆弧
	 * @param const Vector& start_point：起点坐标
	 * @param const Vector& normal：圆弧的旋转法向量
	 * @return 无
	 */
	inline int GenerateArc(const Vector& start_point, const Vector& normal,
			bool is_full_circle);
	/**
	 * @brief 根据给定的半径或者圆心的参数生成螺旋线
	 * @param const Vector& start_point：起点坐标
	 * @param const Vector& axe_vector：轴向移动的向量
	 * @param const Vector& normal：圆弧的旋转法向量
	 * @return 无
	 */
	inline int GenerateHelix(const Vector& start_point,
			const Vector& axe_vector, const Vector& normal);
	/**
	 * @brief 根据给定的Q或者L生成螺线
	 * @param const Vector& start_point：起点坐标
	 * @param const Vector& axe_vector：轴向移动的向量
	 * @param const Vector& normal：圆弧的旋转法向量
	 * @return 无
	 */
	inline int GenerateSpiral(const Vector& start_point, const Vector& normal);
	/**
	 * @brief 根据给定的半径或者圆心的参数生成螺旋线
	 * @param const Vector& start_point：起点坐标
	 * @param const Vector& axe_vector：轴向移动的向量
	 * @param const Vector& normal：圆弧的旋转法向量
	 * @return 无
	 */
	inline int GenerateConicalHelix(const Vector& start_point,
			const Vector& axe_vector, const Vector& normal);
};

/*
 * @brief 刀具信息
 */
struct ToolInfo {
	uint16_t pot;	//该刀具对应的刀套号
	double max_s;	//该刀具对应的最大主轴速度
	double max_f;	//该刀具对应的最大进给速度
	uint16_t h_code;	//对应的H补偿号
	uint16_t d_code;	//对应的D补偿号
	uint8_t imagined_cutter_tip;	//假想刀尖号
	int type;	//刀具类型
};

/*
 * @brief NCC-SM需要的刀库数据
 */
struct NCCSMToolMagazine {
	uint8_t magazine_enable;		//刀库是否使能
	uint16_t max_tool_num;          //当前刀库刀具容量
	ToolInfo tool[MAX_TOOL_NUM];    //刀具信息
	double geometry_compensation[MAX_H_NUM];    //刀具几何补偿
	double geometry_wear[MAX_H_NUM];		//刀具几何磨损补偿
	double radius_compensation[MAX_D_NUM];	//刀具半径补偿
	double radius_wear[MAX_D_NUM];			//刀具半径磨损补偿
	uint8_t tool_magazine_type;				//刀库类型:0:单臂，1：双臂
};

/*
 * @brief NCC-SM通道配置数据
 */
struct NCCSMAxisConfig {
	double axis_home_pos[10];				//参考点位置
	string axis_name;						//轴名称
	uint8_t axis_type;						//轴类型
	uint8_t bus_axis_type;                  //是否总线轴类型，0：总线轴；1：非总线主轴1；2：非总线主轴2
	uint8_t shared_axis;                 //是否共享轴     gonghao 20180509
	double negative_soft_limit1;			//负向软件限位1,单位：m
	double positive_soft_limit1;			//正向软件限位1,单位：m
	double negative_soft_limit2;			//负向软件限位2,单位：m
	double positive_soft_limit2;			//正向软件限位2,单位：m
	double max_spindle_speed;				//最大主轴速度
	uint8_t tool_change_axis_move;			//换刀时轴是否移动
	uint8_t encoder_type;                   //编码器类型
	double axis_cmd_res;					//轴指令精度
	uint8_t nearby_locate;					//旋转轴就近定位
	uint16_t spindle_servo_delay;    		//主轴伺服控制延时，单位:ms
	uint8_t display_module;					//旋转轴模数显示
	double module_range;					//旋转轴模数范围
	double module_start;					//旋转轴模数起始角度
	uint8_t return_ref_pos_type; 			//各轴回参考点类型，0：有基准；1：无基准；2：禁止
	double max_axis_speed;    				//轴最大速度，单位：m/s
};

//64bit的mask
struct mask_64 {
	uint32_t mask_l;
	uint32_t mask_h;
	void Init() {
		mask_h = 0;
		mask_l = 0;
	}
	void InitF() {
		mask_h = (uint32_t) -1;
		mask_l = (uint32_t) -1;
	}
	bool CheckMask(int i) const {
		bool mask = false;
		if (i >= 0 && i < 32) {
			if (mask_l & ((uint32_t) 1 << i)) {
				mask = true;
			}
		} else if (i >= 0 && i >= 32) {
			if (mask_h & ((uint32_t) 1 << (i - 32))) {
				mask = true;
			}
		}
		return mask;
	}
	void SetMask(int i) {
		if (i >= 0 && i < 32) {
			mask_l |= (uint32_t) 1 << i;
		} else if (i >= 0 && i >= 32) {
			mask_h |= (uint32_t) 1 << (i - 32);
		}
	}
	void SetMask(int i, int value) {
		if (value == 0) {
			if (i >= 0 && i < 32) {
				mask_l &= ~((uint32_t) 1 << i);
			} else if (i >= 0 && i >= 32) {
				mask_h &= ~((uint32_t) 1 << (i - 32));
			}
		} else {
			SetMask(i);
		}
	}
	bool IsZero() {
		return (mask_h || mask_l) ? false : true;
	}
	bool IsAllF() {
		return (mask_h == (uint32_t) -1 && mask_l == (uint32_t) -1) ?
				true : false;
	}
};

/*
 * @brief 通道内需要将通道轴重新排序，几何轴在前，主轴在后。
 * 此数据结构表达了重新排序后的通道轴序号与原来通道轴序号的关系。
 */
struct ChannelAxisMap {
	uint32_t map_axis_to_origin[MAX_AXIS_NUM];	//映射结果:下标为新通道轴号，元素值为原通道轴号
	uint32_t map_axis_frm_origin[MAX_AXIS_NUM];	//映射结果:下标为原通道轴号，元素值为新通道轴号
	mask_64 origin_map_mask;	//原通道轴号映射的mask，1为已映射
	mask_64 intern_map_mask;	//新通道轴号映射的mask，1为已映射
};

/*
 * @brief NCC-SM通道配置数据
 */
struct NCCSMChannelConfig {
	NCCSMChannelConfig();
	~NCCSMChannelConfig();
	uint8_t default_plane;					//默认平面
	uint8_t default_cmd_mode;				//默认指令模式
	uint8_t machining_mode;         		//加工模式，0：连续路径；1：准停
	uint8_t real_axis_number;               //真实的通道轴数量
	uint8_t axis_number;                    //经过轴号映射后的通道轴数量
	uint8_t real_machine_axis[MAX_AXIS_NUM];		//真实的通道轴对应的机床轴序号
	uint8_t machine_axis[MAX_AXIS_NUM];		//经过轴号映射后的通道轴对应的机床轴序号
	uint8_t geo_parallel_axis[3];			//通道内的几何平行轴序号
	uint8_t max_prog_num;					//连续非加工程序段（在刀具补偿平面上投影是否有移动）最大的数目
	uint8_t tool_length_comp_type;			//刀具长度补偿类型，包括A，B，C三种类型
	uint8_t tool_radius_establish_type;		//刀具半径补偿起刀（取消刀补）的类型，包括A，B，C三种类型
	uint8_t tool_radius_turning_type;		//刀具半径补偿转接类型，包括圆弧转接和直线转接
	uint8_t tool_change_mode;			//M06指令是否激活。如果激活，则换刀时需要M06代码进行确认，否则仅为预选刀
	uint8_t restart_mode;					//加工复位模式
	uint8_t dwell_mode;						//暂停模式，0：时间；1：主轴转数
	double max_speed;						//系统最大速度
	double dry_run_speed;					//空运行速度，单位：m/s
	uint8_t trans_enable;        	//圆弧过渡模块使能，1：开启；0：关闭
	uint8_t trans_type;						//type of transition, 0: circle transition; 1: Bezier transition
	double arc_rad_err;						//圆弧圆心到起点和到终点的允许误差
	double spiral_end_err;					//螺线指定终点与实际终点的允许误差
	double smooth_path_max_length;			//平滑插补路径拟合模块被拟合小线段最大长度	//LKN，2017.02.14
	uint8_t tool_up_before_machining;		//加工前是否抬刀
	uint8_t change_tool_pos_index;			//换刀位置对应的参考点序号
	double max_centripetal_acc;				//系统最大向心加速度,单位：m/s2
	double arc_trans_err;					//圆弧过度最大误差
	double arc_trans_angle_high;			//圆弧过度最大角度值
	double arc_trans_angle_low;				//圆弧过度最小角度值
	uint8_t tool_parallel_axis;				//该通道刀具平行轴序号，该序号是本通道内的轴序号
	uint8_t spindle_index;					//主轴序号
	uint8_t mcp_type;						//MCP类型
	uint8_t f0_ratio_user_defined;			//F0自定义倍率是否有效
	uint8_t f0_ratio;						//F0倍率值
	uint8_t servo_tool_magazine;			//是否为伺服刀库
	uint8_t h_code_mask[MAX_H_NUM];			//H补偿是否创建
	uint8_t d_code_mask[MAX_D_NUM];			//D补偿是否创建
	uint8_t t_code_mask[MAX_TOOL_NUM];   //T刀具是否创建
	uint8_t quick_move_mode;        		//快速定位模式,0:直线型，1：非直线型
	uint8_t manual_rapid_ratio;     		//手动快速移动速度倍数
	uint8_t tapping_mode;					//G74/G84攻丝模式，0：柔性攻丝，1：刚性攻丝
	uint8_t real_spindle_index;				//真实的未经映射的主轴序号
	uint8_t protect_zone_type;				//保护区域类型，0：区内为保护区，1：区外为保护区
	uint8_t protect_zone_checkpoint;		//保护区域检查点，0：刀尖点，1：控制点
	double protect_zone_limit0[3];			//保护区域边界1
	double protect_zone_limit1[3];			//保护区域边界2
	//刀库数据
	NCCSMToolMagazine tool_magazine;
	//轴配置数据指针
	NCCSMAxisConfig* channel_axis_config[MAX_AXIS_NUM];	//该通道对应的轴配置数据指针
	ChannelAxisMap axis_map;
};

/*
 * @brief 通道状态
 */
struct ChannelState {
	uint8_t channel_index;              //通道号
	char cur_nc_file_name[MAX_FILE_NAME_LEN];	//当前加工主程序文件名
	//char cur_plc_file_name[MAX_FILE_NAME_LEN];	//当前plc文件名
	uint8_t channel_mode;			//通道模式
	uint16_t machining_state;       //加工状态
	uint8_t cur_tool;               //当前刀号，从1开始编号，0无效
	uint8_t cur_coordinate_sys;     //当前坐标系
	uint16_t auto_ratio;            //自动进给倍率
	uint16_t spindle_ratio;         //主轴倍率
	uint16_t rapid_ratio;			//快速进给倍率
	uint16_t manual_ratio;          //手动倍率
	uint32_t manual_step;           //手动步长，0:INVALID;1:X1;2:X10;3:X100;4:X1000
	uint8_t spindle_mode;           //主轴工作方式，0：速度控制方式；1：位置控制方式
	uint32_t restart_line_no;		//下次开始加工行号
	uint32_t part_count;            //加工计数，最大99999999
	uint8_t single_line_mode;       //单段模式是否打开
	uint8_t dry_run_mode;           //空运行模式是否打开
	uint8_t optional_stop_mode;     //选停模式是否打开
	uint8_t handwheel_mode;			//手轮控制模式是否打开
	uint8_t handwheel_contour_mode;	//手轮跟踪模式是否打开
	uint8_t block_skip_mode;		//跳段模式是否打开
	mask_64 returned_to_ref_point;	//是否已回参考点，bit0-bit7分别表示轴0-7是否已回参考点
	int8_t spindle_dir;				//主轴方向，-1：反转；0：停转；1：正转
	uint8_t in_emergency_stop;		//是否处于急停状态，0：否；1：是
	uint8_t es_button_on;			//急停按键是否处于按下状态，每一个bit表示一个急停按键
	uint8_t io_state[IO_NUM];		//IO状态，例如冷却液是否开启
	uint8_t edit_lock;				//程序写保护是否打开
	uint8_t machine_locked;			//机床锁住是否有效
	uint8_t machine_auxiliary_locked;			//机床辅助功能锁住是否有效
	uint32_t alarm_line_no;			//告警行号
	uint8_t is_mda_complete;		//是否MDA执行完毕暂停
	uint8_t is_simulating;			//是否仿真中
	uint8_t restart_phase;			//加工复位阶段
};

/*
 * @brief 通道实时状态
 */
struct ChannelRealtimeState {
	uint8_t channel_index;              //通道号
	Position target_pos;				//当前目标位置
	Position cur_pos;					//当前实际位置
	double path_remains[MAX_AXIS_NUM];	//剩余距离
	double spindle_cur_speed; 			//主轴当前转速，单位：转/秒
	double cur_feed_speed; 				//当前进给速度，单位：mm/s
	uint32_t machining_time; 			//加工时间，4个字节分别是天/小时/分/秒
	uint32_t machining_time_remains; 	//剩余加工时间，4个字节分别是天/小时/分/秒
	uint32_t line_no;					//当前行号
	double feed_speed; 					//用户设定进给速度，单位：mm/s
	double manual_speed; 				//手动速度，单位：mm/s
	double spindle_speed;           	//用户设定主轴转速，单位：转/秒
	uint16_t g_code_info[G_CODE_GROUP_NUM];	//G指令模态信息
	uint16_t m_code[4];					//M指令
	double cur_axis_speed[MAX_AXIS_NUM];					//各轴移动速度
	uint8_t tool_no;					//当前刀号
	Position simulate_pos;				//当前仿真位置
	uint32_t sub_line_no;				//sub program line number
	uint8_t preset_tool_no;				//预选刀刀号
	int8_t spindle_dir;					//主轴方向
	char cur_machining_file_name[MAX_FILE_NAME_LEN];	//当前加工程序文件名，可能是子程序
	double wcs_offset_differ[MAX_AXIS_NUM]; 		//当前工件坐标系相对于G54～G59的偏移，单位：mm
	uint8_t exof_mask;					//标记exofs生效的mask。0：exofs生效；1：G92生效
	uint8_t cur_h_code;					//当前H补偿号
	uint8_t cur_d_code;					//当前D补偿号
	uint8_t second_soft_limit_p_valid;	//第二正向软件限位是否生效，bit0~7依次为1-8轴
	uint8_t second_soft_limit_n_valid;	//第二负向软件限位是否生效，bit0~7依次为1-8轴
	double tool_comp_vector[3];	//刀具补偿矢量,用于HMI计算工件坐标
	uint8_t insert_line_no;				//表示进行刀具半径补偿时插入的路径号码
	uint32_t serial_number;				//加工行顺序号
};

//错误类型，用于告警显示
enum ErrorType {
	ERROR_NONE = 0,
	//系统告警
	ERR_EMERGENCY_STOP = 1,			//紧急停止
	PLC_ALARM_ERR,					//PLC告警
	BOARD_TEMPERATURE_EXCEED_ERR,	//主板温度过高
	INTERPOLATION_HEARTBEAT_LOST,	//插补心跳丢失
	MCP_DISCONNECT,					//MCP与NC通信丢失
	DRIVE_NOT_READY,					//驱动器尚未就绪
	NCC_CT_NOT_READY,					//NCC-CT未准备好
	HMI_NOT_READY,					//HMI未准备好
	HMI_NOT_ALIVE,					//HMI工作不正常
	NCC_SM_NOT_ALIVE,					//NCC-SM工作不正常
	NCC_CT_NOT_ALIVE,					//NCC-CT工作不正常
	PLC_NOT_ALIVE,					//PLC工作不正常
	EXT_24V_DOWN,						//外部24V掉电
	TEMP_SENSOR_ALARM,				//温度传感器告警
	SYSTEM_POWER_DOWN_ERR,			//系统电压严重波动
	INTP_CYCLE_TOO_SHORT,			//插补周期设置过短
	PULSE_SEND_ERR,					//脉冲发送错误
	BATTERY_DETECT_FAILED,			//电池电量检测失败
	BATTERY_LOW_CAPACITY,			//主板电池电量不足
	AUTENTICATE_FAIL_ALERT,			//鉴权失败告警
	COMMUNICATION_ERR,				//数据通信异常
	HW_VERSION_INVALID,				//硬件版本号无效
	NCC_CI_NOT_ALIVE,					//NCC-CI工作不正常
	NCC_CI_NOT_READY,					//NCC-CI未准备好

	SAFE_DOOR_OPENED = 300,			//安全门已开启
	SAFE_DOOR_CAN_NOT_OPEN,			//加工过程中安全门禁止开启
	RESET_REQUIRED,					//操作前请复位
	CLEAR_ALARM_REQUIRED,			//操作前清先清除告警
	MCP_RATIO_INVALID,				//MCP倍率档位值无效

	//加工告警
	HAS_NOT_RETURNED_TO_REF_POINT = 1000,  //未回参考点
	RETURN_REF_POS_ERR,				//回参考点失败
	RETURN_REF_POS_DIR_ERR,			//手动回参考点方向错误
	OTHER_AXIS_RETRING_REF_POS,		//其他轴正在回参考点，请等待
	AUTO_RATIO_ZERO,					//自动倍率为0
	MANUAL_RATIO_ZERO,				//手动倍率为0
	RAPID_RATIO_ZERO,					//快速倍率为0
	RETURN_REF_POS_IN_WRONG_MODE,	//该模式下不允许回参考点
	RETURN_REF_POS_WHILE_MACHINE_LOCKED,	//机床锁开启，无法回参考点

	OPEN_NC_FILE_ERR = 1100,			//打开NC文件出错
	OPEN_FILE_ERR,					//打开文件出错
	PLC_RUNNING_CHANGE_FILE_ERR,	//plc正在运行，替换PLC文件失败
	AUTO_MDA_EXCHANGE_ERR,			//运行过程中AUTO和MDA切换，此时需要复位后才可以切换
	SIMULATING_MACHINING_START_ERR,	//仿真或开始加工无效，请复位
	CHANGE_MODE_WHEN_RUNNING,		//尚未停止时无法切换模式
	CYCLE_PAUSE_FAILED,				//暂停加工失败
	NC_FILE_NOT_READY,				//加工文件无效
	TAPPING_ERROR,					//攻丝延时过大
	ROTATE_TO_OPPOSITE_DIR_ERR,		//手动模式下主轴直接向反方向旋转
	SPINDLE_CONTROL_IN_AUTO_MODE,	//自动模式下禁止控制主轴
	MACHINE_AUXILIARY_LOCKED,		//辅助锁开启，此操作禁止
	TSM_SETTING_ERR,					//TSM设置有误
	RESTART_LINE_NO_INVALID,			//加工复位行号无效
	MACHINE_LOCKED,					//机床锁开启，此操作禁止
	LADDER_NOT_MATCH,					//梯形图文件匹配失败
	TOOL_BROKEN = 1115,				//发生断刀，加工停止
	TOOL_BROKEN_DETECT_NOT_SETTED,	//断刀检测未设置
	CHANGE_TOOL_WHILE_SPINDLE_ROTATING,	//主轴旋转中，无法换刀
	WAIT_FOR_RESETTING,				//复位中，请稍候
	WAIT_FOR_UPDATING_PARA,			//更新参数中，请稍候
	RESET_FAILED,						//复位失败，请重新操作
	TOOL_MAGA_ZERO_WHILE_S_ROTATING,						//主轴旋转中，无法刀库回零
	Z_STOP_WHILE_SPINDLE_ROTATING,  //主轴旋转中，Z轴不能移动
	RETURN_REF_INVALID,				//当前状态下不允许回参考点
	AXIS_CONTROL_IN_CUR_MODE,		//该模式下禁止控制各轴
	CHANGE_MODE_WHEN_SIMULATING,	//仿真或轨迹预览时无法切换模式
	WAIT_FOR_CHANGING_TOOL,			//换刀中，请稍候
	SOME_AXIS_NOT_ENABLED,			//部分轴未使能
	MACHINING_ERR,					//加工异常
	AUTO_CHECK_INSTRUMENT_NOT_INSTALLED,					//对刀仪未安装或设置错误
	AUTO_TOOL_MEASURE_FORBIDDEN,		//非就绪状态下禁止自动对刀
	TOOL_DETECT_WHILE_SPINDLE_ROTATING,		//主轴旋转中，无法执行断刀检测
	OP_FORBIDDEN_WHILE_SPINDLE_ROTATING,		//主轴旋转中，此操作禁止
	CHANNEL_AXIS_INTERFERENCE_ERROR,      //通道轴干涉错误    gonghao 20180208
	NO_AXIS_PERMIT,    //未获得轴控制权   gonghao 20180521
	NOT_SHARED_AXIS,   //非共享轴     gonghao 20180524
	TOOL_ARM_NOT_READY,   //刀臂轴不在零位   gonghao 20180528

	//轴告警
	SOFT_LIMIT_EXCEED_PLUS = 2000, 	//软限位超限+
	SOFT_LIMIT_EXCEED_MINUS,   		    //软限位超限-
	HARD_LIMIT_EXCEED_PLUS,  		        //硬件限位超限+
	HARD_LIMIT_EXCEED_MINUS,   		    //硬件限位超限-
	AXIS_NOT_VALID,					                    //轴未使能
	DRIVE_ALARM,						                    //驱动器告警
	AXIS_SPEED_EXCEED,				                //轴速度超限
	REF_POS_CHECK_FAILED,			            //回参考点检查失败

	//主轴告警
	SPINDLE_SPEED_ABNORMAL = 2300,	//主轴速度异常
	SPINDLE_ORIENT_SPEED_ABNORMAL,	//主轴定位速度异常
	SPINDLE_ORIENT_TIMEOUT,			//主轴定位超时
	SPINDLE_OIL_COOLER_ERR,			//油冷机报警，无法控制主轴
	SPINDLE_SPEED_EXCEED,			//主轴速度超限
	SPINDLE_CHANGE_TOOL_POS_TURN,	//主轴禁止旋转
	SPINDLE_VIBRATION_EXCEED,		//主轴振动过大

	//刀库告警
	INVALID_TOOL_NO = 2500,			//无效刀具号
	POT_CONFLICT,						//刀套号冲突
	NO_EMPTY_POT,						//无空刀位
	PLC_CUR_POT_ERR,					//PLC当前刀套号错误
	TOOL_NO_CHANGE_ERR,				//刀具号修改错误
	RESET_WHILE_CHANGING_TOOL,		//换刀时复位，请检查刀库参数
	TOOL_LEN_EXCEED,					//刀具过长，无法自动换刀
	TOOL_R_EXCEED,					//刀具半径过大，无法自动换刀
	TOOL_MAGAZINE_MANUAL_ERROR, 	//刀库运行中禁止进行其他手动操作
	TOOL_MAGAZINE_AXIS_MOVE_FORBIDDEN, 	//刀库轴不允许转动
	INVALID_H_CODE,					//无效H补偿号
	INVALID_D_CODE,					//无效D补偿号
	CHANGE_TOOL_WITH_TOOL_COMPENSATION,					//换刀前请取消刀补
	CHANGE_TOOL_FAILED,     //换刀失败    gonghao 20180126
	//初始化告警
	NC_INIT_ERR = 2700,				//NC初始化失败
	NC_CLEAR_ERR,						//NC退出失败
	SYSTEM_CONFIG_INIT_ERR,			//初始化系统配置出错
	FPGA_CONFIG_ERR,					//FPGA文件传输错误
	PCC_INIT_ERR, 					//PCC初始化出错
	KB_FIRMWARE_INIT_ERR,			//键盘面板初始化出错

	//远程更新告警
	CNC_UPDATE_SVR_ERR,				//连接更新服务器出错
	GET_UPDATE_VER_ERR,				//获取更新程序版本出错
	CURR_VER_LATEST,			    	//当前版本即为最新
	GET_UPDATE_FILE_ERR,				//获取更新程序文件出错
	DTC_UPDATE_SVR_FAIL,				//扫描远程更新服务器失败
	GET_IP_ADDR_FAIL,					//本地IP地址获取失败
	GET_CURR_VER_FAIL,				//本地程序版本号获取失败

	//配置参数错误告警
	SYSTEM_CONFIG_ERR = 3200,		//系统参数设置错误
	MAX_ACC_SET_ERR,					//系统/轴加速度不匹配
	SOFT_LIMIT_SET_ERR,				//软件限位设置错误
	HMI_SAVE_CONFIG_FAILED,			//HMI保存参数失败
	NC_UPDATE_CONFIG_FAILED,			//NC更新参数失败
	POT_SETTING_ERR,					//刀套号设置有误
	DATABASE_UPDATE_NEEDED,			//请更新配置参数数据库=
	READ_CONFIG_DATA_FAILED,			//读取配置参数失败
	HOME_POS_ERR,						//参考点位置设置冲突
	RESET_HOME_REQUIRED,				//复位并回参考点后才可生效
	CHANNEL_AXIS_CFG_ERR,           //通道轴配置错误
	CHANNEL_SYNC_PARA_CFG_ERR,   //通道同步参数设置错误      gonghao 20180207
	CHANNEL_AXIS_SYNC_PARA_CFG_ERR,   //通道轴同步参数配置错误    gonghao 20180207

	//插补,数值范围是400~500,添加：陈晓颖，2012-5-17
	INTERPOLATION_DATA_ERROR = 4000,	//插补计算错误
	DATA_PROCESS_ERROR,					//数据处理错误

	//螺距/反向间隙补偿模块，2014-7-18，陈晓颖
	BACKLASH_INVALID = 4100,			//反向间隙补偿值无效
	BACKLASH_STEP_CONFLICT,			//反向间隙补偿步长大于补偿值
	BACKLASH_STEP_INVALID,			//反向间隙补偿步长值无效
	BACKLASH_STEP_TOO_LARGE,			//反向间隙补偿步长过大
	BACKLASH_STEP_TOO_SMALL,			//反向间隙补偿步长值过小
	SCREW_COMP_VALUE_EXCEED,			//螺距补偿值过大
	SCREW_COMP_OF_ROTARY_AXIS_INVALID,	//旋转轴的螺距补偿值无效

	//编译器错误，编译器错误中error_info为行号
	CHARACTER_ERR = 4300,			//字符错误
	SYNTAX_ERR,						//语法错误
	SEMANTIC_ERR,						//语义错误
	FILE_OPEN_ERR,					//文件打开错误

	//语义分析错误类型
	TOOL_NUMBER_ERR = 4600,			//刀具号错误
	TOOL_NUMBER_EXCEED,             //刀具号超过范围
	DEST_POS_INVALID,					//终点位置超出软限位
	MULTI_M_CODE,						//M代码冲突
	S_SPEED_EXCEED,					//S值超过主轴最大速度， error_info为程序行号
	F_SPEED_EXCEED,					//F值超过系统最大速度，error_info为程序行号
	AXIS_NOT_ENABLED,               //轴未被使能
	AXIS_NAME_ERROR,                //轴名称错误
	SPINDLE_SHOULD_STOP_BEFORE_TAPPING,                //攻丝前应停止主轴
	S_VALUE_ERROR,                  //S赋值错误
	F_VALUE_ERROR,                  //F赋值错误
	L_VALUE_ERROR,                  //L赋值错误
	D_VALUE_ERROR,                  //D赋值错误
	H_VALUE_ERROR,                  //H赋值错误
	M_VALUE_ERROR,                  //M代码数值错误
	M_CODE_REPEAT,                  //M代码重复
	M_CODE_EXCEED,                  //M代码数量过多
	M02_M30_ERR,                    //M02/M30不能在子程序使用
	SUB_LEVEL_EXCEED,               //子程序调用级数过多
	SUB_LOOP_EXCEED,                //子程序循环次数过多
	G22_DATA_INVALID,               //安全区域指定的数据无效
	G23_USAGE_ERROR,                //G23使用错误
	CYCLE_PARA_TYP_ERR,             //固定循环参数错误
	G04_DATA_TYP_ERR,               //G04数据格式错误
	MULTI_HOMO_GROUP_CMD,           //同组G指令冲突
	G53_DATA_INVALID,               //G53数值无效
	AXIS_DATA_REPEAT,               //轴重复赋值
	EXTRA_DATA_REPEAT,              //附加轴重复赋值
	G92_DATA_INVALID,               //G92数值无效
	MACRO_PARA_REPEAT,              //宏程序传参重复
	MACRO_PARA_TYP_ERR,             //固定循环参数类型错误
	MACRO_PARA_EXCEED,              //宏程序参数个数超出范围
	G50_USAGE_ERR,                  //G50使用错误
	MULTI_COORD_TRANSFORM,          //坐标变换指令冲突
	WORKPIECE_COOR_NEEDED,          //请先指定工件坐标系
	G51_DATA_INVALID,               //G51数值无效
	COOR_TRANS_NUM_EXCEED,          //坐标变换次数超出限制
	COOR_TRANS_SHUT_FAIL,           //需要先关闭另一个坐标变换
	G50_1_USAGE_ERR,                //G50.1使用错误
	G51_1_DATA_INVALID,             //G51.1数值无效
	G69_USAGE_ERR,                  //G69使用错误
	G68_DATA_INVALID,               //G68数值无效
	G00_G01_DATA_INVALID,           //直线插补数值无效
	G02_G03_DATA_INVALID,           //圆弧/螺旋插补数值无效
	L_COMPENS_DATA_INVALID,         //长度补偿数值无效
	AXIS_DATA_TYP_ERR,              //轴数据类型错误
	EXTRA_DATA_TYP_ERR,             //附加轴数据类型错误
	ASSIGN_DATA_TYP_ERR,            //左右两侧类型不匹配，不能赋值
	IDEN_UPDATE_FAIL,               //变量更新失败
	IDEN_NAME_INVALID,              //变量名无效
	IDEN_VALUE_TYP_ERR,             //变量类型错误
	ELSE_MATCH_ERROR,               //else语句匹配错误
	IF_MATCH_ERROR,               	//if语句匹配错误
	WHILE_MATCH_ERROR,              //while语句匹配错误
	GOTOF_LINE_ERROR,               //GOTOF要跳转的行号不存在
	GOTOB_LINE_ERROR,               //GOTOB要跳转的行号不存在
	F_DATA_MISSING, 					//进给率设置错误
	ZERO_DIVISOR_ERROR,				//0不能做除数
	FUNC_CALC_FAIL,					//函数计算出错
	FUNC_ARGUMENT_NUM_ERROR,			//函数参数个数错误
	FUNC_ARGUMENT_TYP_ERROR,			//函数参数类型错误
	RIGHT_VALUE_ASSIGN_ERR,			//右值不能做赋值运算
	RIGHT_VALUE_INC_DEC_ERR,			//右值不能做++或--运算
	SELF_INC_FAIL,					//不能做自增运算
	SELF_DEC_FAIL,					//不能做自减运算
	S_VALUE_NOT_SET,					//需要指定主轴速度
	SPINDLE_SHOULD_STOP_BEFORE_CHANGING_TOOL,					//换刀前应停止主轴
	SPINDLE_SHOULD_STOP_BEFORE_ORIENTATION,					//主轴定向前应停止主轴
	P_VALUE_ERROR,                  //P赋值错误
	COMMENT_TERMINATE_MISSING,      //注释符不完整
	CYCLE_RETEAT_ERROR,             //固定循环返回到错误平面
	END_WITHOUT_M30,					//主程序未以M02/M30结束
	GET_SYS_VAR_ERR,                //变量不存在
	G52_DATA_INVALID,               //G52数值无效
	ABSOLUTE_MODE_NEEDED,           //使用绝对坐标建立工件坐标系/局部坐标系
	MULTI_WCS_RESIGN,               //工件坐标系指令冲突
	PARA_ENTRY_ERR,                 //可编程的参数输入出错
	PARA_ENTRY_REPEAT,              //可编程的参数输入赋值重复
	M98_JUMP_ERROR,                 //M98指定的顺序号不存在
	M99_JUMP_ERROR,                 //M99指定的顺序号不存在
	Q_VALUE_ERROR,                  //Q赋值错误
	S_SPEED_EXCEED_TOOL,				//S值超过刀具最大转速， error_info为程序行号
	F_SPEED_EXCEED_TOOL,				//F值超过刀具最大进给速度，error_info为程序行号
	G02_4_DATA_INVALID,             //G02.4数值错误
	G29_USAGE_ERROR,                //使用G29前需要指定中间点
	SERVO_TOOL_MAGAZINE_AXIS_ERR,   //不能使用刀库伺服轴做插补轴
	G04_SINGLE_BLOCK_ERR,           //G04必须在单独程序段内
	TAPPING_SPINDLE_SPEED_EXCEED,	//攻丝转速超过主轴或刀具最大转速
	TAPPING_FEED_EXCEED,				//攻丝进给速度超过系统或刀具最大速度
	SPINDLE_SHOULD_STOP_BEFORE_CH_MODE,	//切换模式前应停止主轴
	RESTART_LINE_NOT_ALLOWED,		//不可从该行加工复位
	G10_G11_INVALID_WHEN_RESTARTING,    //加工复位中G10无法生效
	UNSUPPORT_HELIX_AXIS, 			//不支持螺旋轴向，CNCC-505的修正

	//参数归一化模块报警，陈晓颖，2013-7-15
	PARAM_RADIUS_INVALID = 5000,	//圆弧半径指定的值错误
	PARAM_ARC_CENTER_INVALID,		//圆心指定错误
	PARAM_SPIRAL_PARAM_ERROR,		//圆锥或螺线给定参数指定错误
	PARAM_ERR_FOR_3D_ARC,			//三维圆弧参数指定错误

	//刀补模块错误报警，陈晓颖，2013-7-26
	CANCEL_R_COMP_WITHOUT_MOVE_ERROR = 5200,	//取消刀具半径补偿时没有轴移动
	NO_MOVE_DATA_EXCEED_ERROR,					//刀具半径补偿非加工数据超限
	C_LENGTH_COMP_AXIS_EXCEED,					//C类刀具长度补偿轴个数超限
	TOOL_RADIUS_EXCEED,							//刀具半径过大
	CHANGE_R_COMP_SURFACE_ERROR,				//刀具半径补偿过程中不可改变加工平面
	CHANGE_R_COMP_STAT_CMD_ERROR,				//建立或取消刀具半径补偿指令错误
	END_WITHOUT_CANCEL_LENGTH_COMP,				//程序结束时没有取消刀具长度补偿
	R_COMP_ERR_UNDER_MACHINE_COORD,				//在机床坐标系下不能使用刀具半径补偿
	WRONG_MOV_CMD_FOR_L_COMP_CHANGE,			//刀具长度补偿变化时指定插补指令错误
	RADIUS_COMP_NOT_SUPPORTED_FOR_CURVE_TYPE,	//不支持指定曲线类型的刀具半径补偿
	R_COMP_CHANGE_AFTER_ESTABLISH,				//刀具半径补偿不能在建立后立即改变
	R_COMP_ERR_UNDER_FIXED_CYCLE,				//固定循环中不能使用刀具半径补偿

	//安全区域模块错误报警，陈晓颖，2013-8-26
	PROTECT_ZONE_PARAM_ERROR = 5400,		//安全区域参数设置错误
	EXCEED_PROTECT_ZONE_WARNING,			//程序段超过安全区域报警

	//PCC告警
	PCC_LOAD_CODE_ERR = 6000, 		//PLC读取代码失败
	PCC_NCC_CMD_TYPE_ERROR, 		//NCC-PCC的命令字类型错误
	PCC_LOAD_CODE_ERROR, 			//PCC读取用户代码错误
	PCC_READ_NCC_CMD_BUFFER_ERROR, 	//PCC读取命令缓冲区错误
	PCC_WRITE_NCC_CMD_BUFFER_ERROR, //PCC写NCC-PCC BUFFER错误
	PCC_CMD_TYPE_ERROR, 			//PCC指令类型错误
	PCC_SP_STACK_FULL_ERROR, 		//PCC子程序任务堆栈满错误
	PCC_SP_STACK_EMPTY_ERROR, 		//PCC子程序任务堆栈达到栈底错误
	PCC_CODE_ERROR, 				//PCC CODE有错误
	PCC_STATUS_ERROR, 				//PCC程序状态错误
	PCC_CMD_ADDR_ERROR, 			//PCC指令的地址错误

	RTEX_COMMUNICATION_TIMEOUT_ERROR = 6500, 			//RTEX通讯丢失告警

	//内部测试用报警
	TEST_TOOL_MAGAZINE_ROT_ERROR = 9000, 			//刀盘旋转错误

	//函数返回值错误类型
	INVALID_PARA = 9300, 			//函数输入参数无效
	HW_DATA_NOT_PROCESSED,

	//10000-11000为PLC具体报警号
	PLC_ALARM_START_NUM = 10000,	//PLC报警起始号
	ERROR_TOTAL_NUM
};

/*
 * @brief 坐标变换类型
 */
enum UserCoordType {
	NO_COORD_TYPE = 0,
	SCALE_ON,
	MIRROR_ON,
	ROTATE_ON,
	TRANS_ON,
	SCALE_OFF,
	MIRROR_OFF,
	ROTATE_OFF,
	TRANS_OFF,
	ALL_COORD_OFF,
};

/**
 * @brief 平面标志
 */
enum Surface {
	XY, ZX, YZ, XYZ
};

/*
 * @brief 坐标系类型
 */
enum CoordId {
	MACHINE_COORD,
	G54_COORD,
	G55_COORD,
	G56_COORD,
	G57_COORD,
	G58_COORD,
	G59_COORD,
	G5401_COORD,
	G5402_COORD,
	G5403_COORD,
	G5404_COORD,
	G5405_COORD,
	G5406_COORD,
	G5407_COORD,
	G5408_COORD,
	G5409_COORD,
	G5410_COORD,
	G5411_COORD,
	G5412_COORD,
	G5413_COORD,
	G5414_COORD,
	G5415_COORD,
	G5416_COORD,
	G5417_COORD,
	G5418_COORD,
	G5419_COORD,
	G5420_COORD,
	G5421_COORD,
	G5422_COORD,
	G5423_COORD,
	G5424_COORD,
	G5425_COORD,
	G5426_COORD,
	G5427_COORD,
	G5428_COORD,
	G5429_COORD,
	G5430_COORD,
	G5431_COORD,
	G5432_COORD,
	G5433_COORD,
	G5434_COORD,
	G5435_COORD,
	G5436_COORD,
	G5437_COORD,
	G5438_COORD,
	G5439_COORD,
	G5440_COORD,
	G5441_COORD,
	G5442_COORD,
	G5443_COORD,
	G5444_COORD,
	G5445_COORD,
	G5446_COORD,
	G5447_COORD,
	G5448_COORD,
	G5449_COORD,
	G5450_COORD
};

/**
 * @brief 输入长度指令格式。陈晓颖，2013-4-28
 */
enum LengthProgramMode {
	//绝对指令还是增量指令
	ABOSLUTE_CMD = 0,			//G90：绝对指令
	INCREMENTAL_CMD = 1,		//G91：增量指令

	//直径编程还是半径编程
	DIAMETER_MODE = 0,			//直径编程
	RADIUS_MODE = 1,			//半径编程
};

/*
 * @brief G code
 */
enum GCode {
	G00 = 0, G01 = 10, G02 = 20, G03 = 30, G02_4 = 24, G02_5 = 25,//三维螺旋/圆锥插补类型，（潘丽英，添加于20120806）
	G02_6 = 26,		//二维椭圆类型，（潘丽英，添加于20120806）
	G02_7 = 27,		//三维椭圆类型，（潘丽英，添加于20120806）
	G04 = 40,
	G05_1 = 51,//平滑插补，LKN，2007.02.28
	G05_1_1 = 55,	//Bezier
	G05_2 = 52,
	G09 = 90,
	G10 = 100,	//坐标平移
	G11 = 110,	//坐标平移取消
	G17 = 170,	//坐标平面
	G18 = 180,
	G19 = 190,
	G20 = 200,
	G21 = 210,
	G27 = 270,	//参考点检查
	G28 = 280,	//回参考点
	G29 = 290,	//从参考点返回
	G30 = 300,	//第2，3，4参考点返回
	G30_1 = 301,	//可变参考点返回
	G33 = 330,		//车螺纹
	G33_1 = 331,		//刚性攻丝
	G33_2 = 332,		//刚性攻丝（回程）
	G34 = 340,
	G35 = 350,
	G40 = 400,
	G41 = 410,
	G42 = 420,
	G43 = 430,
	G43_4 = 434,    //开启RTCP，刀具中心点控制(类型1)
	G43_5 = 435,    //开启RTCP，刀具中心点控制(类型2)
	G44 = 440,
	G49 = 490,
	G50 = 500,	//取消比例缩放
	G50_1 = 510,	//取消镜像
	G51 = 510,	//比例缩放
	G51_1 = 511,	//镜像
	G52 = 520,
	G53 = 530,
	G54 = 540,
	G55 = 550,
	G56 = 560,
	G57 = 570,
	G58 = 580,
	G59 = 590,
	G64_1 = 641,
	G68 = 680,
	G69 = 690,
	G73 = 730,
	G74 = 740,
	G76 = 760,
	G80 = 800, //取消固定循环
	G81 = 810,
	G82 = 820,
	G83 = 830, //钻孔循环
	G84 = 840, //攻丝循环
	G85 = 850,
	G86 = 860,
	G87 = 870,
	G88 = 880,
	G89 = 890, //镗孔循环
	G90 = 900,
	G91 = 910,
	G92 = 920,
	G92_1 = 921,
	G93 = 930,
	G94 = 940,
	G95 = 950,
	G98 = 980,
	G99 = 990, //退刀平面选择
	G5401 = 54010,
	G5402 = 54020,
	G5403 = 54030,
	G5404 = 54040,
	G5405 = 54050,
	G5406 = 54060,
	G5407 = 54070,
	G5408 = 54080,
	G5409 = 54090,
	G5410 = 54100,
	G5411 = 54110,
	G5412 = 54120,
	G5413 = 54130,
	G5414 = 54140,
	G5415 = 54150,
	G5416 = 54160,
	G5417 = 54170,
	G5418 = 54180,
	G5419 = 54190,
	G5420 = 54200,
	G5421 = 54210,
	G5422 = 54220,
	G5423 = 54230,
	G5424 = 54240,
	G5425 = 54250,
	G5426 = 54260,
	G5427 = 54270,
	G5428 = 54280,
	G5429 = 54290,
	G5430 = 54300,
	G5431 = 54310,
	G5432 = 54320,
	G5433 = 54330,
	G5434 = 54340,
	G5435 = 54350,
	G5436 = 54360,
	G5437 = 54370,
	G5438 = 54380,
	G5439 = 54390,
	G5440 = 54400,
	G5441 = 54410,
	G5442 = 54420,
	G5443 = 54430,
	G5444 = 54440,
	G5445 = 54450,
	G5446 = 54460,
	G5447 = 54470,
	G5448 = 54480,
	G5449 = 54490,
	G5450 = 54500,
};

//插补附加信息
enum ExtraDataType {
	EX_I = 0,	//I
	EX_J,	//J
	EX_K,	//K
	EX_I1,	//I1
	EX_J1,	//J1
	EX_K1,	//K1
	EX_R,	//R
	EX_AR,	//AR张角
	EX_Q,	//半径增减量
	EX_L,	//循环次数
	EX_RP,	//RP极径
	EX_AP,	//AP极角
};

union IdentValue {
	int* i_ptr;
	double* d_ptr;
	bool* b_ptr;
	string* str_ptr;
};

/*
 * @brief 建立刀补类型，陈晓颖，2013-7-4
 */
enum ToolEstablishType {
	RADIUS_ESTABLISH_A, RADIUS_ESTABLISH_B, RADIUS_ESTABLISH_C
};

/*
 * @brief 刀具半径补偿转接类型，陈晓颖，2013-7-4
 */
enum ToolJointType {
	LINEAR_JOINT, 	//直线型转接
	ROUND_JOINT		//圆弧型转接
};

/*
 * @brief 刀具长度补偿类型，陈晓颖，2013-7-4
 */
enum ToolLengthCompType {
	TOOL_LENGTH_COMP_A, TOOL_LENGTH_COMP_B, TOOL_LENGTH_COMP_C
};

/*
 * @brief M代码
 */
enum MCode {
	M00 = 0, 	//程序暂停
	M01, 		//选停
	M02, 		//程序停止，停留在最后一行
	M03, 		//主轴正转
	M04, 		//主轴反转
	M05, 		//主轴停转
	M06, 		//换刀
	M07,        //开冷却气
	M08 = 8, 	//开冷却水
	M09, 		//关冷却气和冷却水
	M10, 		//主轴夹头夹紧
	M11, 		//主轴夹头松开
	M18 = 18, 	//取消主轴定向
	M19, 		//主轴定向
	M22 = 22, 	//机械手动作
	M23, 		//刀套倒下
	M24, 		//刀套提起
	M29 = 29, 	//刚性攻丝
	M30,		//程序停止，返回程序第一行
	M32 = 32,	//开润滑
	M33,		//关润滑
	M80 = 80,	//断刀检测设置
	M81,		//断刀检测
	M82,      //对刀仪对刀
	M83,      //刀臂回零
	M99 = 99,	//子程序结束
	M100,       //固定循环内的单段标记，20140418pang
	M203 = 203,	//主轴位置控制正转
	M204,		//主轴位置控制反转
	M205,		//主轴位置控制停转
	M206,		//主轴切换成速度模式
	M207,		//主轴切换成位置模式
	M500 = 500, //固定循环开始
	M501, 		//固定循环结束
	M502,		//攻丝循环开始
	M503,		//攻丝循环结束
	M600 = 600,	//X轴未回参考点
	M601,		//Y轴未回参考点
	M602,		//Z轴未回参考点
	M603,		//4轴未回参考点
	MAX_M_NUM = 1000
};

/*
 * @brief 加工复位的阶段
 */
enum RestartPhase {
	NON_RESTART = 0,    //无加工复位，或已经越过了加工复位行
	FAST_SCANNING,      //快速扫描预编译，记录行号到RestartMode
	SEG_COMPILING,      //针对RestartMode的行号做片段编译，该过程中忽略一些语义错误，并将固定循环当作G00处理
	RESTART_PREPARING,  //加工复位前的准备动作，包括抬刀、换刀、转主轴、恢复xy坐标、恢复z坐标等步骤
};

/*
 * @brief 轴类型
 */
enum AxisType {
	LINEAR_AXIS = 0, //直线轴
	ROTARY_AXIS, //旋转轴
	SPINDLE_AXIS, //主轴
	TOOL_MAGAZINE_AXIS, //刀库轴
	TOOL_ARM_AXIS,  //刀臂轴    gonghao20171205
	INVALID_AXIS, //轴无效
};

/*
 * @brief 通道模式
 */
enum ChannelMode {
	INVALID_MODE = 0, EDIT_MODE, //编辑模式
	MANUAL_MODE, //手动
	MDA_MODE, //MDA
	AUTO_MODE, //自动
	MPG_MODE	//手轮
};

/*
 * @brief 速度控制方式
 */
enum {
	CUTTING_MODE = 0,		//切削方式
	TAPPING_MODE,			//G63攻丝方式
	ACCURATE_STOP_MODE,		//G61(G09)准确停止
	AUTO_TURN_RATIO			//G62自动拐角倍率
};

/*
 * @brief transition type
 */
enum {
	CIRCLE_TRANSITION = 0,
	BEZIER_TRANSITION
};

/*
 * @brief 同步指令类型
 */
enum SyncCmdType{
	NO_SYNC_CMD = 0,                   //无同步指令
	WAIT_SYNC_CMD,                      //等待
	GET_AXIS_SYNC_CMD,              //获取共享轴
	RELEASE_AXIS_SYNC_CMD     //释放共享轴
};
#endif //DATA_DEFINITION_H_
