/**
 * Copyright(C) 2012 A&E. All Rights Reserved.
 * Information in this file is the intellectual property of A&E, and may
 * contains trade secrets that must be stored and viewed confidentially.
 *
 * @file sys_var_interface.h
 * @author: 龚丽辉
 * @date: 2013-1-11
 * @brief 定义系统配置参数表
 */

#ifndef CONFIG_TABLE_H_
#define CONFIG_TABLE_H_

/*
 * @brief 参数名称映射，保存编号和名称，方便通过编号查找名称
 */
struct VarNameMap{
	int id;
	string name;
};

/*
 * 系统参数名和加工代码使用名之间的映射，为了解决多维变量的读取问题pang20131121
 */
struct ParaNameMap{
    string nc_name;//加工代码使用的参数名
    string table_name;//存在参数表里的参数名
    int type;   //数据类型，int_type,double_type,etc.
    int para_index;//用于多维参数，从0起计
};

/*
 * @brief 系统配置参数编号表
 * 添加或修改此表时，请同时修改var_name配置参数名称表
 */
enum SystemVariable {
	//显示数据
	DIS_SCREEN_SAVER_ON = 10000,			//屏保开启时间，单位：min
	//通用数据
	G_PRODUCT_TYPE = 10001,				//产品型号
	G_SYS_NAME,							//系统名称
	G_CHANNEL_NUM,						//通道数量
	G_MAX_AXIS_NUM,						//最大轴数量
	G_MCP_COUNT,                                           //MCP数量added by gonghao 20170802
	G_INTP_SYNC_FLAG,                                  //插补同步标志  added by gonghao 20171226
	G_INTERFERENCE_CHECK_FLAG,          //干涉检测标志   added by gonghao 20180224
	G_ALARM_TEMPERATURE = 10100,		//主板告警温度
	G_GPIO_SAMPLE_FREQ = 11000,			//GPIO采样频率
	G_GPIO_FILTER_TIME,					//GPIO滤波时间
	G_HW_SAMPLE_FREQ = 11010,			//手轮采样频率
	G_HW_FILTER_TIME,					//手轮滤波时间
	G_SPNDL_SAMPLE_FREQ = 11020,		//主轴采样频率
	G_SPNDL_FILTER_TIME,				//主轴滤波时间
	G_Z_SAMPLE_FREQ = 11030,			//Z信号采样频率
	G_Z_FILTER_TIME,					//Z信号滤波时间
    G_OEM_AE_DEFAULT = 11040,   		//恢复OEM或AE默认值，0为OEM，1为AE
    G_DEBUG_FLAG = 11050,				//调试参数
    G_TRACE_MODULE,						//调试信息模块设置
    G_TRACE_LEVEL,						//调试信息级别设置
    G_GENERAL_VAR_END,
	//通道数据
	CH_CHANNEL_NAME = 20001,			//通道名称
	CH_CHANNEL_AXIS_NUM,				//通道轴数量
	CH_CHANNEL_AXIS_NAME = 20010,		//通道轴名称
	CH_CHANNEL_MACHINE_AXIS,			//通道轴对应的机床轴，1-64
	CH_GEOMETRY_AXIS_NAME = 20020,		//几何轴名称
	CH_PARALLEL_CHANNEL_AXIS = 20030,	//与几何轴平行的通道轴，1-3
	CH_T_PARALLEL_AXIS,					//刀具平行轴，1-64
	CH_SYNC_AXIS_GROUP_NUM = 20050,		//同步轴组数
	CH_SYNC_AXIS_MASTER,				//同步轴主动轴，1-64
	CH_SYNC_AXIS_SLAVE,					//同步轴从动轴，1-64
	CH_INTERPOLATION_CYCLE = 20210,		//插补周期，单位：微秒
	CH_DEFAULT_PLANE,					//默认平面
	CH_DEFAULT_CMD_MOD,					//默认指令模式
	CH_LOOKAHEAD_NUM = 20220,			//前瞻段数
	CH_MAX_NOMOV_PROG_NUM = 20230,		//最大非运动程序段数
	CH_SYS_MAX_SPEED = 20300, 			//系统最大速度，单位：mm(deg)/min
	CH_MANUAL_MOVE_SPEED = 20310,		//手动移动速度，单位：mm(deg)/min
	CH_RAPID_RATIO,						//手动快速移动速度倍数
//	CH_G00_SPEED = 20320,				//G00移动速度
	CH_DRY_RUN_SPEED = 20321,					//空运行速度
	CH_TOOL_MEASURE_SPEED = 20330,		//刀具测量移动速度
	CH_CHANGE_TOOL_SPEED,				//换刀速度
	CH_MACHINING_MODE = 20400,			//加工模式
	CH_RESTART_MODE,					//加工复位模式，0：到轮廓；1：到终点
	CH_SPEED_MODE = 20410,				//速度规划模式，0:	T型曲线规划 1:S型曲线规划
	CH_QUICK_MOVE_MODE = 20420,			//快速定位模式,0:直线型，1：非直线型
	CH_DWELL_MODE = 20430,				//暂停模式，0：暂停值为时间mm，1：暂停值为转数
	CH_HW_MODE = 20440,					//手轮模式
	CH_TOOL_UP_BEFORE_MACHINING = 20500,//加工前是否抬刀
	CH_H_COMP_TYPE = 20550,				//刀具长度补偿类型，0：A类型；1：B类型；2：C类型
	CH_TOOL_R_COMP_TYPE,				//刀具半径补偿类型
	CH_TOOL_R_COMP_TURNING_TYPE,		//刀具半径补偿转接类型
	CH_MAX_BOW_ERR = 20600,				//最大弓高误差，单位:mm
	CH_MAX_CENTRIPETAL_ACC,		 		//最大向心加速度，单位：m/s2
	CH_ARC_RADIUS_ERROR = 20610,		//圆弧半径误差允许
	CH_SPIRAL_END_ERROR = 20620,		//螺线终点误差允许
	CH_CONE_RADIUS_LIMIT = 20630,       //圆锥插补时，当半径小于此值，圆锥插补运动角速度恒定，单位：mm
	CH_TAPPING_COMP_SCALE = 20700,		//攻丝误差补偿系数
	CH_TAPPING_MAX_ACC = 20710,			//刚性攻丝最大加速度
	CH_TAPPING_MAX_STOP_ACC,			//刚性攻丝最大停止加速度
	CH_TAPPING_MAX_JERK,				//刚性攻丝最大加加速度
	CH_TAPPING_MODE,					//G74/G84攻丝模式，0：柔性攻丝，1：刚性攻丝
	CH_TRANS_ENABLE = 20800,			//平滑过度是否开启
	CH_TRANS_ANGLE_HIGH,			    //平滑过度最大角度值
	CH_TRANS_ANGLE_LOW,				    //平滑过度最小角度值
	CH_TRANS_ERR = 20810,			    //平滑过度允许最大误差，单位:mm
	CH_TRANS_TYP = 20815,               //平滑过渡类型
	//peitingbin 2017.03.03 添加平滑插补数据及相关函数接口
	CH_SMTH_MAX_LEN = 20820,			//平滑插补路径拟合模块被拟合小线段最大长度，单位:mm
	//peitingbin 2017.03.03
	CH_FAST_IO_G31 = 20980,    //G31接入的快速IO编号(0-16)，总共16路快速IO，0--表示无G31输入   gonghao  20190102
	CH_ES_TYPE = 21000,					//急停按键类型，0：常闭；1：常开
	CH_ES_WAIT_TIME = 21010,			//急停等待时间，单位：ms
	CH_RS_WAIT_TIME,					//快速停止等待时间，单位：ms
	CH_RS_WAIT_DIS,						//快速停止等待距离，单位:mm
	CH_PROTECT_ZONE_TYPE = 21100,		//安全保护区域类型，0：区内为保护区，1：区外为保护区
	CH_PROTECT_ZONE_CHECKPOINT = 21110,	//安全保护区检查点，0：刀尖点，1：控制点
	CH_PROTECT_ZONE_LIMIT_0,			//安全保护区边界坐标1
	CH_PROTECT_ZONE_LIMIT_1,			//安全保护区边界坐标2
	CH_MCP_RATIO_NUM = 21300,			//MCP档位个数
	CH_MCP_RATIO_CODE,					//MCP倍率编码
	CH_MCP_RATIO_LEVEL,					//MCP倍率档位值设置
	CH_F0_USER_DEFINE_VALID,			//F0自定义倍率是否有效
	CH_F0_RATIO,						//F0自定义倍率值
	CH_EXT_MACRO_G_MOD = 21310,			//G代码调用宏程序模式
	CH_EXT_MACRO_M_MOD,					//M代码调用宏程序模式
	CH_EXT_MACRO_G_NAME = 21320,		//调用宏程序的G代码
	CH_EXT_MACRO_M_NAME,				//调用宏程序的M代码
	CH_PECK_TAP_MOD = 21400,			//深孔攻丝模式
	CH_HIGH_DRILL_RETREAT,  			//高速深钻孔循环的刀具回退量
	CH_PECK_TAP_RETREAT,				//退刀量/近刀空程量
	CH_PECK_DRILL_RETREAT,				//深钻孔循环的进刀空程量
	CH_TOOL_CHANGE_MODE = 21500,		//换刀模式，0：M06换刀；1：T代码换刀
	CH_CHANGE_TOOL_POS = 21511,			//换刀位置
	CH_AVOID_TOOL_POS,					//让刀位置
	CH_SAFE_POS_0 = 21520,				//第一安全位置
	CH_SAFE_POS_1,						//第二安全位置
	CH_SAFE_POS_2,						//第三安全位置
	CH_SAFE_AREA_UPPER = 21550,    //安全区上界  gonghao20180226
	CH_SAFE_AREA_LOWER,                  //安全区下界  gonghao 20180226
	CH_TOOL_MEASURE_POS = 21650,		//刀具测量位置
	CH_TOOL_MEASURE_START_POS,			//刀具轴开始测量位置
	CH_TOOL_BROKEN_DETECT_LEN = 21660,	//断刀检测最小长度
	CH_G_CODE_INIT_CONFIG = 21700,		//G功能组的初始化设置
	CH_G_CODE_RESET,					//G功能组的复位特性
	CH_RESET_VALID = 21705,				//复位是否有效
	CH_PAUSE_VALID,						//进给保持是否有效
	CH_DRIVE_ALARM_CLEAR_TIME = 21710,	//驱动器报警清除时间


    //gonghao 20181206   增加对刀参数
	//自动对刀参数
	CH_TOOL_MEASURE_X_POS = 22000,   //自动对刀X轴位置
	CH_TOOL_MEASURE_Y_POS,                   //自动对刀Y轴位置
	CH_TOOL_MEASURE_Z_SAFE_POS,        //自动对刀Z轴安全位置
	CH_TOOL_MEASURE_Z_START_POS,      //自动对刀Z轴起始位置
	CH_TOOL_MEASURE_Z_LIMIT_POS,      //自动对刀Z轴极限位置
	CH_TOOL_MEASURE_FAST_SPEED,         //自动对刀快速速度
	CH_TOOL_MEASURE_MULTI_LOCK,        //自动对刀接近时倍率固定   0-关  1-开
	CH_TOOL_MEASURE_SLOW_SPEED,       //自动对刀接近慢速速度    mm/min
	CH_TOOL_MEASURE_SLOWER_SPEED,   //自动对刀二次接近慢速速度
	CH_TOOL_MEASURE_BACK_DISTANCE,  //自动对刀Z轴回退距离
	CH_TOOL_MEASURE_ZERO_POS,              //自动对刀刀长为零时Z轴位置
	CH_CHANNEL_VAR_END,

	//偏置数据
	CH_CS_WORKPIECE_OFFSET = 30000,		//工件坐标系偏移位置
	CH_CS_WORKPIECE_ROTATION,			//工件坐标系旋转角度
	CH_EXT_CS_WORKPIECE_OFFSET,			//附加工件坐标系偏移位置
	CH_EXT_CS_WORKPIECE_ROTATION,		//附加工件坐标系旋转角度
	CH_EXOFS_OFFSET,					//外部工件原点偏移位置
	CH_EXOFS_ROTATION,					//外部工件原点旋转角度
	//刀库数据
	CH_T_MAGAZINE_ENABLE = 31000,		//刀库使能
	CH_T_MAGAZINE_TYPE,					//刀库类型，0:斗笠式，1：刀臂式，2：夹臂式
	CH_T_MAX_T_NUM,						//刀库容量
	CH_T_TOOL_TYPE,						//刀具类型
	CH_T_POT,							//刀套号
	CH_T_CUR_TOOL,						//主轴刀号
	CH_T_MAX_S = 31010,					//刀具最大主轴转速
	CH_T_MAX_F,							//刀具最大进给速度
	CH_T_H_CODE = 31020,				//刀具当前H补偿号
	CH_T_D_CODE,						//刀具当前D补偿号
	CH_T_IMG_CUTTER_TIP = 31025,		//刀具假想刀尖号
	CH_T_GEO_COMP = 31030,				//刀具几何形状补偿
	CH_T_GEO_WEAR_COMP,					//刀具几何磨损补偿
	CH_T_RADIUS_COMP,					//刀具半径补偿
	CH_T_RADIUS_WEAR_COMP,				//刀具半径磨损补偿
	CH_T_POT_POS = 31060,				//伺服刀库刀位角度
	CH_T_ZERO_DELAY,					//伺服刀库回零延时
	CH_T_MAX_TOOL_LEN = 31070,			//自动换刀允许最大长度
	CH_T_MAX_TOOL_R,					//自动换刀允许最大半径
	CH_T_H_CODE_MASK = 31075,			//H补偿号是否创建
	CH_T_D_CODE_MASK,					//D补偿号是否创建
    CH_TOOL_VAR_END,

	//轴数据
	A_AXIS_NAME = 40001,				//轴名称
	A_AXIS_TYPE,						//轴类型，0直线轴/1旋转轴/2主轴/3无效
	A_VIRTUAL_AXIS,						//是否虚拟轴
    A_BUS_AXIS_TYPE,                    //是否总线型轴
    A_SHARED_AXIS_TYPE,          //是否共享轴    gonghao 20180507
	A_AXIS_CMD_RES = 40015,				//轴指令精度
	A_AXIS_ENCODER_RES = 40020,			//编码器线数
	A_AXIS_ENCODER_TYP,                 //轴编码器类型
	A_AXIS_ENCODER_REF,                 //轴编码器参考点位置
	A_AXIS_MOV_P_ROUND,                 //伺服轴每转移动距离
	A_PULSE_ACCUMULATION_HIGH,               //脉冲计数累加值高位 fhh
	A_PULSE_ACCUMULATION_LOW,               //脉冲计数累加值低位 fhh
	A_AXIS_ENCODER_REF_HIGH,                 //轴编码器参考点位置高位值 针对四主轴刀臂轴FHH
	A_NEARBY_LOCATE = 40050,			//旋转轴就近定位
	A_ROT_IS_MODULE = 40060,			//旋转轴模数转换
	A_DISPLAY_IS_MODULE,				//旋转轴模数显示
	A_MODULE_RANGE,						//模数范围
	A_MODULE_START,						//模数范围起始角度
	A_MAX_AXIS_SPEED = 40100,			//最大轴速度，单位：mm/min
	A_AXIS_CHANGE_TOOL_SPD,            //换刀过程刀盘速度 @fhh 20170913
	A_AXIS_RETURN_ZERO_SPD,            //刀库回零刀盘转速 @FHH 20170913
	A_G00_SPD,                         //G00速度 @FHH 20170918
	A_AXIS_TOOL_ARM_SPD,   //刀臂移动速度  gonghao 20171206
	A_AXIS_TOOL_ARM_SLOW_SPD,    //刀臂慢速移动速度    gonghao 20171218
	A_AXIS_TOOL_ARM_RET_ZERO_SPD,   //刀臂回零速度  gonghao 20171206
	A_MAX_AXIS_ACC = 40110,				//最大轴运动加速度，单位：m/s2
	A_MAX_AXIS_RAPID_ACC,				//最大轴快速定位加速度，单位：m/s2
	A_MAX_AXIS_DEC,				        //最大轴运动停止加速度，单位：m/s2
	A_MAX_AXIS_RAPID_DEC,				//最大轴快速定位停止加速度，单位：m/s2
	A_MAX_AXIS_JERK = 40120,			//轴最大加加速度
	A_AXIS_ALARM_V_TYPE = 40200,		//轴告警电压类型
	A_AXIS_READY_V_TYPE,				//轴就绪电压类型
	A_AXIS_CONTROL_MOD = 40210,			//轴驱动器控制方式
	A_RETURN_REF_POS_TYPE = 40300,		//回参考点类型
	A_RETURN_REF_POS_INDEX,				//回参考点顺序
	A_RETURN_REF_POS_DIR,				//回参考点方向
	A_NUMERATOR_OF_ELECTRONIC_GEAR_RADIO,//电子齿轮比分子 fhh
	A_DENOMINATOR_OF_ELECTRONIC_GEAR_RADIO,//电子齿轮比分母 fhh
	A_AXIS_HOME_POS_0 = 40310,			//各轴参考点1位置
	A_AXIS_HOME_POS_1,					//各轴参考点2位置
	A_AXIS_HOME_POS_2,					//各轴参考点3位置
	A_AXIS_HOME_POS_3,					//各轴参考点4位置
	A_AXIS_HOME_POS_4,					//各轴参考点5位置
	A_AXIS_HOME_POS_5,					//各轴参考点6位置
	A_AXIS_HOME_POS_6,					//各轴参考点7位置
	A_AXIS_HOME_POS_7,					//各轴参考点8位置
	A_AXIS_HOME_POS_8,					//各轴参考点9位置
	A_AXIS_HOME_POS_9,					//各轴参考点10位置
	A_HOME_POS_SPD_0 = 40330,			//回参考点1速度
	A_HOME_POS_SPD_1,					//回参考点2速度
	A_HOME_POS_SPD_2,					//回参考点3速度
	A_HOME_POS_SPD_3,					//回参考点4速度
	A_HOME_POS_SPD_4,					//回参考点5速度
	A_HOME_POS_SPD_5,					//回参考点6速度
	A_HOME_POS_SPD_6,					//回参考点7速度
	A_HOME_POS_SPD_7,					//回参考点8速度
	A_HOME_POS_SPD_8,					//回参考点9速度
	A_HOME_POS_SPD_9,					//回参考点10速度
	A_T_CHANGE_AXIS_MOVE = 40350,		//换刀时轴是否移动
	A_AXIS_SOFT_LIMIT_1_P = 40360,		//正向各轴软件限位1
	A_AXIS_SOFT_LIMIT_1_N,				//负向各轴软件限位1
	A_AXIS_SOFT_LIMIT_2_P,				//正向各轴软件限位2
	A_AXIS_SOFT_LIMIT_2_N,				//负向各轴软件限位2
	A_AXIS_TOOL_ARM_SLOW_POS = 40370,   //刀臂减速距离  gonghao 20171218
	A_AXIS_TOOL_ARM_START_POS,    //刀臂位置0  gonghao 20171218
	A_AXIS_TOOL_ARM_GET_POS,    //刀臂位置1  gonghao 20171218
	A_AXIS_TOOL_ARM_EXCHANGE_POS,    //刀臂位置2  gonghao 20171218
	A_SPINDLE_V_RANGE = 44000,			//主轴电压范围
	A_SPINDLE_POS_CTRL_V_TYPE,			//主轴速度和位置控制电压类型
	A_SPNDL_MODE_DELAY,					//主轴模式切换延时，单位： ms
	A_SPNDL_SERVO_DELAY,				//主轴伺服控制延时，单位：ms
	A_SPINDLE_DEFAULT_SPEED = 44010,	//主轴默认转速
	A_MAX_SPINDLE_SPEED,				//主轴最大速度，单位：r/min
	A_SPINDLE_DRIVE_MAX_SPEED,			//主轴驱动器最大转速
	A_SPINDLE_PID_P,					//主轴速度PID比例系数
	A_SPINDLE_DRIFT_COMP,               //主轴零漂补偿，单位：r/min
	A_MAX_SPNDL_DRIFT = 44020,			//主轴允许最大零漂
	A_SPNDL_MONITOR_T,					//主轴转速监控等待时间
	A_TAPPING_MAX_SPEED = 44030,		//攻丝功能最大主轴转速
	A_SPINDLE_ORIENT_SPEED = 44040,		//主轴定位速度
	A_SPINDLE_ORIENT_ANGLE = 44050,		//主轴定位角度
	A_SPNDL_SPEED_MODE_DIR = 44060,		//主轴速度模式方向取反
	A_SPNDL_POS_MODE_DIR,				//主轴位置模式方向取反
    A_AXIS_VAR_END,

	//补偿参数
	A_BACKLASH = 45000,					//反向间隙补偿，单位：mm
	A_BACKLASH_STEP,					//反向间隙补偿步长，单位：mm
	A_SCREW_COMP_HOME_NO = 45100,		//参考点对应补偿编号
	A_SCREW_COMP_NUM,					//螺距误差补偿点数
	A_SCREW_COMP_RATIO,					//螺距误差补偿倍率
	A_SCREW_COMP_INTERVAL,				//螺距误差补偿间距，单位：mm
	A_SCREW_COMP_TABLE = 45110,			//螺距误差补偿表，单位：um
	//PLC参数
	P_K_VAR = 50000,					//PLC K变量
	P_DT_VAR,							//PLC K变量
	P_DC_VAR,							//PLC C变量
	P_D_VAR,							//PLC D变量

	//HMI参数
	HMI_CURRENT_CS_STATUS = 80000,
	HMI_CURRENT_DIR_PREFIX = 80010,
	HMI_GENERAL_EDITOR_FILE,
	HMI_EDIT_PROTECT,
	HMI_CURRENT_PAGE,
	HMI_CURRENT_VIEW_MODE,
	HMI_MACHINE_PAGE = 80030,
	HMI_EDIT_PAGE,
	HMI_FILE_MANAGE_PAGE,
	HMI_OFFSET_PAGE,
	HMI_DIAG_PAGE,
	HMI_SYS_PAGE,
	HMI_HELP_PAGE,
	HMI_HELP_ONLINE_FILE = 80200,		//在线帮助当前内容所在文档
	HMI_HELP_ONLINE_KEYWORD,			//在线帮助当前内容关键字
	HMI_GUIDE_ONLINE_STEP,          	//记录在线向导当前执行步骤名称
	HMI_GUIDE_ONLINE_STATE,         	//记录在线向导模式开启与否
	HMI_SIM_X0 = 80300,					//模拟x中心
	HMI_SIM_Y0,							//模拟y中心
	HMI_SIM_Z0,							//模拟z中心
	HMI_SIM_VSIZE,						//模拟范围尺寸
	HMI_SIM_MODE = 80350,				//记录仿真模式
	HMI_CUR_LANGUAGE,					//当前页面显示语言
	HMI_DATA_UNIT,						//当前数据单位
	HMI_USER_LICENSE = 80900,			//用户的权限标识符
	HMI_USER_PASSWORD = 80999,			//用户密码
	//跟多通道相关
	HMI_CHANNEL_MODE = 81000,			//通道模式
	HMI_MACHINING_STATE = 81010,		//加工状态
	HMI_CURRENT_COORD_ID = 81020,		//当前坐标序号
	HMI_WORKING_NC_FILE = 81030,		//当前有效文档
	HMI_MDA_EDITOR_FILE,				//当前MDA编辑器文档
	HMI_WORKING_NC_LINE_STRING,			//当前加工行代码
	HMI_TOTAL_PART_COUNT = 81040,		//总加工计件数
	HMI_PLC_IS_RUNNING = 81050,			//PLC运行与否
	HMI_MACHINE_LOCK_STATE = 81060,		//机床锁当前状态
	HMI_AUX_FUN_LOCK_STATE,				//辅助功能锁当前状态
	HMI_BLOCK_SKIP_STATE,				//记录程序跳段功能是否开启
	HMI_REF_COORD = 81070,				//相对坐标系坐标零点
	HMI_H_CODE = 81080,					//H代码是否创建
	HMI_D_CODE,							//D代码是否创建
	HMI_TOOL_MASK,						//刀具是否创建
	//需新增
	HMI_CH_T_PARALLEL_AXIS, //各通道的刀具平行轴，由其它参数计算得出，12*1
    BUFG = 85000,
	//NC内部变量
	NC_NC_FILE_NAME = 87000,			//保存上次加工文件名
	NC_PART_COUNT,						//保存加工计件数

	SYS_VAR_END							//系统变量参数尾编号
};

#endif //CONFIG_TABLE_H_
