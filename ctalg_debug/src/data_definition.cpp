/**Copyright(C) 2012 A&E. All Rights Reserved.
 *Information in this file is the intellectual property of A&E, and may
 *contains trade secrets that must be stored and viewed confidentially.
 *
 * @file compiler.cc
 * @author 王丽
 * @date 2012-3-6
 * @brief 本文件包含编译器模块与下层模块的接口定义。
 */

#include "data_definition.h"

/*-------------------------------------Basic Functions-------------------------------*/
//坐标系信息
CoordInfo::CoordInfo() {
    Init();
}
void CoordInfo::Init() {
    surface_flag = 0;   //02组G代码
    coord_id = 0;
    for(int i = 0; i < 3; i++){
        surface_vector[i] = 0;
        wcs_offset_differ[i] = 0;
    }
    Reset();
}
void CoordInfo::Reset() {
    build_coord_flag = 0;
    build_wcs_mask = 0;
    for(int i = 0; i < 3; i++) {
        build_coord_dest[i] = 0;
    }
}

bool CoordInfo::CheckMask(uint8_t index) {
    if ((build_wcs_mask & (1 << index)) == 0) {
        return false;
    } else {
        return true;
    }
}

void CoordInfo::SetMask(uint8_t index, uint8_t value) {
    if (value == 1) {
        build_wcs_mask = build_wcs_mask | (1 << index);
    } else {
        build_wcs_mask = build_wcs_mask & (~(1 << index));
    }
}

//坐标值及维度信息
AxisDataMode::AxisDataMode() {
    Init();
}
void AxisDataMode::Init() {
    absolute_flag = 0;
    polar_flag = 0;
    unit_mode = 0;
}

//可编程坐标变换信息
UsrCoordTrans::UsrCoordTrans() {
    Init();
}

UsrCoordTrans::UsrCoordTrans(UsrCoordTrans& usr_coord_trans){
    this->coord_param_mask = usr_coord_trans.coord_param_mask;
    this->coord_type = usr_coord_trans.coord_type;
    for(int i = 0; i < 7; i++){
        this->coord_param[i] = usr_coord_trans.coord_param[i];
    }
}

void UsrCoordTrans::Init() {
    coord_type = NO_COORD_TYPE;
    Reset();
}
void UsrCoordTrans::Reset() {
    coord_type = NO_COORD_TYPE;
    coord_param_mask = 0;
    uint8_t i = 0;
    for (i = 0; i < 7; i++) {
        coord_param[i] = 0;
    }
}
bool UsrCoordTrans::CheckMask(uint8_t index) {
    if ((coord_param_mask & (1 << index)) == 0) {
        return false;
    } else {
        return true;
    }
}
void UsrCoordTrans::SetMask(uint8_t index, uint8_t value) {
    if (value == 1) {
        coord_param_mask = coord_param_mask | (1 << index);
    } else {
        coord_param_mask = coord_param_mask & (~(1 << index));
    }
}


//进给单位、方式等信息
FeedInfo::FeedInfo() {
    Init();
}
void FeedInfo::Init() {
    feed_unit = 0;
    speed_ctrl_mode = 0;
    no_need_lookahead = false;
    usr_target_feed_speed = 0;
    dwell_flag = 0;
    dwell_value = 0;
    cur_speed = 0.0;
    has_f_cmd = false;
}
void FeedInfo::Reset() {
    has_f_cmd = false;
    dwell_flag = 0;
    dwell_value = 0;
}

//主轴转速等信息
SpindleInfo::SpindleInfo() {
    Init();
}
void SpindleInfo::Init() {
    circle_speed_ctrl_flag = 0;
    speed_change_check_flag = 0;
    speed= 0;
    direction = 0;
    dest_position = 0;
    Reset();
}
void SpindleInfo::Reset() {
    direction = 0;
    dest_position = 0;
}

//刀具补偿信息
ToolCompensationInfo::ToolCompensationInfo() {
    Init();
}
void ToolCompensationInfo::Init() {
    r_compensation_type = G40;
    l_compensation_type = G49;
    tool_no = 0;
    h_code = 0;
    d_code = 0;
    Reset();
}
void ToolCompensationInfo::Reset() {
    has_r_compensation = false;
    has_l_compensation = false;
    has_tool_compensated = false;
    insert_line_no = 0;
}


//几何轴位置和进给速度等相关信息
AxisMovData::AxisMovData(uint8_t index) {
    Init(index);
}
void AxisMovData::Init(uint8_t index) {
    radius_mode_mask = 0; //最初都是半径模式
    SetChannelIndex(index);  //gonghao 20170729 默认为0通道
    Reset();
}
void AxisMovData::Reset() {
    int i = 0;
    mask = 0;
    middle_flag = 0;
    dist = 0;
    for (i = 0; i < MAX_AXIS_NUM; i++) {
        dest_pos[i] = 0;
        middle_pos[i] = 0;
    }
    ref_point_index = 0;
}
uint8_t AxisMovData::CheckMask(uint8_t i) {
    if ((mask & ((uint64_t)1 << i)) == 0) {
        return 0;
    } else {
        return 1;
    }
}
void AxisMovData::SetMask(uint8_t i, uint8_t value) {
    if (value == 1) {
        mask = mask | ((uint64_t)1 << i);
    } else {
        mask = mask & (~((uint64_t)1 << i));
    }
}

uint8_t AxisMovData::CheckRadiusModeMask(uint8_t i) {
    if ((radius_mode_mask & ((uint64_t)1 << i)) == 0) {
        return 0;
    } else {
        return 1;
    }
}
void AxisMovData::SetRadiusModeMask(uint8_t i, uint8_t value) {
    if (value == 1) {
        radius_mode_mask = radius_mode_mask | ((uint64_t)1 << i);
    } else {
        radius_mode_mask = radius_mode_mask & (~((uint64_t)1 << i));
    }
}

void AxisMovData::SetChannelIndex(uint8_t index) {
    if(index >= 0 && index < MAX_CHANNEL_NUM)
        channel_index = index;
    else
        channel_index = 0;
}

//插补运动的附加信息
ExtraMovData::ExtraMovData() {
    Init();
}
void ExtraMovData::Init() {
    Reset();
}
void ExtraMovData::Reset() {
    mask = 0;
    int i = 0;
    for (i = 0; i < MAX_EXTRA_DATA_NUMBER; i++) {
        extra_data[i] = 0;
    }
    round_chamfer_state = 0;
    round_chamfer_length = 0;
}
uint8_t ExtraMovData::CheckMask(uint8_t i) {
    if ((mask & (1 << i)) == 0) {
        return 0;
    } else {
        return 1;
    }
}
void ExtraMovData::SetMask(uint8_t i, uint8_t value) {
    if (value == 1) {
        mask = mask | (1 << i);
    } else {
        mask = mask & (~(1 << i));
    }
}

//M辅助代码信息
MCommands::MCommands() {
    Init();
}
void MCommands::Init() {
    Reset();
}
void MCommands::Reset() {
    count = 0;
    int i;
    for (i = 0; i < MAX_M_PER_LINE; i++) {
        m_cmds[i] = 0xffffffff;
    }
}
void MCommands::DelCmd(uint32_t cmd) {
    int i = 0;
    for (i = 0; i < MAX_M_PER_LINE; i++) {
        if (m_cmds[i] == cmd) {
            m_cmds[i] = 0xffffffff;
            count--;
        }
    }
    return;
}
uint8_t MCommands::HasCmd(uint32_t cmd) {
    int i = 0;
    for (i = 0; i < count; i++) {
        if (m_cmds[i] == cmd) {
            return 1;
        }
    }
    return 0;
}
bool MCommands::SetCmd(uint32_t cmd) {
    if (count == MAX_M_PER_LINE) {
        return false;
    } else {
        m_cmds[count] = cmd;
        count++;
        return true;
    }
}
bool MCommands::InsertCmd(uint32_t cmd) {
    if (count == MAX_M_PER_LINE) {
        return false;
    } else if(!HasCmd(cmd)){ 	//只有当前没有cmd时才添加，防止重复
        for(int i = count; i > 0; i--){	//现有cmd后移
            m_cmds[count] = m_cmds[count - 1];
        }
        m_cmds[0] = cmd;	//插入cmd
        count++;
        return true;
    } else {
        return false;
    }
}
//根据LineData中的指令判断当前行插补完成后是否应该停下
bool LineData::NeedToStop() {
    if ((protection_zone_alarm_flag > 0) || m_commands.HasCmd(M19)
            || m_commands.HasCmd(M18) || m_commands.HasCmd(M02)
            || m_commands.HasCmd(M30) || feed_info.dwell_flag
            || m_commands.HasCmd(M06) || m_commands.HasCmd(M03)
            || m_commands.HasCmd(M04) || m_commands.HasCmd(M05)
            || m_commands.HasCmd(M80) || m_commands.HasCmd(M81)
            || m_commands.HasCmd(M206) || m_commands.HasCmd(M207)
            || m_commands.HasCmd(M00) || m_commands.HasCmd(M502)
            || m_commands.HasCmd(M503)
            || m_customMCode.needPause()) {
        return true;
    }
    return false;
}
/*--------------------------------参数输入-------------------------------------*/
ParaEntry::ParaEntry() {
    Init();
}
void ParaEntry::Init() {
    para_entry_index = 0;
    para_entry_id = 0;
    para_entry_values_mask = 0;
    for(int i = 0; i < 3; i++) {
        para_entry_values[i] = 0;
    }
    Reset();
}
void ParaEntry::Reset() {}

bool ParaEntry::CheckMask(uint8_t i) {
    if ((para_entry_values_mask & (1 << i)) == 0) {
        return false;
    } else {
        return true;
    }
}

void ParaEntry::SetMask(uint8_t i,uint8_t value) {
    if (value == 1) {
        para_entry_values_mask = para_entry_values_mask | (1 << i);
    } else {
        para_entry_values_mask = para_entry_values_mask & (~(1 << i));
    }
}

//peitingbin 2017.03.03 添加平滑插补数据及相关函数接口
BSplineMovData::BSplineMovData() {
    Init();
}

void BSplineMovData::Init() {
    b_spline_n=0;
    segment_number=1;
    memset(knot_vector,0.0,sizeof(double)*KNOT_VECTOR_NUMBER);
    memset(para_vector, 0.0, sizeof(double)*PARA_VECTOR_NUMBER);
}

void BSplineMovData::Reset() {
    Init();
}
//peitingbin 2017.03.03
