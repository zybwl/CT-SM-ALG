#include <iostream>
#include <fstream>
#include <vector>
#include <ShlObj.h>
#include <windows.h>
#include <Commdlg.h>
#include "data_definition.h"
#include "global_include.h"
#include "alg_interface.h"
//#include "log_trace.h"
using namespace std;

NCCCTChannelConfig* g_channel_config;
NCCCTChannelState* g_channel_state;
ChannelRealtimeState* g_realtime_state;
string cnc_output;

//配置系统参数
void ReadGeneralConfig()
{
    if (g_channel_config == NULL)
	{
        g_channel_config =new NCCCTChannelConfig[1];
        g_channel_config[0].default_plane = XY;
        g_channel_config[0].axis_number = 3;//轴个数
        g_channel_config[0].max_speed = 1.0; //系统最大进给速度,单位：m/s
        g_channel_config[0].max_bow_err = 0.002;//系统最大弓高误差，单位：m
        g_channel_config[0].max_centripetal_acc = 1;//系统最大向心加速度,单位：m/s2
        g_channel_config[0].speed_profile_type = 0; //T型加工
        g_channel_config[0].interpolation_cycle = 2000; //加工周期2ms
        for (int index = 0; index < 3; index++)
        {
            g_channel_config[0].channel_axis_config[index] = new NCCCTAxisConfig;
            g_channel_config[0].channel_axis_config[index]->positive_soft_limit1 = 10;// 软限位,单位:m
            g_channel_config[0].channel_axis_config[index]->negative_soft_limit1 = -10;
            g_channel_config[0].channel_axis_config[index]->max_axis_acc = 1.0;
            g_channel_config[0].channel_axis_config[index]->max_axis_dec = 1.0;
            g_channel_config[0].channel_axis_config[index]->max_axis_speed = 6000;
		}
        g_channel_config[0].channel_axis_config[0]->axis_cmd_res = .01;
        g_channel_config[0].channel_axis_config[0]->max_axis_speed = .4; //m/s
        g_channel_config[0].tool_magazine.tool[1].d_code = 1;
        g_channel_config[0].tool_magazine.tool[0].max_f = 6000;
        g_channel_config[0].tool_magazine.tool_radius[0] = .1; //刀具半径
        g_channel_config[0].tool_magazine.tool_len[0] = 5; //刀具磨损
	}
    if (g_channel_state == NULL)
	{
        g_channel_state = new NCCCTChannelState ;
        g_channel_state->channel_mode = AUTO_MODE; //自动模式
        //g_channel_state->restart_phase = NON_RESTART;// 未加工复位
        g_channel_state->single_line_mode = false; //非准停模式
	}
    if (g_realtime_state == NULL)
	{
        g_realtime_state = new ChannelRealtimeState ;
        g_realtime_state->tool_no = 1;
        g_realtime_state->cur_pos.pos[0] = 0;
        g_realtime_state->cur_pos.pos[1] = 0;
        g_realtime_state->cur_pos.pos[2] = 0;

	}
}

char* wcharTochar(const wchar_t * _wchar)
{
    char * _char;
    int len = WideCharToMultiByte(CP_ACP, 0, _wchar, (int)wcslen(_wchar), NULL, 0, NULL, NULL);
    _char = new char[len + 1];
    WideCharToMultiByte(CP_ACP, 0, _wchar, (int)wcslen(_wchar), _char, len, NULL, NULL);
    _char[len] = '\0';
    return _char;
}

string GetFileFullPathName()
{
    string fullname = "";
    OPENFILENAME ofn;			// 公共对话框结构
    TCHAR szFile[MAX_PATH];		// 保存获取文件名称的缓冲区
    ZeroMemory(&ofn, sizeof(OPENFILENAME));
    ofn.lStructSize = sizeof(OPENFILENAME);
    ofn.hwndOwner = NULL;
    ofn.lpstrFile = szFile;
    ofn.lpstrFile[0] = '\0';
    ofn.nMaxFile = sizeof(szFile);
    ofn.lpstrFilter = L"TXT\0*.TXT\0NC\0*.NC\0"; //过滤规则
    ofn.nFilterIndex = 1;
    ofn.lpstrFileTitle = NULL;
    ofn.nMaxFileTitle = 0;
    ofn.lpstrInitialDir = L"E:\\AE8100_Matlab_Test\\data\\input";	//指定默认路径
    ofn.Flags = OFN_PATHMUSTEXIST | OFN_FILEMUSTEXIST;
    if (GetOpenFileName(&ofn))
    {
        //显示选择的文件。
        wchar_t * t = ofn.lpstrFile;
        // 将wchar_t转化为char输出
        fullname = wcharTochar(t);
        return fullname;
    }
}

int OutputData(LineData* data, void* arg0)
{   
    char out_temp[50];
   // memset(out_temp , 0 , 50);
    sprintf(out_temp, "O%dX%.3fY%.3fZ%.3f\n" ,data->line_no,
                      1000*data->axis_mov_data.dest_pos[0],
                      1000*data->axis_mov_data.dest_pos[1],
                      1000*data->axis_mov_data.dest_pos[2]);
    cnc_output += out_temp;
    return 0;
}

void SetPosInMachining(uint8_t axis_index, double pos, void* arg0)
{
}

//将strings按分隔符separator分割成字符串组
vector<string> split(string strings,string separator){
	string::size_type pos;
	vector<string> sub_string;
	strings += separator;
	unsigned int size = strings.size();
	if (strings.substr(size-2,1) == "\r") { //去掉最后换行符
		strings.erase(size-2,1);
		size = size - 1;
	}
	for (unsigned int i = 0; i < size; i++) {
		pos = strings.find(separator, i);
		if (pos < size){
			sub_string.push_back(strings.substr(i, pos - i));
			i = pos + separator.size() - 1;
		}
	}
	return sub_string;
}

//将加工程序读入 加工程序中指令中参数之间用空格隔开
void GetMachineData(LineData* data, string commands){
	vector<string> sub_command = split(commands," ");
	for (unsigned int i = 0; i < sub_command.size(); i ++){
		string command_name = sub_command[i].substr(0,1);//指令名
		if (!command_name.compare("G")) {
			data->has_nc_cmd = true;
			string command_para = sub_command[i].substr(1,sub_command[i].length() - 1); //指令参数
			if (!command_para.compare("41")){
				data->tool_comp_vector[0] = 0.1;
				data->tool_comp_vector[1] = 0.1;
				data->tool_comp_vector[2] = 0.1;
				data->has_tool_compensated = true; //存在刀补指令
			}else if (!command_para.compare("40")){
				data->tool_comp_vector[0] = 0.1;
				data->tool_comp_vector[1] = 0.1;
				data->tool_comp_vector[2] = 0.1;
				data->has_tool_compensated = true; //存在刀补指令
			}else if (!command_para.compare("00")) {
				data->interpolation_flag = 1; //插补标志
                data->interpolation_type = G00; //插补类型
			}else if (!command_para.compare("01")) {
				data->interpolation_flag = 1; //插补标志
                data->interpolation_type = G01; //插补类型
			}else if (!command_para.compare("02")){
				data->interpolation_flag = 1; //插补标志
				data->interpolation_type = G02;
			}
		}else if (!command_name.compare("D")) {
			data->has_nc_cmd = true;
			int no = atoi(sub_command[i].substr(1,sub_command[i].length() - 1).c_str());
			data->tool_no= no; //刀具号
			data->cur_d_code = no; //半径补偿号
		}else if (!command_name.compare("X")) {
			data->has_nc_cmd = true;
			data->interpolation_flag = 1; //插补标志
			data->axis_mov_data.mask |= 1; //将x轴mask
			data->axis_mov_data.dest_pos[0] = atof(sub_command[i].substr(1,sub_command[i].length() - 1).c_str());
            data->axis_mov_data.dest_pos[0] /= 1000;
		}else if (!command_name.compare("Y")) {
			data->has_nc_cmd = true;
			data->interpolation_flag = 1; //插补标志
			data->axis_mov_data.mask |= 1<<1; //将x轴mask
			data->axis_mov_data.dest_pos[1] = atof(sub_command[i].substr(1,sub_command[i].length() - 1).c_str());
            data->axis_mov_data.dest_pos[1] /= 1000;
		}else if (!command_name.compare("Z")) {
			data->has_nc_cmd = true;
			data->interpolation_flag = 1; //插补标志
			data->axis_mov_data.mask |= 1<<2; //将x轴mask
			data->axis_mov_data.dest_pos[2] = atof(sub_command[i].substr(1,sub_command[i].length() - 1).c_str());
            data->axis_mov_data.dest_pos[2] /= 1000;
		}else if (!command_name.compare("F")) {
			data->has_nc_cmd = true;
			data->feed_info.has_f_cmd = true; //表示该行有设置进给速度
			data->feed_info.usr_target_feed_speed = atoi(sub_command[i].substr(1,sub_command[i].length() - 1).c_str()); //用户指定加工速度
            data->feed_info.usr_target_feed_speed /= 60000.0;
            data->feed_info.feed_unit = 0; //进给单位
		}else if (!command_name.compare("M")) {
			data->has_nc_cmd = true;
			string command_para = sub_command[i].substr(1,sub_command[i].length() - 1); //指令参数
			if (!command_para.compare("30")){
				data->m_commands.m_cmds[0] = 30;
				data->m_commands.count = 1;
				data->over_flag = 1; //程序结束
			}
		}
	}
}

string GetFileActualName(string full_name)
{

    vector<string> name_split_vector = split(full_name,"\\");
    int n = name_split_vector.size();
    string last_name = name_split_vector[n-1];
    vector<string> head_end_vector = split(last_name,".");
    string file_name = head_end_vector[0];
    return file_name;
}

void AlgPrintTrace(TraceLevel trace_level, TraceModule module_id, char* trace_message) {
    //g_trace_info->PrintTrace(trace_level, module_id, trace_message);
}

void AlgPrintLog(LogLevel log_level, char* log_message) {
   // g_trace_info->PrintLog(log_level, log_message);
}


int main()
{

    //*******************读入输入数据************************
    string file_fullpath_name = GetFileFullPathName();
    if(file_fullpath_name == "")   return 0;
    ifstream infile;
    infile.open(file_fullpath_name.c_str());   //将文件流对象与文件连接起来
    string file_actual_name = GetFileActualName(file_fullpath_name);

    //********************读取配置文件********************
    uint8_t channel_index = 0;
    ReadGeneralConfig();

    //*******************删除output文件，避免写入不了数据**********
    string output_file_path = "E:\\AE8100_Matlab_Test\\data\\output\\";
    string output_file_name = output_file_path + file_actual_name + ".NC";
    remove(output_file_name.c_str());

    //*******************初始化接口和起点位置*******************
    LineData* data = new LineData;
    memset(data, 0 , sizeof(LineData));
    void* arg = 0;
    AlgInterface* alg_interface = new AlgInterface(channel_index, g_channel_config);
    alg_interface->Init(OutputData, SetPosInMachining,
                        AlgPrintTrace, AlgPrintLog,
                        &g_channel_state[channel_index], &g_realtime_state[channel_index],
                        arg);
    Vector start;
    Vector end;
    start.SetValue(g_realtime_state->cur_pos.pos);

    //******************逐行读入数据并前瞻**************************
    string commands;
    int no = 1;//记录读入行数
    while(getline(infile,commands))
    { //读入一行NC代码
        cout<< commands<<endl;
        data->line_no = no;
        GetMachineData(data, commands); //读入compile_data

//        if (no == 1)
//        {
//            g_realtime_state->cur_pos.pos[0] = data->axis_mov_data.dest_pos[0];
//            g_realtime_state->cur_pos.pos[1] = data->axis_mov_data.dest_pos[1];
//            g_realtime_state->cur_pos.pos[2] = data->axis_mov_data.dest_pos[2];
//            start.SetValue(data->axis_mov_data.dest_pos);
//        }

        end.SetValue(data->axis_mov_data.dest_pos);
        data->axis_mov_data.dist = end.Norm(start);
        start.SetValue(data->axis_mov_data.dest_pos);
        alg_interface->Process(data);
        no = no + 1;
    }

    //*******************从buffer中读出数据并插补*******************
    alg_interface->SetMode(AUTO_MODE);
    alg_interface->SetFeedRate(AUTO_FEED_RATIO, 100);
    alg_interface->Continue();
    while (alg_interface->GetBufLen()>0)
    {
        cout << alg_interface->GetBufLen() << endl;
        alg_interface->Interpolate();
    }

    //*******************输出插补数据，对应CT中的把数据输出到驱动********
    ofstream outfile;
    outfile.open(output_file_name.c_str(),ios::app);
    outfile << cnc_output;
    outfile.close();
    cout << "output cnc_output success" <<endl;

    return 0;
}

