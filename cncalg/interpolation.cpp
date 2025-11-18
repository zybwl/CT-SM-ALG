#include "interpolation.h"

Interpolation::Interpolation(double ts)
{
    traj_num = 0;
    this->ts = ts;
    finish_flag = false;
    now_time = 0;
    isneed_update = true;
    time_duration = 0;
    trajectry_run_num = 0;
}

Interpolation::~Interpolation()
{
   qDeleteAll(trajectoryPool);
   trajectoryPool.clear();
}

void Interpolation::addTraj(Trajectory* traj)
{
    trajectoryPool.push_back(traj);
    traj_num = traj_num + 1;
}

bool Interpolation::isFinished()
{
    return finish_flag;
}

void Interpolation::run()
{
    bool run_flag = false;
    now_time = now_time + ts;
    Trajectory* now_traj;

    while( !run_flag )
    {
        now_traj = trajectoryPool.at(trajectry_run_num);
        run_flag =  now_time >= (now_traj->time_begin - 1e-4) &&
                    now_time < (now_traj->time_end - 1e-4) &&
                    trajectry_run_num <= traj_num;
        if (!run_flag)
        {
            now_point = now_traj->next_point;
            trajectry_run_num = trajectry_run_num + 1;
            qDebug() << "trajectry_run_num: " << trajectry_run_num;
        }
        if(trajectry_run_num >= traj_num)
        {
            finish_flag = true;
            return;
        }
    }

    now_traj->interpolation();
    now_point = now_traj->now_point;

}

void Interpolation::plan()
{
    Trajectory* now_traj;
    Trajectory* pre_traj;
    bidirection_scanning();
    if (traj_num <= 0)  return;
    for (int i = 0; i<traj_num; i++)
    {
        now_traj = trajectoryPool.at(i);
        now_traj->plan();
        if (i > 0)
        {
            pre_traj = trajectoryPool.at(i-1);
            now_traj->time_begin = pre_traj->time_end;
            now_traj->time_end = now_traj->time_end + now_traj->time_begin;
        }
        qDebug() << "plan traj num [ " << traj_num << ":" << i+1 << "]";
    }
    time_duration = now_traj->time_end;
}


void Interpolation::bidirection_scanning()
{
    double vm,am,jm,ce;
    double vs, tl, v1,v2,v3, v_min;
    Trajectory* now_traj;
    Trajectory* next_traj;
    now_traj = trajectoryPool.at(0);
    vm = now_traj->kconstraint(0);
    am = now_traj->kconstraint(1);
    jm  = now_traj->kconstraint(2);
    ce = now_traj->ce;

    traj_num = trajectoryPool.size();
    // backward_scanning
    for (int i = traj_num - 1; i >0; i--)
    {
        now_traj = trajectoryPool.at(i);
        next_traj = trajectoryPool.at(i-1);
        tl = now_traj->getLength();
        vs = now_traj->getVe();
        v1 = newton_iteration(jm ,am, vs, tl, ce);
        v2 = next_traj->getVe();
        v3 = now_traj->getVs();
        v_min = v1 > vm ? vm: v1;
        v_min = v_min > v2 ? v2: v_min;
        v_min = v_min > v3 ? v3: v_min;
        now_traj->setVs(v_min);
        next_traj->setVe(v_min);
    }

    // forward_scanning
    for (int i = 0; i < traj_num - 1; i++)
    {
        now_traj = trajectoryPool.at(i);
        next_traj = trajectoryPool.at(i+1);
        tl = now_traj->getLength();
        vs = now_traj->getVs();
        v1 = newton_iteration(jm ,am, vs, tl, ce);
        v2 = next_traj->getVs();
        v3 = now_traj->getVe();
        v_min = v1 > vm ? vm: v1;
        v_min = v_min > v2 ? v2: v_min;
        v_min = v_min > v3 ? v3: v_min;
        now_traj->setVe(v_min);
        next_traj->setVs(v_min);
    }
}

double Interpolation::newton_iteration(double Ja ,double Acc, double v_s, double L, double TOL)
{
    double intercpt , v_e ,a, b, c, delta;
    double v_next = v_s + TOL/5;
    double F= pow(v_next,3) + v_s * pow(v_next,2) - pow(v_s,2) * v_next - pow(v_s,3) - Ja* L *L;
    double dF=3 * pow(v_next,2) + 2*v_s* v_next - pow(v_s,2);
    while(1)
    {
        intercpt = F/dF;
        if (abs(intercpt)<TOL)
        {
            v_e = v_next - intercpt;
            break;
        }
        else
        {
            v_next = v_next - intercpt;
            F = pow(v_next,3) + v_s * pow(v_next,2) - pow(v_s,2) * v_next - pow(v_s,3) - Ja* L *L;
            dF = 3 * pow(v_next,2) + 2*v_s* v_next - pow(v_s,2);
        }
    }

    if (v_e > (Acc*Acc/Ja + v_s))
    {
        a = Ja;
        b = Acc * Acc;
        c = b * v_s - Ja * v_s * v_s - 2 * Acc * Ja * L;
        delta = sqrt(b * b - 4 * a * c);
        v_e = (-b + delta)/2.0/a;
    }
    return v_e;

}




