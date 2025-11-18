#include "Trajectory.h"
#include "Path.h"

Trajectory::Trajectory()
{
    time_begin = 0;
    time_end = 0;

}

Trajectory::Trajectory( Path *onepath, VectorXd &kconstraint, double ts, double ce)
{

    double v1,v2,v3,vm,am,jm;
    time_begin = 0;
    time_end = 0;
    this->oneMiniPath = onepath;
    this->kconstraint = kconstraint;
    path_length = oneMiniPath->getTotalLength();
    vm = kconstraint(0);
    am = kconstraint(1);
    jm = kconstraint(2);
    double ki = oneMiniPath->getEndCurvature();
    if (ki > 0)
    {
        v1 = 2/ts * sqrt(2*ce/ki - ce * ce);
        v2 = sqrt(am/ki);
        v3 = pow(jm/ki/ki, 1.0/3.0);
        ve = v1 > v2? v2: v1;
        ve = v3 > ve? ve: v3;
    }
    else
    {
        ve = vm;
    }
    intp_num = 0;
    this->ts = ts;
    this->ce = ce;
    pre_u = onepath->beginParameter;
    max_u = onepath->endParameter;
    distrib_n = 800;
    distribution_array = VectorXd::Zero(distrib_n+1);
    t = VectorXd::Zero(7);
    T = VectorXd::Zero(7);
    v = VectorXd::Zero(7);
    s = VectorXd::Zero(7);

    VectorXd x;
    x.setLinSpaced( distrib_n + 1 , -6.0, 6.0);
    double min_distrib_value = 1.0 - 1.0/(1 + exp(-6.0));
    double max_distrib_value = 1.0 - 1.0/(1 + exp(6.0));
    double gap_distrib_value = max_distrib_value - min_distrib_value;
    double temp_distrib_value ;

    for (int i = 0 ; i<=distrib_n; i++)
    {
        temp_distrib_value = 1.0 - 1.0/(1 + exp(x(i)));
        distribution_array(i) = (temp_distrib_value - min_distrib_value) / gap_distrib_value;
    }
//    qDebug()<<"Trajectory::Trajectory";
}

Trajectory::~Trajectory()
{
   if (oneMiniPath)
   {
       delete oneMiniPath;
   }
}

void Trajectory::setVs(double vs)
{
    this->vs = vs;
}

void Trajectory::setVe(double ve)
{
    this->ve = ve;
}

double Trajectory::getVs()
{
    return vs;
}

double Trajectory::getVe()
{
    return ve;
}

double Trajectory::getLength()
{
    return path_length;
}


void Trajectory::plan()
{
//    qDebug() << "plan begin" ;
//    return;
    compute_start_stop_time();
}

void Trajectory::interpolation()
{
//    qDebug() << "interpolation begin" ;
    intp_num = intp_num + 1;
    now_u  = u_intp(intp_num);
    VectorXd u_array(1);
    u_array << now_u;
//    qDebug() << "interpolation now_u: " <<  now_u;
    MatrixXd temp_point = oneMiniPath->calculateCurvePts(u_array);
//    qDebug() << "calculateCurvePts";
    now_point << temp_point(0,0),temp_point(1,0),temp_point(2,0);
//    qDebug() << "x: " << temp_point(0,0) << "y: " << temp_point(1,0) << "z: " << temp_point(2,0);
}

void Trajectory::compute_start_stop_time()
{

    double v_max = kconstraint(0);
    double A = kconstraint(1);
    double J = kconstraint(2);
    double v_start = vs;
    double v_end = ve;
    double L = path_length;
    if (v_max < v_start || v_max < v_end)   return;

//    qDebug() << "compute_start_stop_time begin: J: " << J << "A:" << A << "L: " << L  ;
    compute_7_time(v_max, v_start, v_end, J ,A, L);
//    qDebug() << "t:" << t(0) << ":" << t(1) << ":" << t(2) << ":" << t(3)<< ":" << t(4) << ":" << t(5) << ":" << t(6);

    double t_sum = t.sum();
    time_end = t_sum;

//    //总长度小于1个插补周期，不规划
    if (t_sum < ts)     return;

    double tceil = ceil(t_sum / ts) * ts;
    double t_magnification = tceil/ t_sum;

    for (int i = 0; i< 7; i++)
    {
        t(i) = t(i) * t_magnification;
    }

    double vparam = t(0) * t(0) - t(4) * t(4) + t(0) * t(1) - t(4) * t(5);

    if (fabs(vparam) > 1e-6)
    {
        J = (v_end - v_start) / vparam;
    }
    kconstraint(2) = J;

    v(0) = v_start                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                   ;
    v(1) = v(0) + 1.0/2.0* J * t(0) * t(0);
    v(2) = v(1) + J * t(0) * t(1);
    v(3) = v(2) + J * t(0) * t(2) - 1.0/2.0 * J * t(2) * t(2);
    v(4) = v(3);
    v(5) = v(4) - 1.0/2.0 * J *t(4) * t(4);
    v(6) = v(5) - J * t(4) * t(5);

    s(0) = 0;
    s(1) = v_start * t(0) + 1.0/6.0 * J * t(0) * t(0) * t(0);
    s(2) = s(1) + v(1) * t(1) + 1.0/2.0 * J * t(0) * t(1) * t(1);
    s(3) = s(2) + v(2) * t(2) + 1.0/3.0 * J * t(2) * t(2) * t(2);
    s(4) = s(3) + v(3) * t(3);
    s(5) = s(4) + v(4) * t(4) - 1.0/6.0 * J * t(4) * t(4) * t(4);
    s(6) = s(5) + v(5) * t(5) - 0.5 * J * t(4) * t(5) * t(5);

    double L_error = L - s(6) - v(6) * t(6) + 1.0/2.0 * J * t(4) * t(6) * t(6) - 1.0/6.0 * J * t(6) * t(6) * t(6);
//    qDebug() << "t:" << t(0) << ":" << t(1) << ":" << t(2) << ":" << t(3)<< ":" << t(4) << ":" << t(5) << ":" << t(6);
//    qDebug() << "v:" << v(0) << ":" << v(1) << ":" << v(2) << ":" << v(3)<< ":" << v(4) << ":" << v(5) << ":" << v(6);
//    qDebug() << "s:" << s(0) << ":" << s(1) << ":" << s(2) << ":" << s(3)<< ":" << s(4) << ":" << s(5) << ":" << s(6);
//    qDebug() << "L_error: " << L_error;
//    return;
//    qDebug() << "L :" << L << "s(6):" << s(6) << "v(6):" << v(6);
//    qDebug() << "L :" << L << "s(6):" << s(6) << "v(6):" << v(6);

    t_sum = 0;
    for (int i = 0; i< 7; i++)
    {
        T(i) = t(i) + t_sum;
        t_sum = T(i);
    }
    int Tn = round(T(6) / ts);

    double now_t , pre_s, now_s , delta_s, error_s;
    double dtds, dtdsds;
    pre_s = 0;
    VectorXd u_array(Tn + 1);
    u_array(0) = pre_u;
    now_u = pre_u;
    //qDebug() << "Tn :" << Tn;
    for (int i = 1; i <= Tn; i++)
    {  
        now_t = i * ts;
        error_s = computer_onecycle_ds(Tn, i, L_error);
        now_s = compute_time_to_length(now_t) + error_s;
//        if (i < 5)
//        {
//            qDebug() << "now_s :" << now_s;
//        }

        delta_s = now_s - pre_s;
//        qDebug() << "k:" << i << "now_u :" << now_u;
        VectorXd dsdt_vec = oneMiniPath->calculateDer1(now_u);
//        qDebug() << "calculateDer1 :";
        VectorXd dsdtdt_vec = oneMiniPath->calculateDer2(now_u);
//        qDebug() << "calculateDer2 :";
        dtds = 1.0/dsdt_vec.norm();
        dtdsds = -dsdt_vec.dot(dsdtdt_vec)*dtds*dtds*dtds*dtds;
        now_u = now_u + dtds * delta_s + 0.5 * dtdsds * delta_s * delta_s;
        if ( now_u > max_u)
        {
            now_u = max_u;
        }
        pre_s = now_s;
        u_array(i) = now_u;
    }
//    qDebug() << "compute_start_stop_time middle" ;
    double k_para = (max_u - pre_u) / (u_array(Tn) - pre_u);

    VectorXd u_intp_temp(Tn + 1);
//    qDebug() << "compute_start_stop_time middle1" ;
    for (int i = 0; i<=Tn; i++)
    {
        u_intp_temp(i) = k_para * (u_array(i) - pre_u) + pre_u;
    }
    u_intp = u_intp_temp;
//    qDebug() << "compute_start_stop_time end" ;
}

double Trajectory::computer_onecycle_ds(int fit_n,  int k , double serror)
{
    double ds, fit_value;
    int start_index, end_index;
    if (fit_n < 2)
    {
        return 0;
    }
    int i = k -1;
    if (i == (fit_n - 1))
    {
        ds = serror * distribution_array(distrib_n);
    }
    else
    {
        start_index = floor(distrib_n * i /  (fit_n - 1));
//        qDebug() << "computer_onecycle_ds : " << k << ":" << start_index;
        end_index = start_index + 1;
        fit_value = double(distrib_n * i) /  double(fit_n - 1) - floor(distrib_n * i /  (fit_n - 1));
//        qDebug() << "fit_value : " << fit_value;
        ds = distribution_array(start_index) * (1 - fit_value) + fit_value * distribution_array(end_index)   ;
//        qDebug() << "distribution_array(start_index) : " << distribution_array(start_index);
        ds = ds * serror;
    }
    return ds;
}

double Trajectory::compute_time_to_length(double now_t)
{
    double s_l, dt;
    double J = kconstraint(2);

    if (now_t <= T(0))
    {
        dt = now_t;
        s_l = s(0) + v(0) * dt + 1.0/6.0 * J * dt * dt * dt;
    }
    else if (now_t <= T(1))
    {
        dt = now_t - T(0);
        s_l = s(1) + v(1) * dt + 1.0/2.0 * J * T(0) * dt * dt;
    }
    else if (now_t <= T(2))
    {
        dt = now_t - T(1);
        s_l = s(2) + v(2) * dt + 1.0/2.0 *  J * T(0) * dt * dt - 1.0/6.0 *J* dt * dt * dt;
    }
    else if (now_t <= T(3))
    {
        dt = now_t - T(2);
        s_l = s(3) + v(3) * dt;
    }
    else if (now_t <= T(4))
    {
        dt = now_t - T(3);
        s_l = s(4) + v(4) * dt - 1.0/6.0 * J * dt * dt * dt;
    }
    else if (now_t <= T(5))
    {
        dt = now_t - T(4);
        s_l = s(5) + v(5)* dt - 1.0/2.0 * J * (T(4) - T(3)) * dt * dt;
    }
    else
    {
        dt = now_t - T(5);
        s_l = s(6) + v(6) * dt - 1.0/2.0 * J * (T(4) - T(3)) * dt * dt + 1.0/6.0 *J * dt * dt * dt;
    }
    return s_l;
}

void Trajectory::compute_7_time(double v_max, double v_start, double v_end, double J ,double A, double L)
{
    double TOL = 1e-8;
    double s1,s2,s3,pow2s;
    if ((v_max - v_start) >A*A/J)
    {
        s1 = (v_max  + A*A/J - v_start)*(v_max + v_start)/2/A;
        t(0) = A/J;
        t(1) = (v_max - v_start)/A - t(0);
        t(2) = t(0);
    }
    else
    {
        s1 = (v_max + v_start)*sqrt((v_max - v_start)/J);
        t(0) = sqrt((v_max - v_start)/J);
        t(1) = 0;
        t(2) = t(1);
    }

    if ((v_max - v_end) > A*A/J)
    {
        s3  = (v_max  + A*A/J - v_end)*(v_max + v_end)/2/A;
        t(4) = A/J;
        t(5) = (v_max - v_end)/A - t(4);
        t(6) = t(4);
    }
    else
    {
        s3 = (v_max + v_end)*sqrt((v_max - v_end)/J);
        t(4) = sqrt((v_max - v_end)/J);
        t(5) = 0;
        t(6) = t(4);
    }

    if (s1 + s3 <= L)
    {
        s2 = L - s1 - s3;
        t(3) = s2 / v_max;
    }
    else
    {
        t = VectorXd::Zero(7);
        if (abs(v_end - v_start) <= A * A /J)
        {
            pow2s = abs(v_end * v_end * v_end  + v_start * v_end * v_end  - v_start * v_start * v_end - v_start * v_start * v_start)/J;
            s1 = sqrt(pow2s);
        }
        else
        {
            s1 = (abs(v_end - v_start) +  A * A/J)*(v_end + v_start)/2/A;
        }

        if ((s1 - L) > TOL)
        {
            return;
        }

        double v1 = v_max;
        double v0 = v_start > v_end ? v_start : v_end;
        double v_mid = v0;
        double sa,sd,v_new_max;
        sa=0;
        sd=0;
        while(1)
        {
            if ((v_mid-v_start)<=((A*A)/J))
            {
                sa=(v_mid + v_start)*sqrt((v_mid-v_start)/J);
            }
            if ((v_mid - v_start)>((A*A)/J))
            {
                sa=(0.5)*(v_mid + v_start)*((A/J)+(v_mid -v_start)/A);
            }
            if ((v_mid-v_end)<=((A*A)/J))
            {
                sd=(v_end+v_mid)*sqrt((v_mid-v_end)/J);
            }
            if ((v_mid-v_end)>((A*A)/J))
            {
                sd=(0.5)*(v_end+v_mid)*((A/J)+(v_mid-v_end)/A);
            }
            if (qAbs(sa+sd-L)<=TOL)
            {
                v_new_max = v_mid;
                break;
            }
            if ((sa+sd-L)>TOL)
            {
                v1=v_mid;
                v_mid=(v0+v_mid)/2.0;
            }
            if ((sa+sd-L)<(-TOL))
            {
                v0=v_mid;
                v_mid=(v_mid+v1)/2.0;
            }
        }

        if (v_start<v_new_max && (v_new_max-v_start)<=((A*A)/J))
        {
            t(0)=sqrt((v_new_max-v_start)/J);
            t(1) = 0;
            t(2)=sqrt((v_new_max-v_start)/J);
        }
        if (v_start<v_new_max && (v_new_max-v_start)>((A*A)/J))
        {
            t(0)=A/J;
            t(1)=((v_new_max-v_start)/A)-(A/J);
            t(2)=A/J;
        }
        if (v_new_max>v_end && (v_new_max-v_end)<=((A*A)/J))
        {
            t(4)=sqrt((v_new_max-v_end)/J);
            t(5) = 0;
            t(6)=sqrt((v_new_max-v_end)/J);
        }
        if (v_new_max>v_end && (v_new_max-v_end)>((A*A)/J))
        {
            t(4)=A/J;
            t(5)=((v_new_max-v_end)/A)-(A/J);
            t(6)=A/J;
        }
    }

}











