#include "Path.h"

Path::Path(MatrixXd cpts,VectorXd kv,double us,double ue,QObject *parent)
    :AlgProcessInterface(parent)
{
    beginParameter = us;
    endParameter = ue;
    CtrlPts = cpts;
    knots = kv;
    dimension = CtrlPts.rows()-1;
    NCtrlPts = CtrlPts.cols();
    p = knots.size() - NCtrlPts - 1;
    degree = p;
    isHomogeneous = true;
    qDebug()<<"Path begin us:" << us << "ue:" << ue;
    VectorXd usv(1);
    usv << us;
    VectorXd uev(1);
    uev << ue;
    beginPoint = calculateCurvePts(usv);
//    qDebug() << "beginPoint :" << beginPoint(0,0) << " " << beginPoint(1,0) << " " << beginPoint(2,0) ;
    endPoint = calculateCurvePts(uev);
//    qDebug() << "endPoint :" << endPoint(0,0) << " " << endPoint(1,0) << " " << endPoint(2,0) ;
    usv(0) += 1e-9;
    uev(0) -= 1e-9;
    qDebug()<<"Path middle";
    beginTangent = calculateCurveVec(usv);
    endTangent = calculateCurveVec(uev);
    path_length = calculateCurveLength(us , ue);
    VectorXd v(2);
    v << us , ue;
    VectorXd kbe = calculateCurveCurvature(v);
    beginCurvature = kbe(0);
    endCurvature = kbe(1);
    qDebug()<<"Path end";
}

Path::Path()
{

}int Path::getDimension()
{
    return dimension;
}

int Path::getCurveType()
{
    return curveType;
}

double Path::getBeginParameter()
{
    return beginParameter;
}

double Path::getEndParameter()
{
    return endParameter;
}

VectorXd  Path::getBeginPoint()
{
    return beginPoint;
}

VectorXd  Path::getEndPoint()
{
    return endPoint;
}

VectorXd  Path::getBeginTangent()
{
    return beginTangent;
}

VectorXd  Path::getEndTangent()
{
    return endTangent;
}

double  Path::getTotalLength()
{
    return path_length;
}

double  Path::getBeginCurvature()
{
    return beginCurvature;
}

double  Path::getEndCurvature()
{
    return endCurvature;
}

double  Path::calculateCurveLength(double u_s, double u_e)
{
    VectorXd u_v(5);
    u_v << u_s, (3*u_s + u_e)/4 , (u_s + u_e)/2 , (u_s + 3*u_e)/4 , u_e;
    MatrixXd v = calculateCurveVec(u_v);
    VectorXd d = VectorXd::Zero(5);
    for (int i = 0;i < v.cols();i++)
    {
        for (int j = 0;j < v.rows();j++)
        {
            d(i) = d(i) + v(j,i) * v(j,i);
        }
    }

    for (int i = 0;i < d.size();i++)
    {
        d(i) = sqrt(d(i));
    }

    double L1 = (u_e - u_s)/6 * (d(0) + 4 * d(2) + d(4));
    double L2 = (u_e - u_s)/12 * (d(0) + 4*d(1) + 2*d(2) + 4*d(3) + d(4));
    double L;
    if ( qAbs(L1 - L2) < 1e-8 && qAbs((u_s + u_e)/2.0 - 0.5) > 1e-6)
    {
        L = L2;
    }
    else
    {
        L = calculateCurveLength(u_s , (u_s + u_e)/2) + calculateCurveLength((u_s + u_e)/2 , u_e);
    }
    return L;
}

MatrixXd Path::calculateCurvePts(VectorXd u_array)
{
    MatrixXd Cw = BsplineEval(knots , CtrlPts, u_array);
    VectorXd w = Cw.row(3);
    bool isDiv = true;
    MatrixXd points_w = bsxfun(isDiv, Cw, w);
    MatrixXd points = getSubMatrix(0,3,0,points_w.cols(),points_w);
    // points_w(1:3,:);
    return points;
}

VectorXd Path::tempIterativeN(unsigned int index, unsigned int order)
{
    if (0 == order)
        return CtrlPts.col(index);
    else
    {
        return (tempIterativeN(index, order-1) - tempIterativeN(index-1, order-1) ) *
                (degree-order+1) / (knots(index+degree-order+1) - knots(index) );
    }
}

MatrixXd Path::calculateCurveVec(VectorXd &u_array)
{
    int n = u_array.size();
    MatrixXd result(3,n);
    for (int i = 0; i<n; i++)
    {
//        qDebug()<<"Path calculateCurveVec: " << i;
        result.col(i) = calculateDer1(u_array(i));
    }
    return result;
}

MatrixXd Path::calculateCurveAcc(VectorXd &u_array)
{ 
    int n = u_array.size();
    MatrixXd result(3,n);
    for (int i = 0; i<n; i++)
    {
        result.row(i) = calculateDer2(u_array(i));
    }
    return result;
}

double Path::calculateCurvatureByDerivatives(double u)
{
    std::vector<VectorXd> vec(3, VectorXd::Zero(3) );
    calculateDerN(u, 2, vec);
    /// If dimension != 3
    Vector3d vec1(0.0, 0.0, 0.0), vec2(0.0, 0.0, 0.0);
    for(unsigned int i=0; i<dimension; i++)
    {
        vec1(i) = vec.at(1)(i);
        vec2(i) = vec.at(2)(i);
    }
    Vector3d vecB = vec1.cross(vec2);
    double t = vec1.norm();
    if( t == 0)
    {
//        std::cerr << "The tangential vector is zero." << std::endl;
        return 0.0;
    }
    return vecB.norm() / (t * t * t);
}

VectorXd Path::calculateCurveCurvature(VectorXd &u_array)
{
    int n = u_array.size();
    VectorXd result(n);
    for (int i = 0; i<n; i++)
    {
        result(i) = calculateCurvatureByDerivatives(u_array(i));
    }
    return result;
}

double Path::calculateThresholdCurvature(double vm, double am, double jm,
                                           double ts, double ce)
{
    double v1 = 8 * ce / (pow(vm,2) * pow(ts,2) + 4 * pow(ce,2));
    double v2 = am / pow(vm,2);
    double v3 = sqrt(jm / pow(vm,3));
    VectorXd v;
    double kcr = v1;
    //v << v1,v2,v3;
    kcr = kcr < v2 ? kcr:v2;
    kcr = kcr < v3 ? kcr:v3;
    //kcr = v.min();
    return kcr;
}

VectorXd  Path::divCurveToSegments(double vm, double am,
                                double jm, double ts, double ce)
{
    VectorXd  critical_u;
    //bool uniq_index;
    if (p == 1)
    {
        critical_u.resize(knots.size()-2);
        for (int i = 1;i < knots.size()-1;i++)
        {
            critical_u(i-1) = knots(i);
        }
        return critical_u;
    }
    else if (p == 2)
    {
        critical_u = RemoveRepeat(knots);
        return critical_u;
    }
    //% 找出曲线中的1重节点\

    QList<bool> one_critical_index;
    //one_critical_index = (1:length(obj.knots)) < 0;
    for (int i = 0;i < knots.size();i++)
    {
        one_critical_index.append(false);
    }
    int count =0;
    for (int i = p + 1;i <  knots.size() - 2 *p+1;i++)
    {
        VectorXd check_array = getSubVector(i,p,knots);//(i : i + obj.p - 1);
        double check_value = sum(absfun(diff(check_array)));
        if (check_value < 1e-8)
        {
            one_critical_index[i] = true;
            count++;
        }
    }
    VectorXd kk_critical_u(count);
    int j = 0;
    for (int i = 0;i < knots.count();i++)
    {
        if (one_critical_index[i])
        {
           kk_critical_u(j++) = knots[i];
        }
    }
    //kk_critical_u = knots(one_critical_index);
    double kcr = calculateThresholdCurvature(vm, am, jm, ts, ce);
    VectorXd temp_critical_u = get_curvature_peak(kcr);

    //% 两个数列优先插补
    int m = kk_critical_u.size();
    int n = temp_critical_u.size();
    VectorXd old_critical_u;
    if (m == 0)
    {
        old_critical_u = temp_critical_u;
    }
    else if (n == 0)
    {
        old_critical_u = kk_critical_u;
    }
    else
    {
        int m_b = 1;
        int n_b = 1;
        old_critical_u = VectorXd::Zero(m+n);
        for (int i = 0; i <  m + n -1;i++)
        {
            if  ((m_b > m) || (temp_critical_u(n_b) < kk_critical_u(m_b)))
            {
                old_critical_u(i) = temp_critical_u(n_b);
                n_b = n_b + 1;
            }
            else
            {
                old_critical_u(i) = kk_critical_u(m_b);
                m_b = m_b + 1;
            }
        }
    }

    QList<double> critical_u_list;
    if (old_critical_u.size()==0)
    {
        critical_u_list.append(0);
        critical_u_list.append(1);
    }
    else
    {
        for (int i = 0;i < old_critical_u.size();i++)
        {
            if (i == 0)
            {
                critical_u_list.append(0);
                if  (old_critical_u(0) > 0.01)
                {
                    critical_u_list.append(old_critical_u(0));
                }
            }
            else if (i == old_critical_u.size()-1)
            {
                if (old_critical_u(i) < 0.99)
                {
                    critical_u_list.append(old_critical_u(i));
                }
                critical_u_list.append(1.0);
            }
            else
            {
                if (old_critical_u(i+1) - old_critical_u(i) > 1e-4)
                {
                    critical_u_list.append(old_critical_u(i));
                }
            }
        }
    }
    critical_u.resize(critical_u_list.size());
    for (int i = 0;i < critical_u_list.size();i++)
    {
        critical_u[i] = critical_u_list[i];
    }
    return critical_u;
}

//function critical_u = divCurveToSegments(obj, vm, am, jm, ts, ce)
VectorXd Path::get_curvature_peak(double kcr,double u_s,double u_e, VectorXd u_in)
{
//   if (u_s > 0.016)
//   {
//        qDebug() << "get_curvature_peak us: " << u_s << "ue: " << u_e;
//   }
   VectorXd u_v(5);
   u_v << u_s , (3*u_s + u_e)/4, (u_s + u_e)/2, (u_s + 3*u_e)/4, u_e;
   MatrixXd v = calculateCurveVec(u_v);
   VectorXd d = sqrtfun(squrefun(v.row(0)) + squrefun(v.row(1)) + squrefun(v.row(2)));
   double L1 = (u_e - u_s)/6.0 * (d(0) + 4 * d(2) + d(4));
   double L2 = (u_e - u_s)/12.0 * (d(0) + 4*d(1) + 2*d(2) + 4*d(3) + d(4));
   double zero_eps = 1e-3;
   VectorXd u_ts(7);
   VectorXd u_array;
   if (qAbs(L1 - L2) < 1e-6 && qAbs((u_s + u_e)/2 - 0.5) > 1e-6)
   {
       if (u_s > 1e-6 && u_e < 1 - 1e-6)
       {
           u_ts << u_s - 1e-6 ,u_s, (3*u_s + u_e)/4, (u_s + u_e)/2, (u_s + 3*u_e)/4, u_e , u_e + 1e-6;
       }
       else
       {
           u_array = u_in;
           return u_array;
       }
       VectorXd cuv = calculateCurveCurvature(u_ts);
       QList<bool> condition1 =Cmpfun(getSubVector(1,5,cuv), kcr, true);
       QList<bool> condition2 =Cmpfun(getSubVector(1,5,cuv)-getSubVector(0,5,cuv), zero_eps, true);
       QList<bool> condition3 =Cmpfun(getSubVector(1,5,cuv)-getSubVector(2,5,cuv), zero_eps, true);
       //condition = condition1 & condition2 & condition3;
       QList<int> satisfied_index;
       for (int i = 0;i < condition1.size();i++)
       {
           if (condition1[i]&condition2[i]&condition3[i])
           {
               satisfied_index.append(i);
           }
       }
       //satisfied_index = find(condition > 0, 1);
       if (!satisfied_index.isEmpty())
       {
           u_array.resize(u_in.size()+satisfied_index.size());
           for (int j = 0; j < u_in.size(); j++)
           {
               u_array(j) = u_in(j);
           }

           for (int i = u_in.size() ;i < u_in.size() + satisfied_index.size();i++)
           {
               satisfied_index[i]++;
               u_array(i) = u_ts(satisfied_index[i]);
           }
           //u_array = u_in, u_ts(satisfied_index + 1)];
       }
       else
       {
           u_array = u_in;
       }
   }
   else
   {
       VectorXd u_array_begin = get_curvature_peak(kcr,  u_s , (u_s + u_e)/2, u_in);
       VectorXd u_array_end = get_curvature_peak(kcr,  (u_s + u_e)/2 , u_e, u_in);
       u_array.resize(u_array_begin.size()+u_array_end.size());
       u_array << u_array_begin,u_array_end;
   }
   return u_array;
}

void Path::get_curve_length_kv(double u_s, double u_e,
                    double max_error,  VectorXd u_in,double &L,VectorXd &kv)
{
   VectorXd u_v;
   u_v << u_s , (3*u_s + u_e)/4, (u_s + u_e)/2, (u_s + 3*u_e)/4, u_e;
   VectorXd v = calculateCurveVec(u_v);
   //d = sqrt(v(1,:).^2 + v(2,:).^2 + v(3,:).^2);
   VectorXd d = sqrtfun(squrefun(v.row(0)) + squrefun(v.row(1)) + squrefun(v.row(2)));
   double L1 = (u_e - u_s)/6 * (d(1) + 4 * d(3) + d(5));
   double L2 = (u_e - u_s)/12 * (d(1) + 4*d(2) + 2*d(3) + 4*d(4) + d(5));
   double L_error = abs(L1 - L2);
   //VectorXd kv;
   if (L_error < max_error)
   {
      L = L2;
      //kv.resize(u_in.size()+u_e.size());
      kv << u_in,u_e;
   }
   else
   {
      double L3,L4;
      VectorXd k1,k2;
      get_curve_length_kv(u_s , (u_s + u_e)/2,max_error, u_in,L3,k1);
      get_curve_length_kv((u_s + u_e)/2 , u_e ,max_error, u_in,L4,k2);
      L = L3 + L4;
      kv<<k1;
      kv<<k2;
   }
}

MatrixXd Path::alphaMatrix(double u, unsigned int uIndex)
{
    MatrixXd mat(degree , degree);
    int i, j;
    for (i=1; i<degree; i++)
    {
        for (j=0; j<i; j++)
        {
            mat(j, i) = (u- knots(uIndex-i+j) ) /
                    (knots(uIndex+1+j) - knots(uIndex-i+j) );

        }
    }
    return mat;
}

void Path::calculateDerN(double u, unsigned int order, std::vector<VectorXd> &rst)
{
    int uIndex, i, j;
//    qDebug()<<"Path calculateDerN begin1: " << u;
    uIndex = findSpan(u, p, knots);

    MatrixXd N = DersBasisFuns(u, uIndex, p , order, knots);
    std::vector<VectorXd> rstTemp(order+1);
    VectorXd temp(4) ;
    int col_num ;
    for (i = 0; i<=order; i++)
    {
        temp = VectorXd::Zero(4);
        for (j = 0; j<=p; j++)
        {
            col_num = uIndex - p + j;
            temp =  temp + N(i,j) * CtrlPts.col(col_num);
        }
        rstTemp[i] = temp;
    }

    /// C=A/W, C'=(A'-W'*C)/W, etc. The NURBS BOOK Eq. (4.6).
    if (isHomogeneous)
    {
        std::vector<VectorXd> tempC(order+1);
        rst[0] = affineHomogenous( rstTemp[0] );
        tempC[0] = rst[0];
        if (order >= 1)
        {
            rst[1] = (rstTemp[1].head(dimension)  - tempC[0]*rstTemp[1][dimension] ) / rstTemp[0][dimension];
            tempC[1] = rst[1];
        }
        if (order >= 2)
        {
            rst[2] = (rstTemp[2].head(dimension) -tempC[1]*(2*rstTemp[1][dimension] ) -
                    tempC[0]*rstTemp[2][dimension] ) / rstTemp[0][dimension];
            tempC[2] = rst[2];
        }
        if (order >= 3)
        {
            rst[3] = (rstTemp[3].head(dimension) - tempC[1]*(3*rstTemp[2][dimension]) -
                    tempC[2]*(3*rstTemp[1][dimension]) - tempC[0]*rstTemp[3][dimension] ) / rstTemp[0](dimension);
            tempC[3] = rst[3];
        }
        if (order >= 4)
        {
            rst[4] = (rstTemp[4].head(dimension) - tempC[1]*(4*rstTemp[3](dimension)) -
                    tempC[2]*(6*rstTemp[2](dimension)) - tempC[3]*(4*rstTemp[1](dimension)) -
                    tempC[0]*rstTemp[4](dimension) ) / rstTemp[0](dimension);
            tempC[4] = rst[4];
        }
        if (order >= 5)
        {
            rst[5] = (rstTemp[5].head(dimension) - tempC[1]*(5*rstTemp[4](dimension)) -
                    tempC[2]*(10*rstTemp[3](dimension)) - tempC[3]*(10*rstTemp[2](dimension)) -
                    tempC[4]*(5*rstTemp[1](dimension) ) - tempC[0]*rstTemp[5](dimension) ) / rstTemp[0](dimension);
            tempC[5] = rst[5];
        }
        if (order >= 6)
        {
            rst[6] = VectorXd::Zero(dimension);
        }
    }
    else
    {
        /// For B-spline, the derivatives of W are always 0.
        rst = rstTemp;
    }
//    qDebug()<<"Path calculateDerN begin10: " << isHomogeneous;
}

VectorXd Path::calculateDer1(double u)
{
//    qDebug()<<"Path calculateDer1 begin: " << u;
    std::vector<VectorXd> rst(2);
    calculateDerN(u, 1, rst);
//    qDebug()<<"Path calculateDer1 end: ";
    return rst.at(1);
}

VectorXd Path::calculateDer2(double u)
{
    std::vector<VectorXd> rst(3);
    calculateDerN(u, 2, rst);
    return rst.at(2);
}










