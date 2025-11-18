#include "AlgProcessInterface.h"

AlgProcessInterface::AlgProcessInterface(QObject *parent)
    :QObject(parent)
{

}

MatrixXd AlgProcessInterface::bsxfun(bool isDiv,MatrixXd &v1,VectorXd &v2)
{
   int rows = v1.rows();
   int cols = v1.cols();
   MatrixXd Vres(rows,v1.cols());
   if (isDiv)
   {
       for (int i  = 0; i < rows;i++)
       {
           for (int j = 0;j < cols;j++)
           {
              Vres(i,j)= v1(i,j)/v2(j);
           }
       }
   }
   else
   {
       for (int i  = 0; i < rows;i++)
       {
           for (int j = 0;j < cols;j++)
           {
              Vres(i,j)= v1(i,j)*v2(j);
           }
       }
   }
   return Vres;
}

MatrixXd AlgProcessInterface::getSubMatrix(int startRow,int rows,int startCol,
                            int cols,MatrixXd &mat)
{
    MatrixXd res(rows,cols);
    int i1 = 0;
    for (int i = startRow;i < startRow+rows;i++)
    {
        int j1 = 0;
        for (int j = startCol;j < startCol+cols;j++)
        {
            res(i1,j1) = mat(i,j);
            j1++;
        }
        i1++;
    }
    return res;
}

VectorXd AlgProcessInterface::getSubVector(int startIndex,int Len,VectorXd &vec)
{
    VectorXd v;
    v.resize(Len);
    int j = 0;
    for (int i = startIndex;i < startIndex+Len;i++)
    {
       if (i <  vec.size())
       {
           v(j++) = vec(i);
       }
    }
    return v;
}

VectorXd AlgProcessInterface::basisFunction(double u, unsigned int index, unsigned int deg,
                              const VectorXd &knotVec)
{
    VectorXd left = VectorXd::Zero(deg+1);
    VectorXd right = VectorXd::Zero(deg+1);
    VectorXd basisVecNonZero = VectorXd::Zero(deg+1);
    VectorXd basisVecAll = VectorXd::Zero(knotVec.size()-deg-1);
    double saved, temp;
    basisVecNonZero(0) = 1.0;
    for (int32_t j=1; j<=deg; j++)
    {
        left(j) = u - knotVec(index+1-j);
        right(j) = knotVec(index+j) - u;
        saved = 0.0;
        for (int32_t r=0; r<j; r++)
        {
            temp = basisVecNonZero(r) / (right(r+1) + left(j-r) );
            basisVecNonZero(r) = saved + right(r+1) * temp;
            saved = left(j-r)*temp;
        }
        basisVecNonZero(j) = saved;
    }
    for (int32_t j=0; j<=deg; j++)
        basisVecAll(index-deg+j) = basisVecNonZero(j);
    return basisVecAll;
}

MatrixXd AlgProcessInterface::DersBasisFuns(double u, unsigned int index, unsigned int p , unsigned int order,
                       const VectorXd &U)
{
    MatrixXd ders(order+1, p + 1);
    int j,r,k,s1,s2,rk,pk,j1,j2;
    double saved, temp,d;
    double ndu[p+1][p+1]={{0,0}};
    double right[p+1]={0};
    double left[p+1]={0};
    double a[2][p+1]={{0,0}};

    if (order > p)
        order = p;

    if (u > 1.0)
      u = 1.0;

    ndu[0][0] = 1.0;
    for (j = 1; j <= p; j++)
    {
      left[j]  = u - U[index+1-j];
      right[j] = U[index+j] - u;
      saved = 0.0;

      for (r = 0; r < j; r++)
      {
          ndu[j][r] = right[r+1]+left[j-r];
          temp = ndu[r][j-1] / ndu[j][r];
          ndu[r][j] = saved + right[r+1] * temp;
          saved = left[j-r] * temp;
      }

      ndu[j][j] = saved;
    }

    for (j=0;j<=p;j++)
        ders(0,j) = ndu[j][p];

    for (r = 0;r<=p;r++)
    {
        s1=0;  s2=1;
        a[0][0] = 1.0;

        for (k = 1;k<=order;k++)
        {
            d = 0.0;
            rk = r - k; pk = p - k;
            if (r >= k)
            {
                a[s2][0] = a[s1][0]/ndu[pk + 1][rk];
                d = a[s2][0]* ndu[rk][pk];
            }
            if (rk >= -1)     j1 = 1;
            else              j1 = -rk;
            if (r - 1 <=pk)   j2 = k - 1;
            else              j2 = p - r;

            for (j = j1; j<=j2; j++)
            {
                a[s2][j] = (a[s1][j] - a[s1][j - 1])/ndu[pk+1][rk+j];
                d += a[s2][j] * ndu[rk + j][pk];
            }

            if (r <= pk)
            {
                a[s2][k] = -a[s1][k-1]/ndu[pk + 1][r];
                d += a[s2][k]*ndu[r][pk];
            }
            ders(k,r) = d;
            j = s1; s1 = s2;  s2 = j;
        }
    }
    r = p;
    for (k = 1; k<=order; k++)
    {
        for (j = 0; j<=p; j++)
            ders(k,j) = r * ders(k,j);
        r = r * (p-k);
    }
    return ders;
}

/// Basis function, by size numberParameter * numberControlPoints
MatrixXd AlgProcessInterface::basisMatrix(const VectorXd &u, unsigned int deg,
                            const VectorXd &knotVec)
{
    unsigned int num = u.size();
    MatrixXd mat(num, knotVec.size()-deg-1);
    for (unsigned int i=0; i<num; i++)
    {
        int index = findSpan(u(i), deg, knotVec);
        mat.row(i) = basisFunction(u(i), index, deg, knotVec);
    }
    return mat;
}

MatrixXd AlgProcessInterface::BsplineEval(VectorXd &knotVec, MatrixXd &controlPoints,VectorXd &uarray)
{
    int deg = knotVec.size() - controlPoints.cols() - 1;
    MatrixXd basisMat = basisMatrix(uarray, deg,  knotVec);
    MatrixXd res = controlPoints * basisMat.transpose();
    return res;
}


int AlgProcessInterface::findSpan(double u, int p, const VectorXd &knotVec)
{
    int n = knotVec.size() - p - 2;
    if (u >= knotVec(n+1))
        return n;
    int low, high, mid;
    low = p;
    high = n + 1;
    mid = 0.5 * (low + high);
    while (u < knotVec(mid) || u >= knotVec(mid+1) )
    {
        if (u < knotVec(mid) )
            high = mid;
        else
            low = mid;
        mid = 0.5 * (low + high);
    }
    return mid;
}

void AlgProcessInterface::IniMatrix(MatrixXd &mat,double val)
{
    for (int i = 0;i < mat.rows();i++)
    {
        for (int j = 0;j < mat.cols();j++)
        {
            mat(i,j) = val;
        }
    }
}

VectorXd AlgProcessInterface::affineHomogenous(const VectorXd &homoCoor)
{
    unsigned int dim = homoCoor.size() - 1;
    return homoCoor.head(dim) / homoCoor(dim);
}


VectorXd AlgProcessInterface::RemoveRepeat(VectorXd &v)
{
   QMap<double,int> map;
   int j = 0;
   map.insert(v(0),0);
   QList<double> vtmp;
   vtmp.append(v(0));
   for (int i = 1; i < v.size();i++)
   {
       if (map.contains(v(i)))
       {
           continue;
       }
       map.insert(v(i),i);
       vtmp.append(v(i));
   }

   int count = vtmp.count();
   VectorXd v1;
   v1.resize(count);
   for (int i = 0; i < count;i++)
   {
       v1(i) = vtmp[i];
   }
   return v1;
}

VectorXd AlgProcessInterface::diff(VectorXd v)
{
    VectorXd Vres;
    Vres.resize(v.size()-1);
    int j = 0;
    for (int i = 0;i < v.size()-1;i++)
    {
        Vres(j++) = v(i+1)-v(i);
    }
    return Vres;
}

VectorXd AlgProcessInterface::absfun(VectorXd v)
{
    VectorXd Vres;
    Vres.resize(v.size());
    for (int i = 0;i < v.size();i++)
    {
       Vres(i) = fabs(v(i));
    }
    return Vres;
}

double AlgProcessInterface::sum(VectorXd v)
{
    double res = v(0);
    for (int i = 1;i < v.size();i++)
    {
        res += v(i);
    }
    return res;
}

VectorXd AlgProcessInterface::sqrtfun(VectorXd v)
{
    VectorXd Vres;
    Vres.resize(v.size());
    for (int i = 0;i < v.size();i++)
    {
       Vres(i) = sqrt(fabs(v(i)));
    }
    return Vres;
}

VectorXd AlgProcessInterface::squrefun(VectorXd v)
{
    VectorXd Vres;
    Vres.resize(v.size());
    for (int i = 0;i < v.size();i++)
    {
       Vres(i) = pow(fabs(v(i)),2);
    }
    return Vres;
}

QList<bool> AlgProcessInterface::Cmpfun(VectorXd v,double value,bool isfindBigger)
{
    QList<bool> Vres;
    for (int i = 0;i < v.size();i++)
    {
        if (isfindBigger)
        {
            if (v(i) > value)
            {
               Vres.append(true);
            }
            else
            {
               Vres.append(false);
            }
        }
        else
        {
            if (v(i) < value)
            {
               Vres.append(true);
            }
            else
            {
               Vres.append(false);
            }
        }
    }
    return Vres;
}


