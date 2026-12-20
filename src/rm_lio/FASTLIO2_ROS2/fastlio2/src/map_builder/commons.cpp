#include "commons.h"
namespace
{
template<int Rows>
bool fitPlane(const PointVec &points, double thresh, V4D &out)
{
    Eigen::Matrix<double, Rows, 3> A(points.size(), 3);
    Eigen::Matrix<double, Rows, 1> b(points.size());
    b.setConstant(-1.0);
    for (size_t i = 0; i < points.size(); i++)
    {
        A(i, 0) = points[i].x;
        A(i, 1) = points[i].y;
        A(i, 2) = points[i].z;
    }
    V3D normvec = A.colPivHouseholderQr().solve(b);
    double norm = normvec.norm();
    if (!std::isfinite(norm) || norm == 0.0)
        return false;
    out[0] = normvec(0) / norm;
    out[1] = normvec(1) / norm;
    out[2] = normvec(2) / norm;
    out[3] = 1.0 / norm;
    for (size_t j = 0; j < points.size(); j++)
    {
        if (std::fabs(out(0) * points[j].x + out(1) * points[j].y + out(2) * points[j].z + out(3)) > thresh)
        {
            return false;
        }
    }
    return true;
}
}

bool esti_plane(PointVec &points, const double &thresh, V4D &out)
{
    // The normal five-neighbor fit has fixed dimensions and needs no heap allocation.
    if (points.size() == 5)
        return fitPlane<5>(points, thresh, out);
    return fitPlane<Eigen::Dynamic>(points, thresh, out);
}

float sq_dist(const PointType &p1, const PointType &p2)
{
    return (p1.x - p2.x) * (p1.x - p2.x) + (p1.y - p2.y) * (p1.y - p2.y) + (p1.z - p2.z) * (p1.z - p2.z);
}
