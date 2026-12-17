#include <ecn_manip/robot_ur10.h>
#include <array>
#include <algorithm>
#include <cmath>
#include <limits>

namespace
{
// Joint frames in base_link, using the dimensions and axes of ur10.urdf.
std::array<vpHomogeneousMatrix, 6> jointFrames(const vpColVector &q)
{
    const double halfPi = std::acos(0.0);
    const double xyz[6][3] = {
        {0, 0, 0.1273}, {0, 0.220941, 0}, {0, -0.1719, 0.612},
        {0, 0, 0.5723}, {0, 0.1149, 0}, {0, 0, 0.1157}
    };
    std::array<vpHomogeneousMatrix, 6> frames;
    vpHomogeneousMatrix baseToJoint;
    for(unsigned int i = 0; i < frames.size(); ++i)
    {
        const double pitch = (i == 1 || i == 3) ? halfPi : 0.0;
        const vpHomogeneousMatrix origin(
            vpTranslationVector(xyz[i][0], xyz[i][1], xyz[i][2]),
            vpRotationMatrix(0, pitch, 0));
        // Joints 1 and 5 rotate about local z; the others about local y.
        const bool zAxis = (i == 0 || i == 4);
        const vpHomogeneousMatrix rotation(vpTranslationVector(),
            vpRotationMatrix(0, zAxis ? 0.0 : q[i], zAxis ? q[i] : 0.0));
        baseToJoint = baseToJoint * origin * rotation;
        frames[i] = baseToJoint;
    }
    return frames;
}
}

void ecn::RobotUR10::init_wMe()
{
    // wrist_3_link -> tool0: includes the lab's extra 0.1 m tool.
    wMe = vpHomogeneousMatrix(vpTranslationVector(0, 0.1922, 0),
                             vpRotationMatrix(-std::acos(0.0), 0, 0));
}

vpHomogeneousMatrix ecn::RobotUR10::fMw(const vpColVector &q) const
{
    return jointFrames(q).back();
}

vpColVector ecn::RobotUR10::inverseGeometry(const vpHomogeneousMatrix &Md,
                                           const vpColVector &q0) const
{
    // The supplied analytical solver uses ee_link, before the lab tool offset.
    vpHomogeneousMatrix eMw;
    eMw[0][0] = eMw[1][1] = eMw[2][2] = 0;
    eMw[1][2] = eMw[0][1] = -1;
    eMw[2][0] = 1;
    eMw[2][3] = -0.1;
    const auto target = Md * eMw;
    vpMatrix solutions(8, 6);
    const int count = ur_kinematics::inverse(target.data, solutions.data, q0[5]);
    vpColVector best = q0;
    double bestDistance = std::numeric_limits<double>::infinity();
    const double turn = 2 * std::acos(-1.0);
    for(int row = 0; row < count; ++row)
    {
        vpColVector candidate(6);
        bool valid = true;
        for(unsigned int i = 0; i < 6; ++i)
        {
            const double angle = solutions[row][i];
            if(!std::isfinite(angle)) { valid = false; break; }
            const double first = std::ceil((q_min[i] - angle) / turn);
            const double last = std::floor((q_max[i] - angle) / turn);
            if(first > last) { valid = false; break; }
            const double nearest = std::max(first, std::min(last,
                std::round((q0[i] - angle) / turn)));
            candidate[i] = angle + nearest * turn;
        }
        if(!valid) continue;
        const auto error = Md.inverse() * fMe(candidate);
        if(error.getTranslationVector().frobeniusNorm() +
           std::abs(error.getThetaUVector().getTheta()) > 1e-5) continue;
        const double distance = (candidate - q0).frobeniusNorm();
        if(distance < bestDistance) { bestDistance = distance; best = candidate; }
    }
    // An unreachable request must not send the arm to an unrelated zero pose.
    return best;
}

vpMatrix ecn::RobotUR10::fJw(const vpColVector &q) const
{
    const auto frames = jointFrames(q);
    const auto wrist = frames.back().getTranslationVector();
    vpMatrix J(6, 6);
    for(unsigned int i = 0; i < frames.size(); ++i)
    {
        const unsigned int axisColumn = (i == 0 || i == 4) ? 2 : 1;
        const vpTranslationVector axis(frames[i][0][axisColumn],
                                       frames[i][1][axisColumn],
                                       frames[i][2][axisColumn]);
        const auto linear = vpTranslationVector::cross(
            axis, wrist - frames[i].getTranslationVector());
        for(unsigned int row = 0; row < 3; ++row)
        {
            J[row][i] = linear[row];
            J[row + 3][i] = axis[row];
        }
    }
    return J;
}
