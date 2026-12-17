#include <ecn_manip/robot_kr16.h>
#include <ecn_manip/trig_solvers.h>
#include <algorithm>
#include <array>
#include <cmath>

// Model of Kuka KR16 robot

namespace
{
constexpr std::array<double, 6> jointDirection{-1, 1, 1, -1, -1, -1};

std::array<vpHomogeneousMatrix, 6> jointFrames(const vpColVector &q)
{
  const double halfPi = std::acos(0.0);
  // Modified DH parameters from kr16.yml: alpha, a, theta offset, r.
  const double joints[][4] = {
    {0,       0,     0,      0.675},
    {-halfPi, 0.26,  0,      0},
    {0,       0.68,  halfPi, 0},
    {halfPi,  0.035, 0,      0.67},
    {halfPi,  0,     0,      0},
    {-halfPi, 0,     0,      0},
  };

  std::array<vpHomogeneousMatrix, 6> frames;
  vpHomogeneousMatrix baseToJoint;
  for (unsigned int i = 0; i < frames.size(); ++i)
  {
    const auto &[alpha, a, offset, r] = joints[i];
    const double theta = jointDirection[i] * q[i] + offset;
    const double ca = std::cos(alpha);
    const double sa = std::sin(alpha);
    const double ct = std::cos(theta);
    const double st = std::sin(theta);
    // RotX(alpha) * TransX(a) * RotZ(theta) * TransZ(r)
    vpHomogeneousMatrix transform;
    transform[0][0] = ct;
    transform[0][1] = -st;
    transform[0][3] = a;
    transform[1][0] = ca * st;
    transform[1][1] = ca * ct;
    transform[1][2] = -sa;
    transform[1][3] = -r * sa;
    transform[2][0] = sa * st;
    transform[2][1] = sa * ct;
    transform[2][2] = ca;
    transform[2][3] = r * ca;
    baseToJoint = baseToJoint * transform;
    frames[i] = baseToJoint;
  }
  return frames;
}
}

// Any end-effector to wrist constant transform
void ecn::RobotKr16::init_wMe()
{
  wMe[2][3] = 0.158;  // Tool offset along the wrist z-axis.
}

// Direct Geometry fixed to wrist frame
vpHomogeneousMatrix ecn::RobotKr16::fMw(const vpColVector &q) const
{
  return jointFrames(q).back();
}


// Inverse Geometry
vpColVector ecn::RobotKr16::inverseGeometry(const vpHomogeneousMatrix &Md, const vpColVector &q0) const
{
  // Remove the fixed tool offset to obtain the desired wrist centre.
  const auto [tx,ty,tz] = explodeTranslation(Md);
  q_candidates.clear();
  constexpr double a2 = 0.26, a3 = 0.68, a4 = 0.035;
  constexpr double r1 = 0.675, r4 = 0.67;
  constexpr double tolerance = 1e-10;
  const double pi = std::acos(-1.0);

  // tx*sin(q1) + ty*cos(q1) = 0. On the base axis, retain q1.
  const auto baseAngles = std::hypot(tx, ty) < tolerance
      ? std::vector<double>{q0[0]} : solveType2(tx, ty, 0.0);
  for (double q1 : baseAngles)
  {
    const double c1 = std::cos(q1), s1 = std::sin(q1);
    const double u = tx*c1 - ty*s1 - a2;
    const double v = r1 - tz;
    const double K = (u*u + v*v - a3*a3 - r4*r4 - a4*a4)/(2*a3);

    // -a4*sin(q3) + r4*cos(q3) = K (two elbow branches).
    const double forearm = std::hypot(r4, a4);
    if (std::abs(K) > forearm + tolerance)
      continue;
    for (double q3 : solveType2(-a4, r4, std::clamp(K, -forearm, forearm)))
    {
      const double A = a3 + r4*std::cos(q3) - a4*std::sin(q3);
      const double B = r4*std::sin(q3) + a4*std::cos(q3);

      // -B*sin(q2) + A*cos(q2) = u
      //  A*sin(q2) + B*cos(q2) = v
      for (double q2 : solveType3(-B, A, u, A, B, v))
      {
        const double c23 = std::cos(q2 + q3), s23 = std::sin(q2 + q3);
        vpRotationMatrix R03;
        R03[0][0] = -c1*s23; R03[0][1] = -c1*c23; R03[0][2] = s1;
        R03[1][0] =  s1*s23; R03[1][1] =  s1*c23; R03[1][2] = c1;
        R03[2][0] = -c23;    R03[2][1] =  s23;    R03[2][2] = 0;

        // Column-major names: R36 = {{xx,yx,zx},{xy,yy,zy},{xz,yz,zz}}.
        const auto [xx,xy,xz,yx,yy,yz,zx,zy,zz] = explodeWristMatrix(Md, R03);

        // -cos(q5) = zy (two wrist branches).
        for (double q5 : solveType2(0.0, -1.0, std::clamp(zy, -1.0, 1.0)))
        {
          const double s5 = std::sin(q5);
          if (std::abs(s5) < tolerance)
          {
            // Singular wrist: only q4+q6 (q5=0) or q4-q6 (q5=pi)
            // is known. Choose the closest feasible split to q0.
            const double sign = std::cos(q5) > 0 ? 1.0 : -1.0;
            const double coupled = std::atan2(yx, sign*xx);
            const double lower = q_min[3] + (sign > 0 ? q_min[5] : -q_max[5]);
            const double upper = q_max[3] + (sign > 0 ? q_max[5] : -q_min[5]);
            const int first = static_cast<int>(std::ceil((lower-coupled)/(2*pi)));
            const int last = static_cast<int>(std::floor((upper-coupled)/(2*pi)));
            for (int turn = first; turn <= last; ++turn)
            {
              const double total = coupled + 2*pi*turn;
              const double lo = std::max(q_min[3], sign > 0
                  ? total-q_max[5] : total+q_min[5]);
              const double hi = std::min(q_max[3], sign > 0
                  ? total-q_min[5] : total+q_max[5]);
              if (lo > hi)
                continue;
              const double q4 = std::clamp((q0[3]+total-sign*q0[5])/2, lo, hi);
              const double q6 = sign*(total-q4);
              addCandidate({q1,q2,q3,q4,q5,q6}, Md);
            }
            continue;
          }

          // -s5*sin(q4)=zz, s5*cos(q4)=zx.
          for (double q4 : solveType3(-s5, 0.0, zz, 0.0, s5, zx))
          {
            // s5*sin(q6)=yy, s5*cos(q6)=xy.
            for (double q6 : solveType3(s5, 0.0, yy, 0.0, s5, xy))
              addCandidate({q1,q2,q3,q4,q5,q6}, Md);
          }
        }
      }
    }
  }

  return bestCandidate(q0);
}


vpMatrix ecn::RobotKr16::fJw(const vpColVector &q) const
{
  const auto frames = jointFrames(q);
  const auto wristPosition = frames.back().getTranslationVector();
  vpMatrix J(6, frames.size());
  for (unsigned int i = 0; i < frames.size(); ++i)
  {
    // The local z-axis is the modified DH joint axis.
    const vpTranslationVector axis(jointDirection[i] * frames[i][0][2],
                                   jointDirection[i] * frames[i][1][2],
                                   jointDirection[i] * frames[i][2][2]);
    const auto linear = vpTranslationVector::cross(
        axis, wristPosition - frames[i].getTranslationVector());
    for (unsigned int row = 0; row < 3; ++row)
    {
      J[row][i] = linear[row];
      J[row + 3][i] = axis[row];
    }
  }

  return J;
}
