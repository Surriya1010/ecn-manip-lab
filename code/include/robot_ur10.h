#ifndef ROBOT_UR10_H
#define ROBOT_UR10_H

#include <ecn_manip/robot_base.h>
#include <ecn_manip/ur_kin.h>

namespace ecn
{

class RobotUR10 : public ecn::Robot
{
public:
    RobotUR10(std::shared_ptr<Node> &_node, const urdf::Model &model) : ecn::Robot(_node, model)
    {
        vpPoseVector p;

     /*   p[0] = 0.3004522869;
        p[1] = -0.5945692882;
        p[2] = .848935232;
        p[3] = -1.219712878;
        p[4] = .82020013;
        p[5] = -1.195306449;*/
        p[0] = 1.035090748;
        p[1] = -0.3528816786;
        p[2] = 0.6013436785;
        p[3] = -0.9453002187;
        p[4] = 2.633358931;
        p[5] = 0.2983002012;
        M1_.buildFrom(p);

        /*p[0] = 0.3004522869;
        p[1] = -0.5945692882;
        p[2] = .848935232;
        p[3] = -0.02018874914;
        p[4] = -0.4552241391;
        p[5] = 0.1691234224;*/
        p[0] = 1.035090748;
        p[1] = -0.3528816786;
        p[2] = 0.6013436785;
        p[3] = 1.723449781;
        p[4] = -2.273080608;
        p[5] = 0.8914900738;
        M2_.buildFrom(p);
        init_wMe();
    }
    void init_wMe();
    vpHomogeneousMatrix fMw(const vpColVector &q) const;
    vpColVector inverseGeometry(const vpHomogeneousMatrix &Md, const vpColVector &q0) const;

    vpMatrix fJw(const vpColVector &q) const;
};

}

#endif // ROBOT_UR10_H
