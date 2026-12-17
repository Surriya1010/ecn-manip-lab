#include <ecn_manip/robot_init.h>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

using namespace std;
using namespace ecn;

namespace
{
vpColVector jointVelocity(const vpMatrix &J, const vpColVector &twist)
{
    // Damped least squares bounds the inverse gain near straight elbows
    // and aligned wrist axes, where an ordinary inverse amplifies noise.
    constexpr double damping = 0.05;
    vpMatrix normal = J * J.t();
    for(unsigned int i = 0; i < normal.getRows(); ++i)
        normal[i][i] += damping * damping;
    return J.t() * (normal.inverseByLU() * twist);
}
}

int main(int argc, char ** argv)
{
    // Keep repeated terminal launches from commanding the same simulation.
    const char *domain = std::getenv("ROS_DOMAIN_ID");
    const std::string lockPath = "/tmp/ecn_manip-control-" +
        std::to_string(getuid()) + "-" + (domain ? domain : "0") + ".lock";
    const int lock = open(lockPath.c_str(), O_CREAT | O_RDWR | O_NOFOLLOW, 0600);
    if(lock < 0 || flock(lock, LOCK_EX | LOCK_NB) != 0)
    {
        std::cerr << "A robot controller is already running, or its lock is unavailable."
                  << std::endl;
        return 1;
    }

    // initialize robot class and get DOF's
    const auto robot{initRobot(argc, argv, 100)};
    const unsigned n{robot->getDofs()};

    // robot properties - max velocity and acceleration
    const auto vMax{robot->vMax()};
    const auto aMax{robot->aMax()};

    // main variables
    vpColVector q(n);               // joint position
    vpPoseVector p;                 // operational pose
    vpColVector qCommand(n);        // joint position setpoint
    vpColVector vCommand(n);        // joint velocity setpoint

    vpMatrix J;
    vpHomogeneousMatrix M;          // current pose
    vpHomogeneousMatrix M0, Md, Mi; // previous, final and current desired poses
    vpPoseVector pd;                // desired pose
    vpColVector v;                  // desired operational velocity

    // TODO declare other variables if needed
    vpColVector q0(n), qf(n);        // joint position setpoint for initial and final poses
    double t0 = 0.0, tf = 0.0;
    bool polynomialReady = false;
    bool lineReady = false;
    vpHomogeneousMatrix lineStart;  // measured pose where the current line starts

    // main control loop
    while(robot->ok())
    {

        // current time [s]
        const auto t{robot->time()};

        // update desired pose if has changed
        if(robot->newRef())
        {
            Md = robot->Md();
            M0 = robot->M0();
            pd.buildFrom(Md);
            // starting time of this motion [s]
            t0 = t;
        }

        // get current joint positions
        q = robot->jointPosition();

        // Direct Geometry for end-effector
        M = robot->fMe(q);  // matrix form
        p.buildFrom(M);     // translation + angle-axis form

        // Reinitialize the trajectory when entering Exercise 4 again.
        if(robot->mode() != ControlMode::POLYNOM_P2P)
            polynomialReady = false;
        if(robot->mode() != ControlMode::STRAIGHT_LINE_P2P)
            lineReady = false;

        if(robot->mode() == ControlMode::POSITION_MANUAL)
        {
            // just check the Direct Geometric Model
            // TODO: fill the fMw function
            robot->checkPose(M);
        }


        else if(robot->mode() == ControlMode::VELOCITY_MANUAL)
        {
            // follow a given operational velocity
            v = robot->guiVelocityScrew();

            // Express the tool's linear and angular velocities in the base frame.
            const vpMatrix R(M.getRotationMatrix());
            vpMatrix toolToBase(6, 6);
            putAt(toolToBase, R, 0, 0);
            putAt(toolToBase, R, 3, 3);
            vCommand = jointVelocity(robot->fJe(q), toolToBase * v);
            robot->setJointVelocity(vCommand);
        }


        else if(robot->mode() == ControlMode::DIRECT_P2P)
        {
            // Exercise 3: solve the desired tool pose using the robot's
            // inverseGeometry implementation (robot_kr16.cpp for the KR16).
            // q selects the valid solution nearest the current joint angles.
            qf = robot->inverseGeometry(Md, q);
            robot->setJointPosition(qf);
        }




        else if(robot->mode() == ControlMode::POLYNOM_P2P)
        {
            // Exercise 4: synchronized, rest-to-rest cubic joint trajectory.
            if(robot->newRef() || !polynomialReady)
            {
                // Start at the measured configuration so selecting this mode
                // does not jump to a nominal starting pose M0.
                q0 = q;
                qf = robot->inverseGeometry(Md, q0);
                t0 = t;
                tf = 0.0;

                for(unsigned int i = 0; i < n; ++i)
                {
                    const double displacement = std::abs(qf[i] - q0[i]);
                    // For p(s)=3s^2-2s^3, max |p'|=1.5 and max |p''|=6.
                    const double velocityTime = 1.5 * displacement / vMax[i];
                    const double accelerationTime =
                        std::sqrt(6.0 * displacement / aMax[i]);
                    tf = std::max(tf, std::max(velocityTime, accelerationTime));
                }
                polynomialReady = true;
                cout << "Exercise 4 trajectory duration: " << tf << " s" << endl;
            }

            if(tf <= 1e-12)
                qCommand = qf;
            else
            {
                const double s = std::clamp((t - t0) / tf, 0.0, 1.0);
                const double progress = 3.0*s*s - 2.0*s*s*s;
                qCommand = q0 + progress * (qf - q0);
            }

            robot->setJointPosition(qCommand);
        }


        else if(robot->mode() == ControlMode::STRAIGHT_LINE_P2P)
        {
            // Exercise 5: size the line duration from the joint limits.
            // A fixed 1 s is too fast for long moves (1.84 m on the KR16):
            // the joints saturate one by one and the tool leaves the line.
            if(robot->newRef() || !lineReady)
            {
                // Start from the measured pose, as Exercise 4 starts from
                // the measured joints: M0 is only the nominal previous target.
                lineStart = M;
                constexpr int samples = 20;
                vpColVector qPrev = q, peakRate(n, 0.0);
                for(int k = 1; k <= samples; ++k)
                {
                    const vpColVector qk = robot->inverseGeometry(
                        robot->intermediaryPose(lineStart, Md, double(k)/samples), qPrev);
                    for(unsigned int i = 0; i < n; ++i)
                        peakRate[i] = std::max(peakRate[i],
                                               std::abs(qk[i] - qPrev[i]) * samples);
                    qPrev = qk;
                }
                // Same cubic progress law and bounds as Exercise 4.
                tf = 0.0;
                for(unsigned int i = 0; i < n; ++i)
                    tf = std::max({tf, 1.5 * peakRate[i] / vMax[i],
                                   std::sqrt(6.0 * peakRate[i] / aMax[i])});
                t0 = t;
                lineReady = true;
                cout << "Exercise 5 line duration: " << tf << " s" << endl;
            }

            const double s = tf > 1e-12 ? std::clamp((t - t0) / tf, 0.0, 1.0) : 1.0;
            const double alpha = 3.0*s*s - 2.0*s*s*s;
            Mi = robot->intermediaryPose(lineStart, Md, alpha);
            // Keep the inverse-geometry solution near the measured joints
            // to follow the same branch along the Cartesian trajectory.
            qCommand = robot->inverseGeometry(Mi, q);

            robot->setJointPosition(qCommand);
        }


        else if(robot->mode() == ControlMode::VELOCITY_P2P)
        {
            // go to Md using operational velocity

            // Pose error expressed in the desired end-effector frame.
            p.buildFrom(Md.inverse() * M);
            vpColVector translationError(3), rotationError(3);
            for(unsigned int i = 0; i < 3; ++i)
            {
                translationError[i] = p[i];
                rotationError[i] = p[i + 3];
            }

            // Express both velocities in the base frame used by fJe.
            v.resize(6);
            const double gain = robot->lambda();
            putAt(v, -gain * (Md.getRotationMatrix() * translationError), 0);
            putAt(v, -gain * (M.getRotationMatrix() * rotationError), 3);
            vCommand = jointVelocity(robot->fJe(q), v);

            robot->setJointVelocity(vCommand);
        }


    }
}
