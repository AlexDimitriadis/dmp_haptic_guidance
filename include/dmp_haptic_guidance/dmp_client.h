#ifndef DMP_CLIENT_H_
#define DMP_CLIENT_H_

#include "ros/ros.h"
#include "dmp/DMPData.h"
#include "dmp/DMPTraj.h"
#include "dmp/LearnDMPFromDemo.h"
#include "dmp/SetActiveDMP.h"
#include "dmp/GetDMPPlan.h"
#include <utility>
#include <vector>

namespace dmp_client {

std::pair<std::vector<dmp::DMPData>, double> call_learnFromDemo(
    int argc, char** argv, int dims, dmp::DMPTraj demo_traj,
    double K_gain, double D_gain, int num_bases);

void call_setActiveDMP(std::vector<dmp::DMPData> dmp_list);

dmp::DMPTraj call_GetDMPPlan(
    double x_0[3], double x_dot_0[3], double t_0,
    double goal[3], double goal_thresh[3],
    double seg_length, double tau, double dt, int integrate_iter);

}
#endif /* DMP_CLIENT_H_ */
