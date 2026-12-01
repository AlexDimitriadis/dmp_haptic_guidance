#ifndef VIS_PLAN_H_
#define VIS_PLAN_H_

#include <ros/ros.h>
#include <visualization_msgs/Marker.h>
#include <stdio.h>
#include <string>
#include "dmp/DMPTraj.h"

namespace vis_plan {

int visualize_plan(dmp::DMPTraj traj, int id, int argc, char** argv);

}
#endif /* VIS_PLAN_H_ */
