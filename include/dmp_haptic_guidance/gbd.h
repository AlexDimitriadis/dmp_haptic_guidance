#ifndef GBD_H_
#define GBD_H_

#include "dmp/DMPTraj.h"
#include "dmp/DMPPoint.h"
#include "ros/ros.h"
#include "rosbag/bag.h"
#include "rosbag/view.h"
#include "geometry_msgs/PoseStamped.h"
#include <boost/foreach.hpp>
#include <string>
#include <vector>

#define foreach BOOST_FOREACH

namespace gbd {

std::vector<dmp::DMPTraj> getBagfileData(int argc, char **argv, std::vector<double> segment_time);

std::vector<double> demoSegmentation(int argc, char **argv, double segment_points[][3], int segment_num);

}
#endif /* GBD_H_ */
