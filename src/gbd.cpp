#include "dmp_haptic_guidance/gbd.h"
#include <math.h>
#include <iostream>

// Get data from /phantom/pose messages in a bagfile

namespace gbd {

// Create segmented DMPTraj trajectories from a bagfile
std::vector<dmp::DMPTraj> getBagfileData(int argc, char *argv[], std::vector<double> segment_time)
{
	std::string file_path;
	rosbag::Bag bag;

	if (argc > 1) {
		file_path = argv[1];
	} else {
		file_path = "demos/curve1.bag";
	}

	bag.open(file_path, rosbag::bagmode::Read);

	size_t num_segments = segment_time.size();
	std::vector<dmp::DMPTraj> demo_traj(num_segments);
	double temp_time = 0.0;

	// Query phantom pose messages from bagfile
	rosbag::View view(bag, rosbag::TopicQuery("/phantom/pose"));
	int start_sec = 0, temp_sec = 0;
	int dims = 3;
	double start_nsec = 0.0;
	int i = 0, j = 1;
	int rate = 5;

	foreach(rosbag::MessageInstance const m, view)
	{
		if (j == rate) {
			geometry_msgs::PoseStamped::ConstPtr p = m.instantiate<geometry_msgs::PoseStamped>();
			if (p != NULL) {
				if (i == 0) {
					start_sec = p->header.stamp.sec;
					start_nsec = p->header.stamp.nsec / 1000000000.0;
					temp_time = 0.0;
				} else {
					temp_sec = p->header.stamp.sec - start_sec;
					temp_time = temp_sec + p->header.stamp.nsec / 1000000000.0 - start_nsec;
				}
				i++;
				dmp::DMPPoint point;
				point.positions.resize(dims);
				point.positions[0] = p->pose.position.x;
				point.positions[1] = p->pose.position.y;
				point.positions[2] = p->pose.position.z;

				size_t seg_idx = num_segments - 1;
				for (size_t k = 0; k < num_segments; k++) {
					if (temp_time < segment_time[k]) {
						seg_idx = k;
						break;
					}
				}
				double seg_start = (seg_idx == 0) ? 0.0 : segment_time[seg_idx - 1];
				demo_traj[seg_idx].points.push_back(point);
				demo_traj[seg_idx].times.push_back(temp_time - seg_start);
			}
			j = 1;
		} else {
			j++;
		}
	}

	bag.close();
	std::cout << "GBD successful" << std::endl;
	return demo_traj;
}

// Find timestamps where the demo passes closest to each segmentation point
std::vector<double> demoSegmentation(int argc, char **argv, double segment_points[][3], int segment_num)
{
	std::string file_path;
	rosbag::Bag bag;

	std::cout << "Goal size: " << segment_num << std::endl;
	std::vector<double> seg_time(segment_num, 0.0);
	std::vector<double> dist(segment_num, 0.0);
	std::vector<double> min_dist(segment_num, 10.0);

	double temp_time = 0.0;
	int start_sec = 0, temp_sec = 0;
	double start_nsec = 0.0;
	int i = 0;

	if (argc > 1) {
		file_path = argv[1];
	} else {
		file_path = "demos/curve1.bag";
	}

	bag.open(file_path, rosbag::bagmode::Read);

	// Query phantom pose messages from bagfile
	rosbag::View view(bag, rosbag::TopicQuery("/phantom/pose"));

	foreach(rosbag::MessageInstance const m, view)
	{
		geometry_msgs::PoseStamped::ConstPtr p = m.instantiate<geometry_msgs::PoseStamped>();
		if (p != NULL) {
			if (i == 0) {
				start_sec = p->header.stamp.sec;
				start_nsec = p->header.stamp.nsec / 1000000000.0;
				temp_time = 0.0;
			}
			i++;
			for (int j = 0; j < segment_num; j++) {
				dist[j] = sqrt(pow(p->pose.position.x - segment_points[j][0], 2.0)
				             + pow(p->pose.position.y - segment_points[j][1], 2.0)
				             + pow(p->pose.position.z - segment_points[j][2], 2.0));
				if (dist[j] <= min_dist[j]) {
					min_dist[j] = dist[j];
					temp_sec = p->header.stamp.sec - start_sec;
					temp_time = temp_sec + p->header.stamp.nsec / 1000000000.0 - start_nsec;
					seg_time[j] = temp_time;
				}
			}
		}
	}

	bag.close();
	for (int j = 0; j < segment_num; j++) {
		std::cout << "Closest to goal " << j << " at: " << seg_time[j] << "s, distance: " << min_dist[j] << std::endl;
	}
	return seg_time;
}

}
