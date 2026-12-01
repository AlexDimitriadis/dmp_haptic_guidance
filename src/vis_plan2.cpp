#include <ros/ros.h>
#include <visualization_msgs/Marker.h>
#include <stdio.h>
#include <string>
#include <vector>
#include "dmp/DMPTraj.h"

using namespace dmp;

class createPoints {
public:
	std::vector<visualization_msgs::Marker> points;

	void chatterCallback(const dmp::DMPTraj msg)
	{
		int id = static_cast<int>(points.size()) + 1;
		std::cout << "Traj msg received" << std::endl;
		size_t size = msg.points.size();
		std::cout << size << std::endl;

		visualization_msgs::Marker marker;
		marker.ns = "trajectory";
		marker.id = id;
		marker.type = visualization_msgs::Marker::POINTS;
		marker.action = visualization_msgs::Marker::ADD;

		marker.header.frame_id = "/base";
		marker.header.stamp = ros::Time::now();
		marker.scale.x = 0.001;
		marker.scale.y = 0.001;
		marker.scale.z = 0.001;

		for (size_t i = 0; i < size; i++) {
			geometry_msgs::Point p;
			p.x = msg.points[i].positions[0];
			p.y = msg.points[i].positions[1];
			p.z = msg.points[i].positions[2];
			marker.points.push_back(p);
		}

		if (id % 2 == 0) {
			marker.color.r = 0.0f;
			marker.color.g = 1.0f;
			marker.color.b = 0.0f;
			marker.color.a = 0.6;
		} else {
			marker.color.r = 0.0f;
			marker.color.g = 0.0f;
			marker.color.b = 1.0f;
			marker.color.a = 0.6;
		}
		marker.lifetime = ros::Duration();
		points.push_back(marker);
	}
};

int main(int argc, char** argv)
{
	ros::init(argc, argv, "visualize_planned_traj2");
	ros::NodeHandle n;
	ros::Rate r(30);

	createPoints crp;

	ros::Subscriber sub = n.subscribe("/dmp/planned_traj", 1000, &createPoints::chatterCallback, &crp);
	ros::Publisher marker_pub = n.advertise<visualization_msgs::Marker>("visualization_trajectory", 1);

	while (ros::ok())
	{
		while (marker_pub.getNumSubscribers() < 1)
		{
			if (!ros::ok())
			{
				return 0;
			}
			ROS_WARN_ONCE("Please create a subscriber to the marker");
			sleep(1);
		}
		for (size_t i = 0; i < crp.points.size(); i++) {
			marker_pub.publish(crp.points[i]);
		}

		r.sleep();
		ros::spinOnce();
	}
	return 0;
}
