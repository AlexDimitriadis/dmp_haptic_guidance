#include "dmp_haptic_guidance/vis_plan.h"

namespace vis_plan {

int visualize_plan(dmp::DMPTraj traj, int id, int argc, char** argv)
{
	ros::NodeHandle n;
	ros::Rate r(30);
	ros::Publisher marker_pub = n.advertise<visualization_msgs::Marker>("visualization_trajectory", 1);

	while (ros::ok())
	{
		visualization_msgs::Marker points;
		points.header.frame_id = "/base";
		points.header.stamp = ros::Time::now();

		points.ns = "trajectory";
		points.id = id;
		points.type = visualization_msgs::Marker::POINTS;
		points.action = visualization_msgs::Marker::ADD;

		points.scale.x = 0.002;
		points.scale.y = 0.002;

		for (size_t i = 0; i < traj.points.size(); i++) {
			geometry_msgs::Point p;
			p.x = traj.points[i].positions[0];
			p.y = traj.points[i].positions[1];
			p.z = traj.points[i].positions[2];
			points.points.push_back(p);
		}

		if (id % 2 == 0) {
			points.color.r = 0.0f;
			points.color.g = 1.0f;
			points.color.b = 0.0f;
			points.color.a = 0.6;
		} else {
			points.color.r = 0.0f;
			points.color.g = 0.0f;
			points.color.b = 1.0f;
			points.color.a = 0.6;
		}

		points.lifetime = ros::Duration();

		while (marker_pub.getNumSubscribers() < 1)
		{
			if (!ros::ok())
			{
				return 0;
			}
			ROS_WARN_ONCE("Please create a subscriber to the marker");
			sleep(1);
		}
		marker_pub.publish(points);
		ros::Duration(0.5).sleep();
		return 0;
	}
	return 0;
}

}
