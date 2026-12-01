#include "dmp/DMPTraj.h"
#include "dmp_haptic_guidance/dmp_client.h"
#include "dmp_haptic_guidance/gbd.h"
#include "dmp_haptic_guidance/vis_plan.h"
#include "ros/ros.h"
#include <stdio.h>
#include <math.h>
#include "geometry_msgs/PoseStamped.h"
#include "geometry_msgs/PointStamped.h"
#include "geometry_msgs/WrenchStamped.h"
#include <tf/transform_listener.h>

using namespace dmp;

class distanceCallback {
public:
	std::vector<std::vector<double> > goal;
	double min;
	double dist;
	int current_dmp;
	int goal_num;
	geometry_msgs::PointStamped cart;
	geometry_msgs::WrenchStamped wr;
	std::vector<DMPTraj> planned_traj;

	// Find distance to goal and advance active DMP segment
	void chatterCallback(const geometry_msgs::PoseStamped msg)
	{
		dist = sqrt(pow(msg.pose.position.x - goal[current_dmp][0], 2.0)
		          + pow(msg.pose.position.y - goal[current_dmp][1], 2.0)
		          + pow(msg.pose.position.z - goal[current_dmp][2], 2.0));

		if (dist < 0.05) {
			if (current_dmp == goal_num - 1) {
				std::cout << "Task completed" << std::endl;
				current_dmp = 0;
			} else {
				std::cout << "DMP number " << current_dmp << " has been completed, now active dmp is: " << current_dmp + 1 << std::endl;
				current_dmp++;
			}
		}
		findClosest(msg);
	}

	void findClosest(const geometry_msgs::PoseStamped msg)
	{
		if (planned_traj[current_dmp].points.empty()) {
			return;
		}

		double min_d = 10.0;
		size_t closest_point = 0;
		for (size_t i = 0; i < planned_traj[current_dmp].points.size(); i++) {
			double dist_d = sqrt(pow(msg.pose.position.x - planned_traj[current_dmp].points[i].positions[0], 2.0)
			                   + pow(msg.pose.position.y - planned_traj[current_dmp].points[i].positions[1], 2.0)
			                   + pow(msg.pose.position.z - planned_traj[current_dmp].points[i].positions[2], 2.0));

			if (dist_d < min_d) {
				min_d = dist_d;
				closest_point = i;
			}
		}
		cart.header.stamp = ros::Time::now();
		cart.header.frame_id = "/base";

		cart.point.x = planned_traj[current_dmp].points[closest_point].positions[0];
		cart.point.y = planned_traj[current_dmp].points[closest_point].positions[1];
		cart.point.z = planned_traj[current_dmp].points[closest_point].positions[2];

		double K = 50.0;
		double forceVector[3];
		forceVector[0] = K * (cart.point.x - msg.pose.position.x);
		forceVector[1] = K * (cart.point.y - msg.pose.position.y);
		forceVector[2] = K * (cart.point.z - msg.pose.position.z);

		wr.header.stamp = ros::Time::now();
		wr.header.frame_id = "/base";
		wr.wrench.force.x = forceVector[0];
		wr.wrench.force.y = forceVector[1];
		wr.wrench.force.z = forceVector[2];
	}
};

int main(int argc, char** argv)
{
	ros::init(argc, argv, "dmp_client");
	int dims = 3;

	double K = 100.0;
	double D = 2.0 * sqrt(K);

	int num_bases = 1;
	double x_dot_0[3] = {0.0, 0.0, 0.0};
	double t_0 = 0.0;
	double goal_thresh[3] = {0.005, 0.005, 0.005};
	double seg_length = -1;
	int integrate_iter = 100;
	double tau = 0.0;

	// Set points at which we want the demo to be segmented
	// --- Square demonstration segmentation points ---
	// double segment_points[][3] = {{0.0, 0.2, 0.06},{-0.1,0.14,0.06},{0.0,0.08,0.06},{0.1,0.14,0.06}};
	// --- Suturing task segmentation points ---
	double segment_points[][3] = {{0.07, 0.15, 0.06}, {0.07, 0.11, 0.06}, {0.07, 0.09, 0.07}, {0.05, 0.17, 0.07}};
	int segment_num = sizeof(segment_points) / sizeof(segment_points[0]);

	// Get times at which the demo meets the segmentation points
	std::vector<double> seg_time = gbd::demoSegmentation(argc, argv, segment_points, segment_num);
	std::cout << "Segments: " << seg_time.size() << std::endl;

	// Get the segmented DMPTraj objects from the bagfile
	std::vector<DMPTraj> demo_traj = gbd::getBagfileData(argc, argv, seg_time);

	// Check if demo segments are valid
	for (int i = 0; i < segment_num; i++) {
		if (demo_traj[i].times.empty()) {
			std::cout << "Segment " << i << " is empty" << std::endl;
			return 0;
		}
	}

	double total_dt = 0.05;

	// Learn a DMP (DMPData list + tau) for every demo_traj segment
	std::vector<std::pair<std::vector<DMPData>, double> > learn_data(segment_num);
	for (int i = 0; i < segment_num; i++) {
		learn_data[i] = dmp_client::call_learnFromDemo(argc, argv, dims, demo_traj[i], K, D, num_bases);
	}

	// Start position of the desired trajectory
	// --- Square start ---
	// double x_0[3] = {0.1, 0.14, 0.06};
	// --- Suturing start ---
	double x_0[3] = {0.07, 0.17, 0.07};

	// Set desired goal positions
	// --- Square trajectory goal points ---
	// double goal[][3] = {{0.0, 0.2, 0.06},{-0.1,0.14,0.06},{0.0,0.08,0.06},{0.1, 0.14, 0.06}};
	// --- Suturing task goal points ---
	double goal[][3] = {{0.07, 0.15, 0.06}, {0.07, 0.11, 0.06}, {0.07, 0.09, 0.07}, {0.05, 0.17, 0.07}};
	int goal_num = sizeof(goal) / sizeof(goal[0]);

	// Plan trajectory for each segment
	std::vector<DMPTraj> planned_traj(goal_num);
	for (int i = 0; i < goal_num; i++) {
		if (i != 0) {
			x_0[0] = goal[i - 1][0];
			x_0[1] = goal[i - 1][1];
			x_0[2] = goal[i - 1][2];
		}
		tau = learn_data[i].second;
		dmp_client::call_setActiveDMP(learn_data[i].first);
		planned_traj[i] = dmp_client::call_GetDMPPlan(x_0, x_dot_0, t_0, goal[i], goal_thresh, seg_length, tau, total_dt, integrate_iter);
	}

	distanceCallback dist_call;

	dist_call.goal.resize(goal_num);
	for (int i = 0; i < goal_num; i++) {
		dist_call.goal[i].resize(3);
		dist_call.goal[i][0] = goal[i][0];
		dist_call.goal[i][1] = goal[i][1];
		dist_call.goal[i][2] = goal[i][2];
	}

	dist_call.planned_traj.resize(goal_num);
	for (int i = 0; i < goal_num; i++) {
		dist_call.planned_traj[i] = planned_traj[i];
	}

	// Initialize messages
	dist_call.cart.header.frame_id = "/base";
	dist_call.cart.header.stamp = ros::Time::now();
	dist_call.cart.point.x = 0.0;
	dist_call.cart.point.y = 0.0;
	dist_call.cart.point.z = 0.0;

	dist_call.wr.header.frame_id = "/base";
	dist_call.wr.header.stamp = ros::Time::now();
	dist_call.wr.wrench.force.x = 0.0;
	dist_call.wr.wrench.force.y = 0.0;
	dist_call.wr.wrench.force.z = 0.0;

	dist_call.min = 10.0;
	dist_call.current_dmp = 0;
	dist_call.goal_num = goal_num;

	ros::NodeHandle n;
	ros::Subscriber sub = n.subscribe("/phantom/pose", 1000, &distanceCallback::chatterCallback, &dist_call);
	ros::Publisher pub = n.advertise<geometry_msgs::PointStamped>("/dmp/cart", 1000);
	ros::Publisher pub3 = n.advertise<geometry_msgs::WrenchStamped>("/dmp/wrench", 1000);
	ros::Publisher pub2 = n.advertise<dmp::DMPTraj>("/dmp/planned_traj", 1000);

	ros::Rate rate(30);

	for (int i = 0; i < goal_num; i++) {
		while (pub2.getNumSubscribers() < 1 && ros::ok()) {
			sleep(1);
		}
		pub2.publish(planned_traj[i]);
		ros::spinOnce();
		rate.sleep();
	}

	std::cout << "DMP ready" << std::endl;

	while (ros::ok()) {
		pub.publish(dist_call.cart);
		pub3.publish(dist_call.wr);
		ros::spinOnce();
		rate.sleep();
	}

	return 0;
}
