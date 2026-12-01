#include "dmp_haptic_guidance/dmp_client.h"

using namespace dmp;

std::pair<std::vector<DMPData>, double> dmp_client::call_learnFromDemo(
    int argc, char** argv, int dims, DMPTraj demo_traj,
    double K_gain, double D_gain, int num_bases)
{
	ros::NodeHandle n;
	dmp::LearnDMPFromDemo srv;
	ros::ServiceClient client = n.serviceClient<dmp::LearnDMPFromDemo>("learn_dmp_from_demo");

	srv.request.demo = demo_traj;
	srv.request.k_gains.assign(dims, K_gain);
	srv.request.d_gains.assign(dims, D_gain);
	srv.request.num_bases = num_bases;

	if (client.call(srv))
	{
		ROS_INFO("DMP Learned");
		std::cout << "tau: " << srv.response.tau << std::endl;
		std::pair<std::vector<DMPData>, double> learn_data(srv.response.dmp_list, srv.response.tau);
		return learn_data;
	}
	else
	{
		ROS_ERROR("Failed to call service learn_dmp_from_demo");
		return std::pair<std::vector<DMPData>, double>();
	}
}

void dmp_client::call_setActiveDMP(std::vector<DMPData> dmp_list)
{
	ros::NodeHandle n;
	dmp::SetActiveDMP srv;
	ros::ServiceClient client = n.serviceClient<dmp::SetActiveDMP>("set_active_dmp");
	srv.request.dmp_list = dmp_list;
	if (client.call(srv))
	{
		ROS_INFO("Active DMP set");
		std::cout << "SET: " << srv.response;
	}
	else
	{
		ROS_ERROR("Failed to call service set_active_dmp");
	}
}

DMPTraj dmp_client::call_GetDMPPlan(
    double x_0[3], double x_dot_0[3], double t_0,
    double goal[3], double goal_thresh[3],
    double seg_length, double tau, double dt, int integrate_iter)
{
	ros::NodeHandle n;
	dmp::GetDMPPlan srv;
	ros::ServiceClient client = n.serviceClient<dmp::GetDMPPlan>("get_dmp_plan");

	DMPTraj planned_traj;

	srv.request.t_0 = t_0;
	srv.request.seg_length = seg_length;
	srv.request.tau = tau;
	srv.request.dt = dt;
	srv.request.integrate_iter = integrate_iter;

	srv.request.x_0.resize(3);
	srv.request.x_dot_0.resize(3);
	srv.request.goal.resize(3);
	srv.request.goal_thresh.resize(3);
	for (int i = 0; i < 3; i++) {
		srv.request.x_0[i] = x_0[i];
		srv.request.x_dot_0[i] = x_dot_0[i];
		srv.request.goal[i] = goal[i];
		srv.request.goal_thresh[i] = goal_thresh[i];
	}
	if (client.call(srv))
	{
		ROS_INFO("DMP Plan received");
		size_t plan_size = srv.response.plan.points.size();
		for (size_t i = 0; i < plan_size; i++) {
			planned_traj.points.push_back(srv.response.plan.points[i]);
			planned_traj.times.push_back(srv.response.plan.times[i]);
		}
	}
	else
	{
		ROS_ERROR("Failed to call service get_dmp_plan");
	}
	return planned_traj;
}
