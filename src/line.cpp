#include <ros/ros.h>
#include <visualization_msgs/Marker.h>

int main( int argc, char** argv )
{
  ros::init(argc, argv, "suturing_task");
  ros::NodeHandle n;
  ros::Rate r(1);
  ros::Publisher marker_pub = n.advertise<visualization_msgs::Marker>("visualization_marker", 1);

  while (ros::ok())
  {
    //Plane
    visualization_msgs::Marker plane;
    plane.header.frame_id = "/base";
    plane.header.stamp = ros::Time::now();
    plane.ns = "suturing_task";
    plane.id = 20;

    plane.type = visualization_msgs::Marker::CUBE;
    plane.action = visualization_msgs::Marker::ADD;

    plane.scale.x = 0.2;
    plane.scale.y = 0.2;
    plane.scale.z = 0.0001;
    plane.pose.position.x = 0.03;
    plane.pose.position.y = 0.13;
    plane.pose.position.z = 0.06;

    plane.color.r = 0.3f;
    plane.color.g = 0.5f;
    plane.color.b = 0.7f;
    plane.color.a = 0.5;

    //Line
    visualization_msgs::Marker line_strip;
    line_strip.header.frame_id = "/base";
    line_strip.header.stamp = ros::Time::now();
    line_strip.ns = "suturing_task";
    line_strip.id = 21;

    line_strip.type = visualization_msgs::Marker::LINE_STRIP;
    line_strip.action = visualization_msgs::Marker::ADD;

    line_strip.scale.x = 0.005;
    line_strip.scale.y = 0.005;
    line_strip.scale.z = 0.005;

	geometry_msgs::Point p;
	p.x = 0.1;
    p.y = 0.13;
	p.z = 0.06;
    line_strip.points.push_back(p);
	p.x = -0.05;
    p.y = 0.13;
	p.z = 0.06;
	line_strip.points.push_back(p);

    line_strip.color.r = 0.0f;
    line_strip.color.g = 1.0f;
    line_strip.color.b = 0.0f;
    line_strip.color.a = 0.3;

    line_strip.lifetime = ros::Duration();

    //Entry and exit points

    visualization_msgs::Marker points;
    points.header.frame_id = "/base";
    points.header.stamp = ros::Time::now();
    points.ns = "suturing_task";
    points.id = 22;

    points.type = visualization_msgs::Marker::POINTS;
    points.action = visualization_msgs::Marker::ADD;
    // Set the scale of the marker -- 1x1x1 here means 1m on a side
    points.scale.x = 0.005;
    points.scale.y = 0.005;
    points.scale.z = 0.005;

    p.x = 0.07;
    for(int i=0; i<5 ;i++){

        p.y = 0.15;
        p.z = 0.06;
        points.points.push_back(p);
        p.y = 0.11;
        p.z = 0.06;
        points.points.push_back(p);
        p.x-=0.02;
    }

    points.color.r = 1.0f;
    points.color.g = 1.0f;
    points.color.b = 0.5f;
    points.color.a = 0.6;

    //Entry and exit position Points

    visualization_msgs::Marker points2;
    points2.header.frame_id = "/base";
    points2.header.stamp = ros::Time::now();
    points2.ns = "suturing_task";
    points2.id = 3;

    points2.type = visualization_msgs::Marker::POINTS;
    points2.action = visualization_msgs::Marker::ADD;
    // Set the scale of the marker -- 1x1x1 here means 1m on a side
    points2.scale.x = 0.005;
    points2.scale.y = 0.005;
    points2.scale.z = 0.005;

    p.x = 0.07;
    for(int i=0; i<5 ;i++){

        p.y = 0.17;
        p.z = 0.07;
        points2.points.push_back(p);
        p.y = 0.09;
        points2.points.push_back(p);
		
        p.x-=0.02;
    }

    points2.color.r = 1.0f;
    points2.color.g = 0.0f;
    points2.color.b = 0.0f;
    points2.color.a = 0.6;


    // Publish the marker
    while (marker_pub.getNumSubscribers() < 1)
    {
      if (!ros::ok())
      {
        return 0;
      }
      ROS_WARN_ONCE("Please create a subscriber to the marker");
      sleep(1);
    }
    marker_pub.publish(line_strip);
    marker_pub.publish(plane);
    marker_pub.publish(points);
    marker_pub.publish(points2);


    r.sleep();
  }
}
