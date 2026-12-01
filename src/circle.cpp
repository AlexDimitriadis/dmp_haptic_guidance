#include <ros/ros.h>
#include <visualization_msgs/Marker.h>

int main( int argc, char** argv )
{
  ros::init(argc, argv, "basic_shapes");
  ros::NodeHandle n;
  ros::Rate r(1);
  ros::Publisher marker_pub = n.advertise<visualization_msgs::Marker>("visualization_marker", 1);

  
  uint32_t shape = visualization_msgs::Marker::LINE_STRIP;

  while (ros::ok())
  {
    visualization_msgs::Marker line_strip;
    // Set the frame ID and timestamp.  See the TF tutorials for information on these.
    line_strip.header.frame_id = "/base";
    line_strip.header.stamp = ros::Time::now();

    // Set the namespace and id for this marker.  This serves to create a unique ID
    // Any marker sent with the same namespace and id will overwrite the old one
    line_strip.ns = "basic_shapes";
    line_strip.id = 0;

    line_strip.type = visualization_msgs::Marker::LINE_STRIP;

    // Set the marker action.  Options are ADD, DELETE, and new in ROS Indigo: 3 (DELETEALL)
    line_strip.action = visualization_msgs::Marker::ADD;

    // Set the scale of the marker -- 1x1x1 here means 1m on a side
    line_strip.scale.x = 0.01;
    line_strip.scale.y = 0.01;
    line_strip.scale.z = 0.01;

   
	//Set line strip points
	geometry_msgs::Point p;
	p.x = 0.1;
	p.y = 0.16;
	p.z = 0.06;
	line_strip.points.push_back(p);
	p.x = 0.05;
	p.y = 0.2;
	p.z = 0.06;
	line_strip.points.push_back(p);
	p.x = 0.0;
	p.y = 0.22;
	p.z = 0.06;
	line_strip.points.push_back(p);
	p.x = -0.05;
	p.y = 0.2;
	p.z = 0.06;
	line_strip.points.push_back(p);
	p.x = -0.1;
	p.y = 0.16;
	p.z = 0.06;
	line_strip.points.push_back(p);
	p.x = -0.05;
	p.y = 0.12;
	p.z = 0.06;
	line_strip.points.push_back(p);
	p.x = 0.0;
	p.y = 0.1;
	p.z = 0.06;
	line_strip.points.push_back(p);
	p.x = 0.05;
	p.y = 0.12;
	p.z = 0.06;
	line_strip.points.push_back(p);
	p.x = 0.1;
	p.y = 0.15;
	p.z = 0.06;
	line_strip.points.push_back(p);

    // Set the color -- be sure to set alpha to something non-zero!
    line_strip.color.r = 0.0f;
    line_strip.color.g = 1.0f;
    line_strip.color.b = 0.0f;
    line_strip.color.a = 0.5;

    line_strip.lifetime = ros::Duration();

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
    r.sleep();
  }
}
