#include "darko_risk_mapper/risk_local_map.h" 

using namespace DarkoRiskLocalMap;

int main(int argc, char** argv)
{
    ros::init(argc, argv, "risk_local_map", ros::init_options::NoRosout);

   
    ros::NodeHandle nh("");
    ros::NodeHandle nh_local("~");

    try {
    // ROS_INFO(" Initializing node");
    RiskLocalMap RML(nh, nh_local);
    ros::spin();
    }
    catch (const char* s) {
    ROS_FATAL_STREAM(" "  << s);
    }
    catch (...) {
    ROS_FATAL_STREAM(": Unexpected error");
    }

    return 0;    
    
}
