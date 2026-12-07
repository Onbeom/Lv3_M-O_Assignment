#include "nav2_map_server/map_io.hpp"
#include <iostream>
int main(int argc,char**argv){
 nav_msgs::msg::OccupancyGrid m;
 auto r=nav2_map_server::loadMapFromYaml(argv[1],m);
 if(r!=nav2_map_server::LOAD_MAP_SUCCESS)return 1;
 std::cout<<"GRIDJSON {\"width\":"<<m.info.width<<",\"height\":"<<m.info.height<<",\"data\":[";
 bool first=true;for(auto x:m.data){if(!first)std::cout<<",";first=false;std::cout<<int(x);}
 std::cout<<"]}"<<std::endl;
}
