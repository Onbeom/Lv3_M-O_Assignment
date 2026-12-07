#include "nav2_map_server/map_io.hpp"
#include <cstdio>
int main(int argc,char**argv){nav_msgs::msg::OccupancyGrid m;auto r=nav2_map_server::loadMapFromYaml(argv[1],m);int u=0,f=0,o=0;for(auto x:m.data){if(x==-1)u++;else if(x==0)f++;else if(x==100)o++;}printf("return=%d unknown=%d free=%d occupied=%d\n",int(r),u,f,o);return r==nav2_map_server::LOAD_MAP_SUCCESS?0:1;}
