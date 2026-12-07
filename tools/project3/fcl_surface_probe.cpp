// Standalone local geometry probe. No ROS, devices or actuator APIs.
#include <fcl/fcl.h>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <memory>
#include <vector>
#include <stdexcept>
#include <string>
struct Shape { std::string name; int index; std::shared_ptr<fcl::CollisionGeometryd> geometry; fcl::Transform3d pose; };
int main(int argc,char**argv) { try {
  if(argc!=2)throw std::runtime_error("one local geometry input required");
  std::ifstream input(argv[1]); if(!input)throw std::runtime_error("input missing");
  int count=0;input>>count;if(count<2||count>64)throw std::runtime_error("shape count invalid");
  std::vector<Shape> shapes;
  for(int k=0;k<count;k++) {
    Shape s;char kind=0;input>>s.name>>s.index>>kind;if(!input)throw std::runtime_error("truncated shape header");s.pose.setIdentity();
    if(kind=='M') {
      int n=0;input>>n;if(n<=0||n>100000)throw std::runtime_error("triangle count invalid");
      std::vector<fcl::Vector3d> vertices;std::vector<fcl::Triangle> triangles;
      for(int j=0;j<n;j++) {for(int v=0;v<3;v++) {double x=0,y=0,z=0;input>>x>>y>>z;if(!input||!std::isfinite(x+y+z))throw std::runtime_error("nonfinite vertex");vertices.emplace_back(x,y,z);}triangles.emplace_back(3*j,3*j+1,3*j+2);}
      auto mesh=std::make_shared<fcl::BVHModel<fcl::OBBRSSd>>();
      if(mesh->beginModel()!=0||mesh->addSubModel(vertices,triangles)!=0||mesh->endModel()!=0)throw std::runtime_error("BVH construction failed");s.geometry=mesh;
    } else {
      if(kind=='B') {double x=0,y=0,z=0;input>>x>>y>>z;if(!input||!std::isfinite(x+y+z)||!(x>0&&y>0&&z>0))throw std::runtime_error("box dimensions invalid");s.geometry=std::make_shared<fcl::Boxd>(x,y,z);}
      else if(kind=='C') {double radius=0,length=0;input>>radius>>length;if(!input||!std::isfinite(radius+length)||!(radius>0&&length>0))throw std::runtime_error("cylinder dimensions invalid");s.geometry=std::make_shared<fcl::Cylinderd>(radius,length);}
      else throw std::runtime_error("unknown shape kind");
      for(int row=0;row<3;row++)for(int col=0;col<4;col++){double v=0;input>>v;if(!input||!std::isfinite(v))throw std::runtime_error("invalid transform");s.pose.matrix()(row,col)=v;}
    }
    if(!input)throw std::runtime_error("truncated input");shapes.push_back(s);
  }
  std::cout<<std::setprecision(12);
  // JSON identifiers originate only from the fixed URDF; disallow unsafe strings.
  for(const auto&s:shapes)if(s.name.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_")!=std::string::npos)throw std::runtime_error("invalid name");
  std::cout<<"{\"execution_allowed\":false,\"surface_probe_only\":true,\"pairs\":[";bool first=true;
  for(size_t i=0;i<shapes.size();i++)for(size_t j=i+1;j<shapes.size();j++) {
    auto&a=shapes[i];auto&b=shapes[j];if(a.name==b.name)continue;
    fcl::CollisionObjectd oa(a.geometry,a.pose),ob(b.geometry,b.pose);
    fcl::CollisionRequestd request;request.enable_contact=true;request.num_max_contacts=4096;
    fcl::CollisionResultd result;fcl::collide(&oa,&ob,request,result);
    if(!first)std::cout<<",";first=false;
    std::cout<<"{\"a\":[\""<<a.name<<"\","<<a.index<<"],\"b\":[\""<<b.name<<"\","<<b.index<<"],\"contact_reported\":"<<(result.isCollision()?"true":"false")<<",\"contacts\":[";
    std::vector<fcl::Contactd> contacts;result.getContacts(contacts);
    for(size_t c=0;c<contacts.size();c++){if(c)std::cout<<",";auto&v=contacts[c];if(!v.pos.allFinite()||!std::isfinite(v.penetration_depth))throw std::runtime_error("invalid contact result");std::cout<<"{\"position\":["<<v.pos.x()<<","<<v.pos.y()<<","<<v.pos.z()<<"],\"reported_penetration\":"<<v.penetration_depth<<",\"primitive_a\":"<<v.b1<<",\"primitive_b\":"<<v.b2<<"}";}
    std::cout<<"],\"contact_limit\":4096}";
  }
  std::cout<<"]}\n";return 0;
} catch(const std::exception&e) {std::cerr<<e.what()<<"\n";return 2;} }
