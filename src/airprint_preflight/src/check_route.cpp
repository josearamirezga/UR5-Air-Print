#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <urdf_parser/urdf_parser.h>
#include <srdfdom/model.h>
#include <nlohmann/json.hpp>
#include <Eigen/SVD>
#include <fstream>
#include <iostream>
#include <limits>

using json = nlohmann::json;
using Vec = Eigen::VectorXd;
using Point = Eigen::Vector3d;
using Pose = Eigen::Isometry3d;
using namespace moveit::core;

Point point(const json &a) { return Point(a.at(0),a.at(1),a.at(2)); }
Vec joints(const json &a) {
  auto v=a.get<std::vector<double>>(); if(v.size()!=6) throw std::runtime_error("Expected six joints");
  return Eigen::Map<Vec>(v.data(),6);
}
std::vector<double> values(const Vec &v) {return {v.data(),v.data()+v.size()};}
std::string contents(const char *path) {std::ifstream f(path); return {std::istreambuf_iterator<char>(f),{}};}

class Validator {
 public:
  RobotModelPtr model;
  planning_scene::PlanningScene scene;
  RobotState state;
  const JointModelGroup *group;
  const LinkModel *flange;
  Pose base,table;
  Point envelope;
  Vec q;
  double min_clear=10., min_ratio=1., min_joint=10.;
  std::string location="ready pose";
  int samples=0;
  Point low=Point::Constant(10.), high=Point::Constant(-10.);
  Validator(RobotModelPtr m,const json &setup,const Vec &start):
      model(m),scene(m),state(m),group(m->getJointModelGroup("ur_manipulator")),
      flange(m->getLinkModel("tool0")),envelope(point(setup.at("gripper_m"))),q(start) {
    if(!group||!flange) throw std::runtime_error("Invalid UR model");
    state.setToDefaultValues();set(q);base=state.getGlobalLinkTransform("base");
    auto a=point(setup["table_points_m"][0]), b=point(setup["table_points_m"][1]), c=point(setup["table_points_m"][2]);
    Point u=(b-a).normalized(), n=u.cross(c-a).normalized(), v=n.cross(u);
    if(!n.allFinite()||n.z()<0.96)throw std::runtime_error("Table points must form an upward-facing, nearly horizontal plane");
    table=Pose::Identity();table.translation()=a;table.linear().col(0)=u;table.linear().col(1)=v;table.linear().col(2)=n;
    auto box=[&](std::string name,Point size,Pose pose){
      scene.getWorldNonConst()->addToObject(name,base*pose,std::make_shared<shapes::Box>(size.x(),size.y(),size.z()),Pose::Identity());
    };
    Point ts((b-a).norm(),(c-a).dot(v),setup["table_thickness_m"].get<double>());
    Pose top=table;top.translate(Point(ts.x()/2,ts.y()/2,-ts.z()/2));box("worktable",ts,top);
    int i=0;for(auto &f:setup.at("fixtures")){Pose p=Pose::Identity();p.translation()=point(f["center_m"]);box("fixture"+std::to_string(i++),point(f["size_m"]),p);}
    scene.getAllowedCollisionMatrixNonConst().setEntry("print_gripper","wrist_3_link",true);
    // Include the support surface under the pedestal only when measured as a fixture.
    check();
  }
  void set(const Vec &a){state.setJointGroupPositions(group,a);state.update();}
  Pose tool() const {return base.inverse()*state.getGlobalLinkTransform("print_tcp");}
  Eigen::MatrixXd jac() const {
    Eigen::MatrixXd j;
    if(!state.getJacobian(group,flange,Point(0,0,.174),j))throw std::runtime_error("Cannot evaluate tool Jacobian");
    return j;
  }
  void check(){
    ++samples; double jm=10.;
    const Point xyz=tool().translation();low=low.cwiseMin(xyz);high=high.cwiseMax(xyz);
    for(int i=0;i<6;++i){
      const auto &b=model->getVariableBounds(group->getVariableNames()[i]);
      jm=std::min(jm,std::min(q[i]-b.min_position_, b.max_position_-q[i]));
    }
    min_joint=std::min(min_joint,jm);
    if(jm<.0873 || std::abs(std::sin(q[2]))<.12 || std::abs(std::sin(q[4]))<.12)
      throw std::runtime_error(location+": joint limit or elbow/wrist singularity margin");
    auto j=jac();j.topRows(3)/=.5;
    auto sv=j.jacobiSvd().singularValues().eval();double ratio=sv[5]/sv[0];min_ratio=std::min(min_ratio,ratio);
    if(!std::isfinite(ratio)||ratio<.02) throw std::runtime_error(location+": ill-conditioned Jacobian");
    Pose relative=table.inverse()*base.inverse()*state.getGlobalLinkTransform("tool0");
    for(double x:{-.5,.5})for(double y:{-.5,.5})for(double z:{0.,1.}){
      double h=(relative*Point(x*envelope.x(),y*envelope.y(),z*envelope.z())).z();
      min_clear=std::min(min_clear,h);
      if(h<.05)throw std::runtime_error(location+": gripper below 50 mm table clearance");
    }
    collision_detection::CollisionRequest req;collision_detection::CollisionResult result;
    req.contacts=true;req.max_contacts=1;scene.checkCollision(req,result,state);
    if(result.collision){auto it=result.contacts.begin();throw std::runtime_error(location+": collision "+(it==result.contacts.end()?"":it->first.first+" / "+it->first.second));}
  }
  Vec ik(const Pose &target,const Vec &seed){
    Vec x=seed;const Pose goal=base*target;
    for(int k=0;k<90;++k){
      set(x);const Pose t=state.getGlobalLinkTransform("print_tcp");
      Point dp=goal.translation()-t.translation();Eigen::AngleAxisd aa(goal.linear()*t.linear().transpose());
      if(dp.norm()<.000015 && std::abs(aa.angle())<.00008)return x;
      Vec e(6);e<<dp,aa.axis()*aa.angle();Eigen::Matrix<double,6,6> j;
      for(int i=0;i<6;++i){
        Vec perturbed=x;perturbed[i]+=.00001;set(perturbed);
        const Pose shifted=state.getGlobalLinkTransform("print_tcp");
        Eigen::AngleAxisd dr(shifted.linear()*t.linear().transpose());
        j.block<3,1>(0,i)=(shifted.translation()-t.translation())/.00001;
        j.block<3,1>(3,i)=dr.axis()*dr.angle()/.00001;
      }
      Vec step=j.transpose()*(j*j.transpose()+.00001*Eigen::MatrixXd::Identity(6,6)).ldlt().solve(e);
      x+=step/std::max(1.,step.cwiseAbs().maxCoeff()/.12);
    }
    throw std::runtime_error(location+": inverse kinematics failed");
  }
  void joint_segment(const Vec &end){
    Vec begin=q;int n=std::max(1,int(std::ceil((end-begin).cwiseAbs().maxCoeff()/.007)));
    for(int i=1;i<=n;++i){q=begin+(end-begin)*double(i)/n;set(q);check();}
  }
  void contour_joint(const Pose &end,int phase,int layer,int contour,json &rows,int depth=0){
    const Vec begin_q=q;
    const Pose begin=tool();
    const Vec end_q=ik(end,begin_q);
    const double delta=(end_q-begin_q).cwiseAbs().maxCoeff();
    bool split=delta>.12;
    for(double t:{.25,.5,.75}){
      set(begin_q+t*(end_q-begin_q));
      const Pose sample=tool();
      split|=(sample.translation()-((1-t)*begin.translation()+t*end.translation())).norm()>.0006;
      split|=std::abs(Eigen::AngleAxisd(sample.linear()*end.linear().transpose()).angle())>.012;
    }
    set(begin_q);
    if(split){
      if(depth>=12)throw std::runtime_error(location+": cannot maintain joint-space trace tolerance");
      Pose mid=end;mid.translation()=(begin.translation()+end.translation())*.5;
      contour_joint(mid,phase,layer,contour,rows,depth+1);
      contour_joint(end,phase,layer,contour,rows,depth+1);return;
    }
    joint_segment(end_q);
    if(delta<.000001)return;
    const Point p=end.translation();
    double cap=phase==3?.10:.16;
    double speed=std::min(.9,cap*delta/std::max(.00001,(p-begin.translation()).norm())*.90);
    rows.push_back({phase,layer,contour,values(q),{p.x(),p.y(),p.z()},speed});
  }
  json run(const json &request){
    Vec start=q;json rows=json::array();const auto &targets=request.at("targets");
    auto rot=point(request["rotation"]);Eigen::Matrix3d orientation=Eigen::AngleAxisd(rot.norm(),rot.normalized()).toRotationMatrix();
    auto row=[&](int kind,int layer,int contour,const Vec &j,Point p){
      rows.push_back({kind,layer,contour,values(j),{p.x(),p.y(),p.z()},.55});
    };
    for(size_t k=0;k<targets.size();++k){
      const auto &r=targets[k];int phase=r[0],layer=r[1],contour=r[2];
      location="layer "+std::to_string(layer)+", contour "+std::to_string(contour);
      Pose end=Pose::Identity();end.linear()=orientation;end.translation()=point(r[3]);
      if(k==0){Vec sol=ik(end,q);joint_segment(sol);row(0,layer,contour,q,end.translation());continue;}
      set(q);contour_joint(end,phase,layer,contour,rows);
    }
    location="return to ready";joint_segment(start);row(0,0,0,q,tool().translation());
    return {{"rows",rows},{"bounds",{low.x()-.008,high.x()+.008,low.y()-.008,high.y()+.008,low.z()-.008,high.z()+.008}},{"min_clearance_m",min_clear},{"min_jacobian_ratio",min_ratio},{"min_joint_margin_rad",min_joint},{"samples",samples}};
  }
};
int main(int argc,char**argv){
  try{
    if(argc!=3)throw std::runtime_error("Expected URDF and SRDF");
    auto u=urdf::parseURDF(contents(argv[1]));auto s=std::make_shared<srdf::Model>();
    if(!u||!s->initString(*u,contents(argv[2])))throw std::runtime_error("Model load failed");
    auto model=std::make_shared<RobotModel>(u,s);
    json request;std::cin>>request;Validator checker(model,request.at("setup"),joints(request.at("start_q")));
    std::cout<<checker.run(request).dump()<<std::endl;return 0;
  } catch(const std::exception &e){std::cerr<<e.what()<<std::endl;return 2;}
}
