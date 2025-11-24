#include "plan_manage/traj_manager.h"

#include <omp.h>
#include <cmath>
#include <chrono>

using namespace chrono;

void TrajPlanner::init(const ros::NodeHandle& nh)
{
  std::string ns = nh.getNamespace();
  ROS_INFO("Namespace: %s", ns.c_str());

  try {
      if (ns.find("car_") != std::string::npos) {
          int firstcar=ns.find("car_");
          std::string id_str = ns.substr(ns.find("car_",firstcar+1) + 4);
          car_id_ = std::stoi(id_str);
          ROS_INFO("Extracted car_id: %d", car_id_);
      } else {
          ROS_WARN("Namespace does not contain 'car_' prefix. Using default car_id: %d", car_id_);
      }
  } catch (const std::invalid_argument& e) {
      ROS_ERROR("Failed to extract car_id from namespace: %s. Error: %s", ns.c_str(), e.what());
      ROS_WARN("Using default car_id: %d", car_id_);
  } catch (const std::out_of_range& e) {
      ROS_ERROR("car_id out of range in namespace: %s. Error: %s", ns.c_str(), e.what());
      ROS_WARN("Using default car_id: %d", car_id_);
  }

  nh_ = nh;

  // nh_.param("planning/car_id", car_id_, 0);
  nh_.param("/planning/traj_piece_duration", traj_piece_duration_, 2.5);
  nh_.param("/planning/traj_res", traj_res_, 8);
  nh_.param("/planning/dense_traj_res", dense_traj_res_, 20);

  nh_.getParam("/cars_num", cars_num_);
  cout<<"cars_num"<<cars_num_<<endl;
  if(hPolys_forallcar.size() < cars_num_){
    hPolys_forallcar.resize(cars_num_);
  }
  nh_.getParam("/car_d_cr", car_d_cr_);
  nh_.getParam("/car_length", car_length_);
  nh_.getParam("/car_width", car_width_);
  nh_.getParam("/car_wheelbase", car_wheelbase_);

  /*  kino a* intial  */
  kino_path_finder_.reset(new path_searching::KinoAstar);
  kino_path_finder_->setMap(map_ptr_);
  kino_path_finder_->init(nh_);

  ploy_traj_opt_.reset(new plan_manage::PolyTrajOptimizer);
  // ploy_traj_opt_->setParam(nh_, cfg_);
  ploy_traj_opt_->init(nh_);
  
  MincoPathPub_.resize(cars_num_);

  KinopathPub_ = nh_.advertise<visualization_msgs::Marker>("car_"+to_string(car_id_)+"_kino_trajs", 10);
  Rectangle_poly_pub_ = nh_.advertise<decomp_ros_msgs::PolyhedronArray>("car_"+to_string(car_id_)+"_polyhedrons", 1);
  minco_traj_pub_ = nh_.advertise<nav_msgs::Path>("vis/car_"+to_string(car_id_)+"_minco_traj", 2); // for visualizaion
  for(int id = 0; id < cars_num_; id++)
    MincoPathPub_[id] = nh_.advertise<kinematics_simulator::Trajectory>("/car_" + to_string(id) + "/trajectory", 1); // for control
  // TrajPathPub_ = nh_.advertise<swarm_bridge::Trajectory>("/broadcast_traj_from_planner", 1); // for swarm communication
  wholebody_traj_pub_ = nh_.advertise<visualization_msgs::Marker>("vis/car_"+to_string(car_id_)+"wholebodyTraj", 2);

}

void TrajPlanner::setMap(const MappingProcess::Ptr& ptr)
{
  this->map_ptr_ = ptr;
}


// use hybrid a* to generate a path
bool TrajPlanner::getKinoPath(Eigen::Vector4d &end_state, bool first_search)
{

  Eigen::Vector4d start_state;
  Eigen::Vector2d init_ctrl;

  start_state = start_state_;
  init_ctrl << start_ctrl_;
  //steer and acc


  Eigen::Vector2d start_pos = start_state.head(2);
  kino_path_finder_->findNearestNode(start_pos, first_search);
  kino_path_finder_->reset();
  auto searcht1 = high_resolution_clock::now();

  std::cout<<"start state: "<<start_state.transpose()<<" end_state: "<<end_state.transpose()<<std::endl;
  std::cout<<"init ctrl: "<<init_ctrl.transpose()<<std::endl;
  int status = kino_path_finder_->search(start_state, init_ctrl, end_state, true);
  auto searcht2 = high_resolution_clock::now();
  std::chrono::duration<double, std::milli> search_ms = searcht2 - searcht1;
  std::cout<<"search time: "<< search_ms.count() << " ms" <<std::endl;
  if (status == path_searching::KinoAstar::NO_PATH)
  {
    std::cout << "[kino replan]: kinodynamic search fail!" << std::endl;

    // retry searching with discontinuous initial state
    kino_path_finder_->reset();
    status = kino_path_finder_->search(start_state, init_ctrl, end_state, false);
    if (status == path_searching::KinoAstar::NO_PATH)
    {
      std::cout << "[kino replan]: Can't find path." << std::endl;
      return false;
    }
    else
    {
      std::cout << "[kino replan]: retry search success." << std::endl;
    }
  }
  else
  {
    std::cout << "[kino replan]: kinodynamic search success." << std::endl;
  }

  kino_path_finder_->getKinoNode(kino_trajs_);  

  return true;
}

void TrajPlanner::setInitStateAndInput(const Eigen::Vector4d& state, const double& start_time)
{
  has_init_state_ = true;
  start_state_ = state;
  if(start_state_(3) < 0.05)
    start_state_(3) = 0.05;
  start_time_ = start_time;

  Eigen::Vector2d init_ctrl(0.0, 0.0);
  start_ctrl_ = init_ctrl;
}

void TrajPlanner::setInitStateAndInput(const double& t, Eigen::Vector4d& replan_init_state)
{
  has_init_state_ = true;
  start_time_  = t;

  int id = traj_container_.locateSingulId(t);
  

  double t_bar = t - traj_container_.singul_traj[id].start_time;
  if(t_bar > traj_container_.singul_traj[id].duration)
  {
      t_bar = traj_container_.singul_traj[id].duration;
  }
  int singul = traj_container_.singul_traj[id].traj.getSingul(t_bar);
  Eigen::Vector2d start_pos = traj_container_.singul_traj[id].traj.getPos(t_bar);
  Eigen::Vector2d start_vel = traj_container_.singul_traj[id].traj.getdSigma(t_bar);
  Eigen::Vector2d start_acc = traj_container_.singul_traj[id].traj.getddSigma(t_bar);
  double init_yaw = atan2(singul * start_vel(1), singul * start_vel(0));
  double init_vel = singul * start_vel.norm();
  Eigen::Vector4d init_state;
  init_state << start_pos, init_yaw, init_vel;

  Eigen::Matrix2d B;
  B << 0, -1,
       1,  0;
  double init_steer = atan(singul * (start_acc.transpose() * B * start_vel)(0, 0) * car_wheelbase_ / pow(start_vel.norm(), 3));
  double init_acc = singul * (start_vel.transpose() * start_acc)(0, 0) / start_vel.norm();
  Eigen::Vector2d init_input(init_steer, init_acc);

  replan_init_state = init_state;
  start_state_ = init_state;
  start_ctrl_  = init_input; 
}

void TrajPlanner::displayKinoPath(std::shared_ptr<plan_utils::KinoTrajData> kino_trajs)
{
  visualization_msgs::Marker sphere, line_strip, carMarkers;
  sphere.header.frame_id = line_strip.header.frame_id = carMarkers.header.frame_id = "map";
  sphere.header.stamp = line_strip.header.stamp = carMarkers.header.stamp = ros::Time::now();
  sphere.type = visualization_msgs::Marker::SPHERE_LIST;
  line_strip.type = visualization_msgs::Marker::LINE_STRIP;
  // carMarkers.type = visualization_msgs::Marker::LINE_LIST;


  sphere.action = visualization_msgs::Marker::DELETE;
  line_strip.action = visualization_msgs::Marker::DELETE;
  // carMarkers.action = visualization_msgs::Marker::DELETE;

  KinopathPub_.publish(sphere);
  KinopathPub_.publish(line_strip);
  // path_pub.publish(carMarkers);

  sphere.action = line_strip.action = carMarkers.action = visualization_msgs::Marker::ADD;
  sphere.id = 0;
  line_strip.id = 1000;

  sphere.pose.orientation.w = line_strip.pose.orientation.w = 1.0;
  sphere.color.a = line_strip.color.a = 0.5;
  sphere.scale.x = 0.5;
  sphere.scale.y = 0.5;
  sphere.scale.z = 0.5;
  line_strip.scale.x = 0.25;

  geometry_msgs::Point pt;
  unsigned int size = kino_trajs->size();
  for (unsigned int i = 0; i < size; ++i){
    sphere.color.r = line_strip.color.r = i*1.0/(size*1.0);
    sphere.color.g = line_strip.color.g = 0.0;
    sphere.color.b = line_strip.color.b = i*1.0/(size*1.0);

    for (int k = 0; k < kino_trajs->at(i).traj_pts.size(); k++)
    {
      Eigen::Vector3d trajpt = kino_trajs->at(i).traj_pts[k];
      double yaw = kino_trajs->at(i).thetas[k];
      pt.x = trajpt(0);
      pt.y = trajpt(1);
      pt.z = 0.1;
      sphere.points.push_back(pt);
      line_strip.points.push_back(pt);

    }
  }

  KinopathPub_.publish(sphere);
  KinopathPub_.publish(line_strip);
  // path_pub.publish(carMarkers);
}

void TrajPlanner::displayMincoTraj(std::shared_ptr<plan_utils::SingulTrajData> display_traj)
{
    nav_msgs::Path path_msg;
    geometry_msgs::PoseStamped pose;
    pose.pose.orientation.w = 1.0;
    pose.pose.orientation.x = 0.0;
    pose.pose.orientation.y = 0.0;
    pose.pose.orientation.z = 0.0;
    for (unsigned int i = 0; i < display_traj->size(); ++i)
    {
        double total_duration = display_traj->at(i).duration;
        for (double t = 0; t <= total_duration; t += 0.01)
        {
            Eigen::Vector2d pt = display_traj->at(i).traj.getPos(t);
            pose.pose.position.x = pt(0);
            pose.pose.position.y = pt(1);
            pose.pose.position.z = 0.2;
            path_msg.poses.push_back(pose);
        }
    }

    path_msg.header.frame_id = "map";
    minco_traj_pub_.publish(path_msg);  



  double last_debugyaw =  display_traj->at(0).traj.getAngle(0.0);

  for (unsigned int i = 0; i < display_traj->size(); ++i){
    double total_duration = display_traj->at(i).duration;
    for (double t = 0; t <= total_duration; t += 0.01){

      Eigen::Vector2d pt = display_traj->at(i).traj.getPos(t);
      pose.pose.position.x = pt(0);
      pose.pose.position.y = pt(1);
      pose.pose.position.z = 0.4;
      path_msg.poses.push_back(pose);
      Eigen::Vector2d vel = display_traj->at(i).traj.getdSigma(t);
      double yaw = display_traj->at(i).traj.getAngle(t);
      // std::cout<<"pos: "<<pt.transpose()<<" vel: "<<vel.transpose()<<" yaw: "<<yaw<<std::endl;

      // if(fabs(yaw-last_debugyaw)>0.2){
      // }
      last_debugyaw = yaw;
    }

  }
  visualization_msgs::Marker carMarkers;
  carMarkers.header.frame_id = "map";
  carMarkers.header.stamp = ros::Time::now();
  carMarkers.type = visualization_msgs::Marker::LINE_LIST;
  carMarkers.action = visualization_msgs::Marker::DELETE;
  wholebody_traj_pub_.publish(carMarkers);
  carMarkers.action = visualization_msgs::Marker::ADD;
  carMarkers.id = 21;
  carMarkers.pose.orientation.w = 1.00;
  carMarkers.ns = "trajwholepub";
  carMarkers.color.r = 1.00;
  carMarkers.color.g = 0.00;
  carMarkers.color.b = 1.00;
  carMarkers.color.a = 1.00;
  carMarkers.scale.x = 0.05;
  geometry_msgs::Point pt;
  for (unsigned int i = 0; i < display_traj->size(); ++i){
    double total_duration = display_traj->at(i).duration;
    for (double t = 0; t <= total_duration; t += 0.1){
      Eigen::Vector2d pos = display_traj->at(i).traj.getPos(t);
      double yaw = display_traj->at(i).traj.getAngle(t);
      pt.x = pos(0);
      pt.y = pos(1);
      pt.z = 0.1;
      geometry_msgs::Point point1;
      geometry_msgs::Point point2;
      geometry_msgs::Point point3;
      geometry_msgs::Point point4;
      Eigen::Matrix2d R;
      R << cos(yaw),-sin(yaw),
            sin(yaw),cos(yaw);
      Eigen::Vector2d offset1, tmp1;
      offset1 = R*Eigen::Vector2d(car_length_/2.0+car_d_cr_,car_width_/2.0);
      tmp1 = pos+offset1;
      point1.x = tmp1[0]; 
      point1.y = tmp1[1];
      point1.z = 0;

      Eigen::Vector2d offset2, tmp2;
      offset2 = R*Eigen::Vector2d(car_length_/2.0+car_d_cr_,-car_width_/2.0);
      tmp2 = pos+offset2;
      point2.x = tmp2[0]; 
      point2.y = tmp2[1];
      point2.z = 0;

      Eigen::Vector2d offset3, tmp3;
      offset3 = R*Eigen::Vector2d(-car_length_/2.0+car_d_cr_,-car_width_/2.0);
      tmp3 = pos+offset3;
      point3.x = tmp3[0]; 
      point3.y = tmp3[1];
      point3.z = 0;

      Eigen::Vector2d offset4, tmp4;
      offset4 = R*Eigen::Vector2d(-car_length_/2.0+car_d_cr_,car_width_/2.0);
      tmp4 = pos+offset4;
      point4.x = tmp4[0]; 
      point4.y = tmp4[1];
      point4.z = 0;

      carMarkers.points.push_back(point1);
      carMarkers.points.push_back(point2);

      carMarkers.points.push_back(point2);
      carMarkers.points.push_back(point3);

      carMarkers.points.push_back(point3);
      carMarkers.points.push_back(point4);

      carMarkers.points.push_back(point4);
      carMarkers.points.push_back(point1);

    }

  }

  wholebody_traj_pub_.publish(carMarkers);



}

bool TrajPlanner::RunMINCOParking()
{

  // traj_container_.clearSingul();
  Eigen::MatrixXd flat_finalState(2, 3),  flat_headState(2,3);
  Eigen::VectorXd ego_piece_dur_vec;
  Eigen::MatrixXd ego_innerPs;
  ROS_WARN("begin to run minco");
  nav_msgs::Path debug_msg0,debug_msg1;
  display_hPolys_.clear();

  // double worldtime =  head_state_.time_stamp;
  double worldtime = start_time_;
  double basetime = 0.0;

  /*try to merge optimization process*/
  std::vector<std::vector<Eigen::MatrixXd>> sfc_container;
  std::vector<int> singul_container;
  Eigen::VectorXd duration_container;
  std::vector<Eigen::MatrixXd> waypoints_container;
  std::vector<Eigen::MatrixXd> iniState_container, finState_container;
  duration_container.resize(kino_trajs_.size());

  for(unsigned int i = 0; i < kino_trajs_.size(); i++)
  {
    double timePerPiece = traj_piece_duration_;
    int segment_idx = i;
    plan_utils::FlatTrajData kino_traj = kino_trajs_.at(i);
    singul_container.push_back(kino_traj.singul);
    std::vector<Eigen::Vector3d> pts = kino_traj.traj_pts;
    plan_utils::MinJerkOpt initMJO;
    plan_utils::Trajectory initTraj;
    int piece_nums;
    double initTotalduration = 0.0;
    for(const auto pt : pts)
    {
      initTotalduration += pt[2];
    }
    piece_nums = std::max(int(initTotalduration / timePerPiece + 0.5),2);
    cout<<"initTotalduration"<<initTotalduration<<"timePerPiece"<<timePerPiece<<endl;
    timePerPiece = initTotalduration / piece_nums;
    ego_piece_dur_vec.resize(piece_nums);
    ego_piece_dur_vec.setConstant(timePerPiece);
    duration_container[i] = timePerPiece * piece_nums * 1.5;
    ego_innerPs.resize(2, piece_nums-1);
    std::vector<Eigen::Vector3d> statelist;
    double res_time = 0;
    for(int i = 0; i < piece_nums; i++ )
    {
      int resolution;
      if(i==0||i==piece_nums-1)
      {
        resolution = dense_traj_res_;
      }
      else
      {
        resolution = traj_res_;
      }
      for(int k = 0; k <= resolution; k++)
      {
        double t = basetime+res_time + 1.0*k/resolution*ego_piece_dur_vec[i];
        Eigen::Vector3d pos = kino_path_finder_->evaluatePos(t);
        // double t = res_time + 1.0 * k / resolution * ego_piece_dur_vec[i];
        // cout << "t: " << t << endl;
        // Eigen::Vector3d pos = kino_path_finder_->CalculateInitPos(t, kino_traj.singul);
        statelist.push_back(pos);
        if(k==resolution && i!=piece_nums-1)
        {
          ego_innerPs.col(i) = pos.head(2);
        }
      }
      res_time += ego_piece_dur_vec[i];
    }
    std::cout<<"s: "<<kino_traj.singul<<"\n";
    
    double tm1 = ros::Time::now().toSec();
    auto corridor_t1 = std::chrono::high_resolution_clock::now();

    getRectangleConst(statelist);
    sfc_container.push_back(hPolys_);
    display_hPolys_.insert(display_hPolys_.end(),hPolys_.begin(),hPolys_.end());

    // display_hPolys(display_hPolys_);
    displayPolyH(display_hPolys_);
    auto corridor_t2 = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double, std::milli> corridor_ms = corridor_t2 - corridor_t1;
    cout << "corridor time: " << corridor_ms.count() << " ms" << endl;
    
    waypoints_container.push_back(ego_innerPs);
    iniState_container.push_back(kino_traj.start_state);
    finState_container.push_back(kino_traj.final_state);
    basetime += initTotalduration;

  }
  // hPolys_forallcar.resize(cars_num_);
  hPolys_forallcar.at(car_id_)= display_hPolys_;
  sfc_container=hPolys_forallcar;

  std::cout<<"try to optimize!\n";
  // iniState_container[0](1, 1) = 3.0;
  if(!ploy_traj_opt_){
    ROS_ERROR("ploy_traj_opt_ is NULL!");
  }

  int flag_success = ploy_traj_opt_->OptimizeTrajectory(iniState_container, finState_container,
                                                        waypoints_container, duration_container,
                                                        sfc_container, singul_container, worldtime, 0.0);
  std::cout<<"optimize ended!\n";



  if (flag_success)
  {
    traj_container_.clearSingul();
    std::cout << "[PolyTrajManager] Planning success ! " << std::endl;
    for(int id = 0; id < cars_num_; id++)
      traj_container_.addSingulTraj( (*ploy_traj_opt_->getMinJerkOptPtr())[id].getTraj(1), worldtime, id);
    
    /* test the topology invariant*/
    // double traj_duration = traj_container_.singul_traj[0].traj.getDurations().sum();
    // double S_topo = 0.0;
    // Eigen::Matrix2d Mat_B;
    // Mat_B << 0, -1,
    //          1,  0;
    // for(double ts = 0.0; ts < traj_duration; ts += 0.2)
    // {
    //   Eigen::Vector2d p = traj_container_.singul_traj[0].traj.getPos(ts);
    //   Eigen::Vector2d p_dot = traj_container_.singul_traj[0].traj.getdSigma(ts);
    //   S_topo += (p_dot.transpose() * Mat_B * p)(0, 0) * 0.2;
    // }
    
    // cout << "The overall S of topology is : " << S_topo << endl;
    /*----------------------------*/
    return true;
  }
  else
  {
    ROS_ERROR("[PolyTrajManager] Planning fails! ");
    return false;
    // return kWrongStatus;
  }

}

void TrajPlanner::publishTraj2Simulator()
{
    ros::Time t0 = ros::Time().fromSec(start_time_);
    for(int id = 0; id < cars_num_; id++)
    {
        kinematics_simulator::Trajectory traj_msg;
        kinematics_simulator::SingleMinco sm;
        Eigen::MatrixXd poses = traj_container_.singul_traj[id].traj.getPositions();
        Eigen::VectorXd ts = traj_container_.singul_traj[id].traj.getDurations();
        int direction = traj_container_.singul_traj[id].traj.getDirection();
        // Eigen::MatrixXd init = kino_trajs_.at(i).start_state;
        // Eigen::MatrixXd fina = kino_trajs_.at(i).final_state;
        Eigen::MatrixXd init = traj_container_.singul_traj[id].traj.getInitState();
        Eigen::MatrixXd fina = traj_container_.singul_traj[id].traj.getFinalState();

        sm.head_x.x = init.row(0)[0];
        sm.head_x.y = init.row(0)[1];
        sm.head_x.z = init.row(0)[2];
        sm.head_y.x = init.row(1)[0];
        sm.head_y.y = init.row(1)[1];
        sm.head_y.z = init.row(1)[2];

        sm.tail_x.x = fina.row(0)[0];
        sm.tail_x.y = fina.row(0)[1];
        sm.tail_x.z = fina.row(0)[2];
        sm.tail_y.x = fina.row(1)[0];
        sm.tail_y.y = fina.row(1)[1];
        sm.tail_y.z = fina.row(1)[2];
        // sm.reverse = singul_container[i] == 1?false:true;
        // sm.reverse = kino_trajs_.at(i).singul == 1?false:true;
        sm.reverse = false;
        sm.start_time = t0;
        // t0 = t0 + ros::Duration().fromSec(ts.sum());
        for (int i=0; i<poses.cols(); i++)
        {
            geometry_msgs::Point temp;
            temp.x = poses(0, i);
            temp.y = poses(1, i);
            temp.z = 0;
            sm.pos_pts.push_back(temp);
        }
        for (int i=0; i<ts.size(); i++)
        {
            sm.t_pts.push_back(ts(i));
        }

        traj_msg.minco_path.trajs.push_back(sm);
        traj_msg.traj_type = 1;
        MincoPathPub_[id].publish(traj_msg);
    }

}

void TrajPlanner::getRectangleConst(std::vector<Eigen::Vector3d> statelist)
{
    hPolys_.clear();
    double resolution = map_ptr_->getResolution();
    double step = resolution * 1.0;
    double limitBound = 10.0;

    for(const auto state : statelist)
    {
        Eigen::Vector2d pos = state.head(2);
        double yaw = state(2);
        Eigen::Matrix2d ego_R;
        ego_R << cos(yaw), -sin(yaw),
                 sin(yaw), cos(yaw);
        
        Eigen::Vector4d distance2center;
        distance2center << car_width_ / 2.0, car_length_ / 2.0 + car_d_cr_, car_width_ / 2.0, car_length_ / 2.0 - car_d_cr_;
        Eigen::Vector4d have_stopped_expanding;
        have_stopped_expanding << 1.0, 1.0, 1.0, 1.0;

        Eigen::MatrixXd hPoly;
        hPoly.resize(4, 4);
        while(have_stopped_expanding.norm() != 0)
        {
            for(int i = 0; i < 4; i++)
            {
            
                Eigen::Vector2d point1, point2, newpoint1, newpoint2; 
                bool isocc = false;               
                switch(i)
                {
                case 0: // dy
                    point1 = pos + ego_R * Eigen::Vector2d(-distance2center(3), distance2center(0));
                    point2 = pos + ego_R * Eigen::Vector2d(distance2center(1), distance2center(0));
                    newpoint1 = pos + ego_R * Eigen::Vector2d(-distance2center(3), distance2center(0) + step);
                    newpoint2 = pos + ego_R * Eigen::Vector2d(distance2center(1), distance2center(0) + step);

                    kino_path_finder_->checkCollisionUsingLine(point1, newpoint1, isocc);
                    if(isocc)
                    {
                        have_stopped_expanding(i) = 0.0;
                        break;
                    }

                    kino_path_finder_->checkCollisionUsingLine(newpoint1, newpoint2, isocc);
                    if(isocc)
                    {
                        have_stopped_expanding(i) = 0.0;
                        break;
                    }

                    kino_path_finder_->checkCollisionUsingLine(newpoint2, point2, isocc);
                    if(isocc)
                    {
                        have_stopped_expanding(i) = 0.0;
                        break;
                    }

                    distance2center(i) += step;
                    if(distance2center(i) - car_width_ / 2.0 > limitBound)
                    {
                        have_stopped_expanding(i) = 0.0;
                        break;
                    }
                    break;

                case 1: // dx
                    point1 = pos + ego_R * Eigen::Vector2d(distance2center(1), distance2center(0));
                    point2 = pos + ego_R * Eigen::Vector2d(distance2center(1), -distance2center(2));
                    newpoint1 = pos + ego_R * Eigen::Vector2d(distance2center(1) + step, distance2center(0));
                    newpoint2 = pos + ego_R * Eigen::Vector2d(distance2center(1) + step, -distance2center(2));

                    kino_path_finder_->checkCollisionUsingLine(point1, newpoint1, isocc);
                    if(isocc)
                    {
                        have_stopped_expanding(i) = 0.0;
                        break;
                    }

                    kino_path_finder_->checkCollisionUsingLine(newpoint1, newpoint2, isocc);
                    if(isocc)
                    {
                        have_stopped_expanding(i) = 0.0;
                        break;
                    }

                    kino_path_finder_->checkCollisionUsingLine(newpoint2, point2, isocc);
                    if(isocc)
                    {
                        have_stopped_expanding(i) = 0.0;
                        break;
                    }

                    distance2center(i) += step;
                    if(distance2center(i) - car_length_ / 2.0 - car_d_cr_ > limitBound)
                    {
                        have_stopped_expanding(i) = 0.0;
                        break;
                    }
                    break;

                case 2: // -dy
                    point1 = pos + ego_R * Eigen::Vector2d(distance2center(1), -distance2center(2));
                    point2 = pos + ego_R * Eigen::Vector2d(-distance2center(3), -distance2center(2));
                    newpoint1 = pos + ego_R * Eigen::Vector2d(distance2center(1), -distance2center(2) - step);
                    newpoint2 = pos + ego_R * Eigen::Vector2d(-distance2center(3), -distance2center(2) - step);

                    kino_path_finder_->checkCollisionUsingLine(point1, newpoint1, isocc);
                    if(isocc)
                    {
                        have_stopped_expanding(i) = 0.0;
                        break;
                    }

                    kino_path_finder_->checkCollisionUsingLine(newpoint1, newpoint2, isocc);
                    if(isocc)
                    {
                        have_stopped_expanding(i) = 0.0;
                        break;
                    }

                    kino_path_finder_->checkCollisionUsingLine(newpoint2, point2, isocc);
                    if(isocc)
                    {
                        have_stopped_expanding(i) = 0.0;
                        break;
                    }

                    distance2center(i) += step;
                    if(distance2center(i) - car_width_ / 2.0 > limitBound)
                    {
                        have_stopped_expanding(i) = 0.0;
                        break;
                    }
                    break;

                case 3: // -dx
                    point1 = pos + ego_R * Eigen::Vector2d(-distance2center(3), -distance2center(2));
                    point2 = pos + ego_R * Eigen::Vector2d(-distance2center(3), distance2center(0));
                    newpoint1 = pos + ego_R * Eigen::Vector2d(-distance2center(3) - step, -distance2center(2));
                    newpoint2 = pos + ego_R * Eigen::Vector2d(-distance2center(3) - step, distance2center(0));

                    kino_path_finder_->checkCollisionUsingLine(point1, newpoint1, isocc);
                    if(isocc)
                    {
                        have_stopped_expanding(i) = 0.0;
                        break;
                    }

                    kino_path_finder_->checkCollisionUsingLine(newpoint1, newpoint2, isocc);
                    if(isocc)
                    {
                        have_stopped_expanding(i) = 0.0;
                        break;
                    }

                    kino_path_finder_->checkCollisionUsingLine(newpoint2, point2, isocc);
                    if(isocc)
                    {
                        have_stopped_expanding(i) = 0.0;
                        break;
                    }

                    distance2center(i) += step;
                    if(distance2center(i) - car_length_ / 2.0 + car_d_cr_ > limitBound)
                    {
                        have_stopped_expanding(i) = 0.0;
                        break;
                    }
                    break;

                }
            }
        }
        Eigen::Vector2d point1, norm1;
        point1 = pos + ego_R * Eigen::Vector2d(distance2center(1), distance2center(0));
        norm1 << -sin(yaw), cos(yaw);
        hPoly.col(0).head<2>() = norm1;
        hPoly.col(0).tail<2>() = point1;

        Eigen::Vector2d point2, norm2;
        point2 = pos + ego_R * Eigen::Vector2d(distance2center(1), -distance2center(2));
        norm2 << cos(yaw), sin(yaw);
        hPoly.col(1).head<2>() = norm2;
        hPoly.col(1).tail<2>() = point2;

        Eigen::Vector2d point3, norm3;
        point3 = pos + ego_R * Eigen::Vector2d(-distance2center(3), -distance2center(2));
        norm3 << sin(yaw), -cos(yaw);
        hPoly.col(2).head<2>() = norm3;
        hPoly.col(2).tail<2>() = point3;

        Eigen::Vector2d point4, norm4;
        point4 = pos + ego_R * Eigen::Vector2d(-distance2center(3), distance2center(0));
        norm4 << -cos(yaw), -sin(yaw);
        hPoly.col(3).head<2>() = norm4;
        hPoly.col(3).tail<2>() = point4;   

        hPolys_.push_back(hPoly);     

    }
}

void TrajPlanner::displayPolyH(const std::vector<Eigen::MatrixXd> hPolys)
{
    vec_E<Polyhedron2D> polyhedra;
    polyhedra.reserve(hPolys.size());
    bool goOnce = 1;
    for (const auto &ele : hPolys)
    {
      Polyhedron2D hPoly;
      for (int i = 0; i < ele.cols(); i++)
      {
        hPoly.add(Hyperplane2D(ele.col(i).tail<2>(), ele.col(i).head<2>()));
      }
      if(goOnce){
        polyhedra.push_back(hPoly);
        // goOnce = 0;
      }

    }

    decomp_ros_msgs::PolyhedronArray poly_msg = DecompROS::polyhedron_array_to_ros(polyhedra);
    poly_msg.header.frame_id = "map";
    poly_msg.header.stamp = ros::Time::now();
    Rectangle_poly_pub_.publish(poly_msg);    
}
