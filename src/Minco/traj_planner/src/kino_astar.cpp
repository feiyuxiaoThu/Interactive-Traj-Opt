#include <path_searching/kino_astar.h>
#include <sstream>


#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>

using namespace std;
using namespace Eigen;

namespace path_searching
{

  KinoAstar::~KinoAstar()
  {
    for (int i = 0; i < allocate_num_; i++)
    {
      delete path_node_pool_[i];
    }
    // kino_bicycle_model_.setParam(vp_);
  }

  void KinoAstar::setMap(MappingProcess::Ptr& ptr)
  {
    map_ptr_ = ptr;
  }

  void KinoAstar::init(ros::NodeHandle& nh)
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
    
      nh_.param("/search/horizon", horizon_, 50.0);
      nh_.param("/search/yaw_resolution", yaw_resolution_, 0.3);
      nh_.param("/search/lambda_heu", lambda_heu_, 5.0);
      nh_.param("/search/allocate_num", allocate_num_, 100000);
      nh_.param("/search/check_num", check_num_, 5);
      nh_.param("/search/max_search_time", max_seach_time, 1000.1);
      nh_.param("/search/traj_forward_penalty", traj_forward_penalty, 1.0);
      nh_.param("/search/traj_back_penalty", traj_back_penalty, 2.5);
      nh_.param("/search/traj_gear_switch_penalty", traj_gear_switch_penalty, 15.0);
      nh_.param("/search/traj_steer_penalty", traj_steer_penalty, 0.5);
      nh_.param("/search/traj_steer_change_penalty", traj_steer_change_penalty, 0.0);
      nh_.param("/search/step_arc", step_arc, 0.9);
      nh_.param("/search/checkl", checkl, 0.2);

      nh_.param("/cars_num", cars_num_, 1);
      cout<<"cars_num: "<<cars_num_<<endl;
      // nh_.param("vehicle/car_id", car_id_, 0);
      nh_.param("/car_width", car_width_, 1.9);
      nh_.param("/car_length", car_length_, 4.88);
      nh_.param("/car_wheelbase", car_wheelbase_, 2.85);
      nh_.param("/car_front_suspension", car_front_suspension_, 0.93);
      nh_.param("/car_rear_suspension", car_rear_suspension_, 1.1);
      nh_.param("/car_max_steering_angle", car_max_steering_angle_, 55.0);
      nh_.param("/car_d_cr", car_d_cr_, 1.3864);

      /* ---------- pre-allocated node ---------- */
      path_node_pool_.resize(allocate_num_);
      middle_node_pool_.resize(allocate_num_);
      for (int i = 0; i < allocate_num_; i++)
      {
        path_node_pool_[i] = new PathNode;
        middle_node_pool_[i] = new MiddleNode;
      }
      path_nodes_.clear();
      middle_nodes_.clear();
      last_path_pos_.clear();
      last_path_pos_temp_.clear();

      use_node_num_ = 0;
      use_time_node_num_ = 0;
      iter_num_ = 0;

      have_received_trajs_.resize(cars_num_);
      swarm_traj_container_.resize(cars_num_);
      swarm_last_traj_container_.resize(cars_num_);
      fill(have_received_trajs_.begin(), have_received_trajs_.end(), false);
      ifdynamic_ = false;

      resolution_ = map_ptr_->getResolution();
      yaw_origin_ = -M_PI;
      
      nh_.param("search/max_vel", max_vel_, 6.0);
      nh_.param("search/max_acc", max_acc_, 3.0);
      nh_.param("search/max_cur", max_cur_, 0.3);
      nh_.param("vehicle/car_max_steering_angle", max_steer_, 55.0);

      max_steer_ = max_steer_ * M_PI / 180.0;

      min_vel_ = -max_vel_;
      min_acc_ = -max_acc_;

      inv_resolution_ = 1.0 / resolution_;
      inv_yaw_resolution_ = 1.0 / yaw_resolution_;

      shotptr =std::make_shared<ompl::base::ReedsSheppStateSpace>(1.0 / max_cur_);
      
      // non_siguav = 1.0e-2;
      non_siguav = 0.05;

      car_vertex_small_.clear();
      Eigen::Vector2d vertex_small;
      vertex_small << car_length_ / 2.0 + car_d_cr_, car_width_ / 2.0;
      car_vertex_small_.push_back(vertex_small);
      vertex_small << car_length_ / 2.0 + car_d_cr_, -car_width_ / 2.0;
      car_vertex_small_.push_back(vertex_small);
      vertex_small << -car_length_ / 2.0 + car_d_cr_, -car_width_ / 2.0;
      car_vertex_small_.push_back(vertex_small);
      vertex_small << -car_length_ / 2.0 + car_d_cr_, car_width_ / 2.0;
      car_vertex_small_.push_back(vertex_small);
      vertex_small << car_length_ / 2.0 + car_d_cr_, car_width_ / 2.0;
      car_vertex_small_.push_back(vertex_small);

      //set margain
      // car_length_ += 0.2;
      // car_width_ += 0.2;

      // stores the vertexs of the car
      car_vertex_.clear();
      Eigen::Vector2d vertex;
      vertex << car_length_ / 2.0 + car_d_cr_, car_width_ / 2.0;
      car_vertex_.push_back(vertex);
      vertex << car_length_ / 2.0 + car_d_cr_, -car_width_ / 2.0;
      car_vertex_.push_back(vertex);
      vertex << -car_length_ / 2.0 + car_d_cr_, -car_width_ / 2.0;
      car_vertex_.push_back(vertex);
      vertex << -car_length_ / 2.0 + car_d_cr_, car_width_ / 2.0;
      car_vertex_.push_back(vertex);
      vertex << car_length_ / 2.0 + car_d_cr_, car_width_ / 2.0;
      car_vertex_.push_back(vertex);

      car_length_ += 0.4;
      car_width_ += 0.8;

      car_vertex_big_.clear();
      Eigen::Vector2d vertex_big;
      vertex_big << car_length_ / 2.0 + car_d_cr_, car_width_ / 2.0;
      car_vertex_big_.push_back(vertex_big);
      vertex_big << car_length_ / 2.0 + car_d_cr_, -car_width_ / 2.0;
      car_vertex_big_.push_back(vertex_big);
      vertex_big << -car_length_ / 2.0 + car_d_cr_, -car_width_ / 2.0;
      car_vertex_big_.push_back(vertex_big);
      vertex_big << -car_length_ / 2.0 + car_d_cr_, car_width_ / 2.0;
      car_vertex_big_.push_back(vertex_big);
      vertex_big << car_length_ / 2.0 + car_d_cr_, car_width_ / 2.0;
      car_vertex_big_.push_back(vertex_big);   

      car_length_ -= 0.4;
      car_width_ -= 0.8;   
      // expandNodesVis = nh.advertise<sensor_msgs::PointCloud2>("/vis/expanded_nodes", 1);
  }

  void KinoAstar::setAllCarsTrajs(plan_utils::TrajContainer& trajectory, int& car_id)
  {
      swarm_traj_container_.at(car_id) = trajectory;
      have_received_trajs_[car_id] = true;
      if(!ifdynamic_)
      {
          int number_of_received_trajs = 0;
          for(int i = 0; i < cars_num_; i++)
          {
              if(have_received_trajs_[i])
              {
                  number_of_received_trajs++;
              }
          }
          if(number_of_received_trajs == cars_num_)
          {
              ifdynamic_ = true;
          }
      }
  }

  void KinoAstar::setAllCarsLastTrajs(plan_utils::TrajContainer& trajectory, int& car_id)
  {
      swarm_last_traj_container_.at(car_id) = trajectory;
  }

  void KinoAstar::stateTransit(Eigen::Vector3d &state0,  Eigen::Vector3d &state1,
              Eigen::Vector2d &ctrl_input)
  {
      //helpful var
      double psi = ctrl_input[0]; 
      double s = ctrl_input[1]; 
      if(psi!=0){
        double k = car_wheelbase_ / tan(psi);
        state1[0] = state0[0] + k*(sin(state0[2]+s/k)-sin(state0[2]));
        state1[1] = state0[1] - k*(cos(state0[2]+s/k)-cos(state0[2]));
        state1[2] = state0[2] + s/k;
      }
      else{
        state1[0] = state0[0] + s * cos(state0[2]);
        state1[1] = state0[1] + s * sin(state0[2]);
        state1[2] = state0[2]; 
      }
  }

  void KinoAstar::checkCollisionUsingPosAndYaw(const Eigen::Vector3d &state, bool &res)
  {
      res = false;
      Eigen::Vector2d pos = state.head(2);
      double yaw = state[2];
      Eigen::Matrix2d Rotation_matrix;
      Rotation_matrix << cos(yaw),  -sin(yaw),
                         sin(yaw),  cos(yaw);
      for(int i = 0; i < 4; i++)
      {
          Eigen::Vector2d start_point = pos + Rotation_matrix * car_vertex_[i];
          Eigen::Vector2d end_point = pos + Rotation_matrix * car_vertex_[i+1];

          RayCaster raycaster;
          bool need_ray = raycaster.setInput(start_point / resolution_, end_point / resolution_);
          Eigen::Vector2d half(0.5, 0.5);
          Eigen::Vector2d ray_pt;
          while(raycaster.step(ray_pt))
          {
              Eigen::Vector2d tmp = (ray_pt + half) * resolution_;
              if(map_ptr_->getVoxelState2d(tmp) == 1)
              {
                  // ROS_ERROR("Collision!");
                  res = true;
                  return;
                  // break;
              }
              // else
              // {
              //     res = false;
              // }
          }
          // if(res == true)
          // {
              
          //     break;
          // }
      }
  }

  void KinoAstar::checkCollisionUsingLine(const Eigen::Vector2d &start_pt, const Eigen::Vector2d &end_pt, bool &res)
  {
      res = false;
      RayCaster raycaster;
      bool need_ray = raycaster.setInput(start_pt / resolution_, end_pt / resolution_);
      // if(!need_ray)
      // {
      //     res = false;
      //     return;
      // }
      Eigen::Vector2d half = Eigen::Vector2d(0.5, 0.5);
      Eigen::Vector2d ray_pt;
      // if(!raycaster.step(ray_pt))
      // {
      //     res = false;
      //     return;
      // }
      while(raycaster.step(ray_pt))
      {
          Eigen::Vector2d tmp = (ray_pt + half) * resolution_;
          if(map_ptr_->getVoxelState2d(tmp) == 1)
          {
              // ROS_ERROR("collision!");
              res = true;
              return;
          }
      }
  }

  int KinoAstar::search(Eigen::Vector4d start_state, Eigen::Vector2d init_ctrl,
                               Eigen::Vector4d end_state,bool use3d)
  {
    bool isocc = false;  bool initsearch = false;
    ros::Time t1 = ros::Time::now();

    checkCollisionUsingPosAndYaw(end_state.head(3), isocc);
    if(isocc){
      ROS_WARN("KinoAstar: end is not free!");
      return NO_PATH;
    }
    start_state_ = start_state;
    start_ctrl_ = init_ctrl;
    end_state_ = end_state;
    Eigen::Vector2i end_index;
    map_ptr_->posToIndex2d(end_state.head(2), end_index);
    /* ---------- initialize ---------- */
    
    PathNodePtr cur_node = path_node_pool_[0];
    cur_node->parent = NULL;
    cur_node->state = start_state.head(3);
    map_ptr_->posToIndex2d(start_state.head(2), cur_node->index);
    cur_node->yaw_idx = yawToIndex(start_state[2]);
    cur_node->g_score = 0.0;
    cur_node->input = Eigen::Vector2d(0.0,0.0);
    cur_node->singul = getSingularity(start_state(3));
    cur_node->number = 0;
    cur_node->f_score = lambda_heu_ * getHeu(cur_node->state, end_state);
    cur_node->node_state = IN_OPEN_SET;
    open_set_.push(cur_node);
    use_node_num_ += 1;
    if(!use3d)
      expanded_nodes_.insert(cur_node->index, cur_node);
    else
      expanded_nodes_.insert(cur_node->index, yawToIndex(start_state[2]),cur_node);
    PathNodePtr terminate_node = NULL;
    if(cur_node->singul == 0){ initsearch = true;}
    /* ---------- search loop ---------- */
    while (!open_set_.empty())
    {
      /* ---------- get lowest f_score node ---------- */
      cur_node = open_set_.top();

      /* ---------- determine termination ---------- */
      // to decide the near end
      bool reach_horizon = (cur_node->state.head(2) - start_state_.head(2)).norm() >= horizon_;
      // double t1 = ros::Time::now().toSec();
      if((cur_node->state.head(2) - end_state_.head(2)).norm()<15.0&& initsearch){
    
        is_shot_sucess(cur_node->state,end_state_.head(3));
      }
      // double t2 = ros::Time::now().toSec();
      // std::cout<<"one-shot time: "<<(t2-t1)*1000<<" ms"<<std::endl;
      
      if (is_shot_succ_)
      {
        terminate_node = cur_node;
        retrievePath(terminate_node);
        has_path_ = true;
        if (is_shot_succ_)
        {
          /* one shot trajectory */

          ROS_WARN("one shot! iter num: %d",iter_num_);
          return REACH_END;
        }
        else if (reach_horizon)
        {
          cout << "[Kino Astar]: Reach horizon_" << endl;
          return REACH_HORIZON;
        }
      }
      ros::Time t2 = ros::Time::now();
      // double runTime = time_profile_tool_.toc() / 1000.0;
      double runTime = (t2 - t1).toSec() * 1000;
      if(runTime > max_seach_time){
        terminate_node = cur_node;
        retrievePath(terminate_node);
        has_path_ = true;
        if (terminate_node->parent == NULL)
        {

          cout << "[34mKino Astar]: terminate_node->parent == NULL" << endl;
          printf("\033[Kino Astar]: NO_PATH \n\033[0m");
          return NO_PATH;
        }
        else
        {
          ROS_WARN("KinoSearch: Reach the max seach time");
          return REACH_END;
        }
      }
      /* ---------- pop node and add to close set ---------- */
      open_set_.pop();
      cur_node->node_state = IN_CLOSE_SET;
      iter_num_ += 1;
      /* ---------- init state propagation ---------- */
      Eigen::Vector3d cur_state = cur_node->state;
      Eigen::Vector3d pro_state;
      Eigen::Vector2d ctrl_input;
      vector<Eigen::Vector2d> inputs;
      double res = 0.5;
      if(!initsearch ){
        if(start_state_[3]>0){
          for(double arc = resolution_; arc <= 2*resolution_ + 1e-3; arc += resolution_){
            for(double steer = -max_steer_; steer <= max_steer_ + 1e-3; steer += res * max_steer_* 1.0){
              ctrl_input<< steer, arc;
              inputs.push_back(ctrl_input);
            }
          }
        }
        else{
          for(double arc = -resolution_; arc >= -2*resolution_ - 1e-3; arc-= resolution_){
            for(double steer = -max_steer_; steer <= max_steer_ + 1e-3; steer += res * max_steer_* 1.0){
              ctrl_input<< steer, arc;
              inputs.push_back(ctrl_input);
            }
          } 
        }
        initsearch = true;
      }
      else{
        for (double arc = -step_arc; arc <= step_arc + 1e-3; arc += 0.5*step_arc){
          if(fabs(arc)<1.0e-2) continue;
          for (double steer = -max_steer_; steer <= max_steer_ + 1e-3; steer += res * max_steer_*1.0)
          {
            ctrl_input << steer, arc;
            inputs.push_back(ctrl_input);
          }
        }
      }
      /* ---------- state propagation loop ---------- */
      for (auto& input:inputs){
        int singul = input[1]>0?1:-1;
        stateTransit(cur_state, pro_state, input);
        // NodeVis(pro_state);

        /* inside map range */
        // if (pro_state(0) <= origin_(0) || pro_state(0) >= map_size_3d_(0)*0.5 ||
        //     pro_state(1) <= origin_(1) || pro_state(1) >= map_size_3d_(1)*0.5)
        // {
        //   std::cout << "[Kino Astar]: out of map range" << endl;
        //   continue;
        // }
        Eigen::Vector2d pro_pos = pro_state.head(2);
        if( !map_ptr_->isInMap2d(pro_pos) )
        {
            std::cout << "[Kino Astar]: out of map range" << endl;
            continue;
        }
        /* not in close set */
        Eigen::Vector2i pro_id;
        map_ptr_->posToIndex2d(pro_state.head(2), pro_id);
        // Eigen::Vector2i pro_id = map_ptr_->posToIndex2d(pro_state.head(2));
        double pro_yaw_id = yawToIndex(pro_state[2]);
        PathNodePtr pro_node;
        if(use3d)
          pro_node = expanded_nodes_.find(pro_id, pro_yaw_id);
        else
          pro_node = expanded_nodes_.find(pro_id);
        if (pro_node != NULL && pro_node->node_state == IN_CLOSE_SET)
        {
          // std::cout<<"in close set!\n";
          continue;
        }

        // /* not in the same voxel */
        Eigen::Vector2i diff = pro_id - cur_node->index;
        int diff_yaw = pro_yaw_id - cur_node->yaw_idx;
        if (diff.norm() == 0 && ((!use3d) || diff_yaw == 0))
        {
          std::cout<<"diff.norm() == 0 && ((!use3d) || diff_yaw == 0)!\n";
          continue;
        }
        /* collision free */
        Eigen::Vector3d xt;
        bool is_occ = false;
        for (int k = 1; k <= check_num_; ++k)
        {
          double tmparc = input[1] * double(k) / double(check_num_);
          Eigen::Vector2d tmpctrl; tmpctrl << input[0],tmparc;
          stateTransit(cur_state, xt, tmpctrl);
          checkCollisionUsingPosAndYaw(xt, is_occ);
          if (is_occ)
          {
            // std::cout<<"occ!\n";
            break;
          }

        }

        if (is_occ)  continue;

        /* ---------- compute cost ---------- */
        double tmp_g_score = 0.0;
        double tmp_f_score = 0.0;
        int lastDir = cur_node->singul;
        if(singul>0){
          tmp_g_score +=  std::fabs(input[1]) * traj_forward_penalty;
        }
        else{
          tmp_g_score += std::fabs(input[1]) * traj_back_penalty;
        }
        // std::cout<<"1111111111111111gscore: "<<tmp_g_score<<"\n";
        if(singul * lastDir < 0){
          tmp_g_score += traj_gear_switch_penalty;
        }
        tmp_g_score += traj_steer_penalty * std::fabs(input[0]) * std::fabs(input[1]);
        tmp_g_score += traj_steer_change_penalty * std::fabs(input[0]-cur_node->input[0]);
        tmp_g_score += cur_node->g_score;
        if(last_path_pos_.size() != 0)
        {
          if(cur_node->number < 20 && cur_node->number + nearest_idx_ < last_path_pos_.size())
          {
            Eigen::Vector2d last_nearest_pos = last_path_pos_[nearest_idx_ + cur_node->number];
            bool collision_between_two_nodes;
            checkCollisionUsingLine(pro_pos, last_nearest_pos, collision_between_two_nodes);   
            if(collision_between_two_nodes && map_ptr_->getVoxelState2d(last_nearest_pos) != 1)   
            {
              // tmp_g_score += 100;
              continue;
            }      
          }
        }

        tmp_f_score = tmp_g_score + lambda_heu_ * getHeu(pro_state, end_state);
        // tmp_f_score = tmp_g_score + lambda_heu_ * getObsHeu(pro_state.head(2));
        // std::cout<<"tmpfscore: "<<tmp_f_score<<"\n";
        // std::cout<<"g1: "<<( ctrl_input(1)*ctrl_input(1) + 10*ctrl_input(0)*ctrl_input(0) + w_time_) * tau<<" g0: "<<backward_penalty<<
        // "h: "<<lambda_heu_ * getHeu(pro_state, end_state)<<"\n";
        /* ---------- compare expanded node in this loop ---------- */
        if (pro_node == NULL)
        {
          pro_node = path_node_pool_[use_node_num_];
          pro_node->index = pro_id;
          pro_node->state = pro_state;
          pro_node->yaw_idx = pro_yaw_id;
          pro_node->f_score = tmp_f_score;
          pro_node->g_score = tmp_g_score;
          pro_node->input = input;
          pro_node->parent = cur_node;
          pro_node->node_state = IN_OPEN_SET;
          pro_node->singul = singul;
          pro_node->number = cur_node->number + 1;
          open_set_.push(pro_node);
          if(use3d)
            expanded_nodes_.insert(pro_id, pro_yaw_id, pro_node);
          else
            expanded_nodes_.insert(pro_id,pro_node);
          use_node_num_ += 1;
          if (use_node_num_ == allocate_num_)
          {
            cout << "run out of memory." << endl;
            return NO_PATH;
          }
        }
        else if (pro_node->node_state == IN_OPEN_SET)
        {

          if (tmp_g_score < pro_node->g_score)
          {
            pro_node->index = pro_id;
            pro_node->state = pro_state;
            pro_node->yaw_idx = pro_yaw_id;
            pro_node->f_score = tmp_f_score;
            pro_node->g_score = tmp_g_score;
            pro_node->input = input;
            pro_node->parent = cur_node;
            pro_node->singul = singul;
            pro_node->number = cur_node->number + 1;
          }
        }
        else
        {
          cout << "error type in searching: " << pro_node->node_state << endl;
        }
      }
    }

    /* ---------- open set empty, no path ---------- */
    // cout << "open set empty, no path." << endl;
    ROS_ERROR("Open set empty, no path!");
    return NO_PATH;
  }


  bool KinoAstar::is_shot_sucess(Eigen::Vector3d state1,Eigen::Vector3d state2){
    
    std::vector<Eigen::Vector3d> path_list;
    double len,st;
    double ct1 = ros::Time::now().toSec();
    st = computeShotTraj(state1,state2,path_list,len);
    double ct2 = ros::Time::now().toSec();
    bool is_occ = false;
    // double t1 = ros::Time::now().toSec();
    for(unsigned int i = 0; i < path_list.size(); ++i){
        checkCollisionUsingPosAndYaw(path_list[i], is_occ);
        if(is_occ) return false;
    }
    // double t2 = ros::Time::now().toSec();

    is_shot_succ_ = true;
    return true;
  }



  double KinoAstar::computeShotTraj(Eigen::Vector3d &state1, Eigen::Vector3d &state2,
                                    std::vector<Eigen::Vector3d> &path_list,
                                    double& len){
    namespace ob = ompl::base;
    namespace og = ompl::geometric;
    ob::ScopedState<> from(shotptr), to(shotptr), s(shotptr);
    from[0] = state1[0]; from[1] = state1[1]; from[2] = state1[2];
    to[0] = state2[0]; to[1] = state2[1]; to[2] = state2[2];
    std::vector<double> reals;
    len = shotptr->distance(from(), to());
    double sum_T = len/max_vel_;    

    for (double l = 0.0; l <=len; l += checkl)
    {
      shotptr->interpolate(from(), to(), l/len, s());
      reals = s.reals();
      path_list.push_back(Eigen::Vector3d(reals[0], reals[1], reals[2]));        
    }
  
    return sum_T;
  }



  // to retrieve the path to the correct order
  void KinoAstar::retrievePath(PathNodePtr end_node)
  {
    PathNodePtr cur_node = end_node;
    path_nodes_.push_back(cur_node);

    while (cur_node->parent != NULL)
    {
      cur_node = cur_node->parent;
      path_nodes_.push_back(cur_node);
    }

    reverse(path_nodes_.begin(), path_nodes_.end());

    last_path_pos_temp_.clear();
    last_path_pos_temp_.resize(path_nodes_.size());
    for(int i = 0; i < last_path_pos_temp_.size(); i++)
    {
      last_path_pos_temp_[i] = path_nodes_[i]->state.head(2);
    }
  }

  void KinoAstar::reset()
  {
    expanded_nodes_.clear();
    path_nodes_.clear();

    std::priority_queue<PathNodePtr, std::vector<PathNodePtr>, NodeComparator> empty_queue;
    open_set_.swap(empty_queue);

    for (int i = 0; i < use_node_num_; i++)
    {
      PathNodePtr node = path_node_pool_[i];
      node->parent = NULL;
      node->node_state = NOT_EXPAND;
    }

    use_node_num_ = 0;
    iter_num_ = 0;
    is_shot_succ_ = false;
  }

  void KinoAstar::findNearestNode(Eigen::Vector2d& start_pos, bool first_search)
  {
    if(!first_search)
    {
      last_path_pos_.clear();
      last_path_pos_.resize(last_path_pos_temp_.size());
      for(int i = 0; i < last_path_pos_temp_.size(); i++)
      {
        last_path_pos_[i] = last_path_pos_temp_[i];
      }

      double min_distance = 10000.0;
      nearest_idx_ = 0;
      for(int i = 0; i < last_path_pos_.size(); i++)
      {
        double distance = (last_path_pos_[i] - start_pos).norm();
        if(distance < min_distance)
        {
          min_distance = distance;
          nearest_idx_ = i;
          nearest_init_distance_ = distance;
        }
      }      
    }
    else
    {
      last_path_pos_.clear();
    }
  }
  // std::vector<Eigen::Vector3d> KinoAstar::getSampleTraj(){
  //   return SampleTraj;
  // }
  /*hzchzc px py yaw*/
  Eigen::Vector3d KinoAstar::evaluatePos(double t){
    t = std::min<double>(std::max<double>(0,t),totalTrajTime);
    double startvel = fabs(start_state_[3]);
    double endvel = fabs(end_state_[3]);
    int index = -1;
    double tmpT = 0;
    double CutTime;
    //locate the local traj
    for(int i = 0;i<shot_timeList.size();i++){
      tmpT+=shot_timeList[i];
      if(tmpT>=t) {
        index = i; 
        CutTime = t-tmpT+shot_timeList[i];
        break;
        }
    }

    double initv = non_siguav,finv = non_siguav;
    if(index==0) {initv  = startvel;}
    if(index==shot_lengthList.size() - 1) finv = endvel;

    double localtime = shot_timeList[index];
    double locallength = shot_lengthList[index];
    int front = shotindex[index]; int back =  shotindex[index+1];
    std::vector<Eigen::Vector3d> localTraj;localTraj.assign(SampleTraj.begin()+front,SampleTraj.begin()+back+1);
    //find the nearest point
    double arclength = evaluateLength(CutTime,locallength,localtime,initv,finv);
    double tmparc = 0;
    for(int i = 0; i < localTraj.size()-1;i++){
      tmparc += (localTraj[i+1]-localTraj[i]).head(2).norm();
      if(tmparc>=arclength){
        double l1 = tmparc-arclength;
        double l = (localTraj[i+1]-localTraj[i]).head(2).norm();
        double l2 = l-l1;//l2
        Eigen::Vector3d state = l1/l*localTraj[i]+l2/l*localTraj[i+1];
        if(fabs(localTraj[i+1][2]-localTraj[i][2])>=M_PI){   
          double normalize_yaw;
          if(localTraj[i+1][2]<=0){
            normalize_yaw = l1/l*localTraj[i][2]+l2/l*(localTraj[i+1][2]+2*M_PI);
          }
          else if(localTraj[i][2]<=0){
            normalize_yaw = l1/l*(localTraj[i][2]+2*M_PI)+l2/l*localTraj[i+1][2];
          }
          state[2] = normalize_yaw;
        }
        return state;
      }
    }
    return localTraj.back();
  }
  
  void KinoAstar::getKinoNode(plan_utils::KinoTrajData &flat_trajs)
  {
    double truncate_len = 30.0;
    bool exceed_len = false;

    flat_trajs.clear();
    std::vector<Eigen::Vector3d> roughSampleList;
    double startvel = fabs(start_state_[3]);
    double endvel = fabs(end_state_[3]);
    PathNodePtr node = path_nodes_.back();
    std::vector<Eigen::Vector3d> traj_pts;  // 3, N
    std::vector<double> thetas;
    Eigen::Vector4d x0, xt;
    Vector2d ut, u0;
    while(node->parent != NULL){
      for (int k = check_num_; k >0; k--)
      {
        Eigen::Vector3d state;
        double tmparc = node->input[1] * double(k) / double(check_num_);
        Eigen::Vector2d tmpctrl; tmpctrl << node->input[0],tmparc;
        stateTransit(node->parent->state, state, tmpctrl);
        state[2] = normalize_angle(state[2]);
        roughSampleList.push_back(state);

      }
      node = node->parent;
    } 
    start_state_[2] = normalize_angle(start_state_[2]);
    roughSampleList.push_back(start_state_.head(3));
    reverse(roughSampleList.begin(),roughSampleList.end());

    if(is_shot_succ_){
      ompl::base::ScopedState<> from(shotptr), to(shotptr), s(shotptr);
      Eigen::Vector3d state1,state2;
      state1 = roughSampleList.back();
      state2 = end_state_.head(3);
      from[0] = state1[0]; from[1] = state1[1]; from[2] = state1[2];
      to[0] = state2[0]; to[1] = state2[1]; to[2] = state2[2];
      double shotLength = shotptr->distance(from(), to());
      std::vector<double> reals;
      for(double l = checkl; l < shotLength; l += checkl){
        shotptr->interpolate(from(), to(), l/shotLength, s());
        reals = s.reals();
        roughSampleList.push_back(Eigen::Vector3d(reals[0], reals[1], normalize_angle(reals[2])));        
      }
      end_state_[2] = normalize_angle(end_state_[2]);
      roughSampleList.push_back(end_state_.head(3));
    }
    //truncate the init trajectory
    double tmp_len = 0;
    int truncate_idx = 0;
    for(truncate_idx = 0;truncate_idx <roughSampleList.size()-1;truncate_idx++){  
      tmp_len += (roughSampleList[truncate_idx+1]-roughSampleList[truncate_idx]).norm();
      // if(tmp_len>truncate_len){
      //   break;
      // }
    }
    roughSampleList.assign(roughSampleList.begin(),roughSampleList.begin()+truncate_idx+1);
    SampleTraj = roughSampleList;
    /*divide the whole shot traj into different segments*/   
    shot_lengthList.clear();
    shot_timeList.clear();
    shotindex.clear();
    shot_SList.clear(); 
    double tmpl = 0;
    bool ifnewtraj = false;
    int lastS = (SampleTraj[1]-SampleTraj[0]).head(2).dot(Eigen::Vector2d(cos(SampleTraj[0][2]),sin(SampleTraj[0][2])))>=0?1:-1;
    //hzchzc attention please!!! max_v must = min_v  max_acc must = min_acc
    shotindex.push_back(0);
    for(int i = 0; i<SampleTraj.size()-1; i++){
      Eigen::Vector3d state1 = SampleTraj[i];
      Eigen::Vector3d state2 = SampleTraj[i+1];
      int curS = (state2-state1).head(2).dot(Eigen::Vector2d(cos(state1[2]),sin(state1[2]))) >=0 ? 1:-1;
      if(curS*lastS >= 0){
        tmpl += (state2-state1).head(2).norm();
      }
      else{  
        shotindex.push_back(i);
        shot_SList.push_back(lastS);
        shot_lengthList.push_back(tmpl);
        shot_timeList.push_back(evaluateDuration(tmpl,non_siguav,non_siguav));

        tmpl = (state2-state1).head(2).norm();
      }       
      lastS = curS;
    }
    shot_SList.push_back(lastS);
    shot_lengthList.push_back(tmpl);
    shot_timeList.push_back(evaluateDuration(tmpl,non_siguav,non_siguav));
    shotindex.push_back(SampleTraj.size()-1);
    if(shot_timeList.size()>=2){
      shot_timeList[0] = evaluateDuration(shot_lengthList[0],startvel,non_siguav);
      shot_timeList[shot_timeList.size()-1] = evaluateDuration(shot_lengthList.back(),non_siguav,endvel);
    }
    else{
      shot_timeList[0] = evaluateDuration(shot_lengthList[0],startvel,endvel);
    }
    /*extract flat traj  
    the flat traj include the end point but not the first point*/
    for(int i=0;i<shot_lengthList.size();i++){
      double initv = non_siguav,finv = non_siguav;
      Eigen::Vector2d Initctrlinput,Finctrlinput;
      Initctrlinput<<0,0;Finctrlinput<<0,0;
      if(i==0) {initv  = startvel; Initctrlinput = start_ctrl_;}
      if(i==shot_lengthList.size() - 1) finv = endvel;

      double locallength = shot_lengthList[i];
      int sig = shot_SList[i];
      std::vector<Eigen::Vector3d> localTraj;localTraj.assign(SampleTraj.begin()+shotindex[i],SampleTraj.begin()+shotindex[i+1]+1);
      traj_pts.clear();
      thetas.clear();        
      double samplet;
      double tmparc = 0;
      int index = 0;
      double sampletime = 0.1;
      if(shot_timeList[i]<=sampletime){
        sampletime = shot_timeList[i] / 2.0;
      }
      for(samplet = sampletime; samplet<shot_timeList[i]; samplet+=sampletime){
        double arc = evaluateLength(samplet,locallength,shot_timeList[i], initv, finv);
        //find the nearest point
        for(int k = index; k<localTraj.size()-1 ;k++)
        {
          tmparc+= (localTraj[k+1]-localTraj[k]).head(2).norm();
          if(tmparc>=arc){
            index = k;
            double l1 = tmparc-arc;
            double l = (localTraj[k+1]-localTraj[k]).head(2).norm();
            double l2 = l-l1;//l2
            double px = (l1/l*localTraj[k]+l2/l*localTraj[k+1])[0];
            double py = (l1/l*localTraj[k]+l2/l*localTraj[k+1])[1];
            double yaw= (l1/l*localTraj[k]+l2/l*localTraj[k+1])[2];
            if(fabs(localTraj[k+1][2]-localTraj[k][2])>=M_PI){   
              double normalize_yaw;
              if(localTraj[k+1][2]<=0){
                normalize_yaw = l1/l*localTraj[k][2]+l2/l*(localTraj[k+1][2]+2*M_PI);
              }
              else if(localTraj[k][2]<=0){
                normalize_yaw = l1/l*(localTraj[k][2]+2*M_PI)+l2/l*localTraj[k+1][2];
              }
              yaw = normalize_yaw;
            }
            traj_pts.push_back(Eigen::Vector3d(px,py,sampletime));
            thetas.push_back(yaw);
            tmparc -=(localTraj[k+1]-localTraj[k]).head(2).norm();
            break;
          }
        }      
      }
      traj_pts.push_back(Eigen::Vector3d(localTraj.back()[0],localTraj.back()[1],shot_timeList[i]-(samplet-sampletime)));
      thetas.push_back(localTraj.back()[2]);
      plan_utils::FlatTrajData flat_traj;
      Eigen::MatrixXd startS;
      Eigen::MatrixXd endS;
      getFlatState(Eigen::Vector4d(localTraj.front()[0],localTraj.front()[1],localTraj.front()[2],initv),Initctrlinput,startS,sig);
      getFlatState(Eigen::Vector4d(localTraj.back()[0],localTraj.back()[1],localTraj.back()[2],finv),Finctrlinput,endS,sig);
      flat_traj.traj_pts = traj_pts;
      flat_traj.thetas = thetas;
      flat_traj.start_state = startS;
      flat_traj.final_state = endS;
      flat_traj.singul = sig;
      flat_trajs.push_back(flat_traj);
    }
    totalTrajTime = 0.0;
    for(const auto dt : shot_timeList){
       totalTrajTime += dt; 
    }
  }

  double KinoAstar::evaluateDuration(double length, double startV, double endV){
   double critical_len; //the critical length of two-order optimal control, acc is the input
    if(startV>max_vel_||endV>max_vel_){
      ROS_ERROR("kinoAstar:evaluateDuration:start or end vel is larger that the limit!");
    }
    double startv2 = pow(startV,2);
    double endv2 = pow(endV,2);
    double maxv2 = pow(max_vel_,2);
    critical_len = (maxv2-startv2)/(2*max_acc_)+(maxv2-endv2)/(2*max_acc_);
    if(length>=critical_len){
      return (max_vel_-startV)/max_acc_+(max_vel_-endV)/max_acc_+(length-critical_len)/max_vel_;
    }
    else{
      double tmpv = sqrt(0.5*(startv2+endv2+2*max_acc_*length));
      return (tmpv-startV)/max_acc_ + (tmpv-endV)/max_acc_;
    }

  }

  double KinoAstar::evaluateLength(double curt,double locallength,double localtime,double startV, double endV){
    double critical_len; //the critical length of two-order optimal control, acc is the input
    if(startV>max_vel_||endV>max_vel_){
      ROS_ERROR("kinoAstar:evaluateLength:start or end vel is larger that the limit!");
    }
    double startv2 = pow(startV,2);
    double endv2 = pow(endV,2);
    double maxv2 = pow(max_vel_,2);
    critical_len = (maxv2-startv2)/(2*max_acc_)+(maxv2-endv2)/(2*max_acc_);
    if(locallength>=critical_len){
      double t1 = (max_vel_-startV)/max_acc_;
      double t2 = t1+(locallength-critical_len)/max_vel_;
      if(curt<=t1){
        return startV*curt + 0.5*max_acc_*pow(curt,2);
      }
      else if(curt<=t2){
        return startV*t1 + 0.5*max_acc_*pow(t1,2)+(curt-t1)*max_vel_;
      }
      else{
        return startV*t1 + 0.5*max_acc_*pow(t1,2) + (t2-t1)*max_vel_ + max_vel_*(curt-t2)-0.5*max_acc_*pow(curt-t2,2);
      }
    }
    else{
      double tmpv = sqrt(0.5*(startv2+endv2+2*max_acc_*locallength));
      double tmpt = (tmpv-startV)/max_acc_;
      if(curt<=tmpt){
        return startV*curt+0.5*max_acc_*pow(curt,2);
      }
      else{
        return startV*tmpt+0.5*max_acc_*pow(tmpt,2) + tmpv*(curt-tmpt)-0.5*max_acc_*pow(curt-tmpt,2);
      }
    }
  }

  const double kPi = acos(-1.0);
  double KinoAstar::normalize_angle(const double& theta)
  {
    double theta_tmp = theta;
    theta_tmp -= (theta >= kPi) * 2 * kPi;
    theta_tmp += (theta < -kPi) * 2 * kPi;
    return theta_tmp;
  }

  int KinoAstar::yawToIndex(double& yaw)
  {
    yaw = normalize_angle(yaw);
    int idx = floor((yaw - yaw_origin_) * inv_yaw_resolution_);
    return idx;
  }

  void KinoAstar::getFlatState(Eigen::Vector4d state, Eigen::Vector2d control_input,
                                  Eigen::MatrixXd &flat_state, int singul)
  {

    flat_state.resize(2, 3);

    double angle = state(2);
    double vel   = state(3); // vel > 0 

    Eigen::Matrix2d init_R;
    init_R << cos(angle),  -sin(angle),
              sin(angle),   cos(angle);

    // if (abs(vel) <= non_siguav){
    //   vel = singul * non_siguav;
    // }
    // else{
    //   vel = singul * vel;
    // }
    
    flat_state << state.head(2), init_R*Eigen::Vector2d(vel, 0.0), 
                  init_R*Eigen::Vector2d(control_input(1), std::tan(control_input(0)) / car_wheelbase_ * std::pow(vel, 2));

  }

}