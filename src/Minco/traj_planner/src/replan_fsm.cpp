#include <plan_manage/replan_fsm.h>
#include <chrono>

std::vector<double> init_x, init_y, init_yaw;
std::vector<double> target_x, target_y, target_yaw;
// int aadaas;

int initcount;

void ReplanFSM::init(ros::NodeHandle &nh)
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

    nh_.getParam("/cars_num", cars_num_);

    if (nh_.getParam("/target_x", target_x) && !target_x.empty()) {
        nh_.getParam("/target_y", target_y);
        nh_.getParam("/target_yaw", target_yaw);
        target_x_ = target_x[car_id_];
        target_y_ = target_y[car_id_];
        target_yaw_ = target_yaw[car_id_];
        ROS_INFO("Loaded target from array format: (%.2f, %.2f, %.2f)", target_x_, target_y_, target_yaw_);
    } else {
        std::string param_name_x = "/target_x_" + std::to_string(car_id_);
        std::string param_name_y = "/target_y_" + std::to_string(car_id_);
        std::string param_name_yaw = "/target_yaw_" + std::to_string(car_id_);

        if (nh_.getParam(param_name_x, target_x_) &&
            nh_.getParam(param_name_y, target_y_) &&
            nh_.getParam(param_name_yaw, target_yaw_)) {
            ROS_INFO("Loaded target from individual parameters: (%.2f, %.2f, %.2f)", target_x_, target_y_, target_yaw_);
        } else {
            ROS_ERROR("Failed to load target position for car %d!", car_id_);
        }
    }
    // nh.param("fsm/target_x", target_x_, target_x_);
    // nh.param("fsm/target_y", target_y_, target_y_);
    // nh.param("fsm/target_yaw", target_yaw_, target_yaw_);
    exec_state_ = ReplanFSM::FSM_EXEC_STATE::INIT;
    have_target_ = false;
    have_odom_=false;

    nh_.getParam("/car_d_cr", car_d_cr_);
    nh_.param("/planning/time_budget", time_budget_, 1.5);
    // nh_.param("vehicle/car_id", car_id_, 0);
    // nh_.param("fsm/target_x", target_x_, 0.0);
    // nh_.param("fsm/target_y", target_y_, 0.0);
    // nh_.param("fsm/target_yaw", target_yaw_, 0.0);

    mapping_ptr_.reset(new MappingProcess);
    mapping_ptr_->init(nh);

    planner_ptr_.reset(new TrajPlanner);
    planner_ptr_->setMap(mapping_ptr_);
    planner_ptr_->init(nh);

    if (!planner_ptr_) {
        ROS_ERROR("planner_ptr_ is NULL!");
        return;
    }
    if (!mapping_ptr_) {
        ROS_ERROR("mapping_ptr_ is NULL!");
        return;
    }
    // planner_ptr_->Init(minco_config_path, car_id);

    odom_topic_ = "/car_" + std::to_string(car_id_) + "/odometry";
    ROS_INFO("Subscribing to odometry topic: %s", odom_topic_.c_str());

    odom_sub_    = nh_.subscribe(odom_topic_, 100, &ReplanFSM::OdomCallback, this);
    parking_sub_ = nh_.subscribe("/move_base_simple/goal", 1, &ReplanFSM::ParkingCallback, this);
   
    exec_timer_ = nh_.createTimer(ros::Duration(0.02), &ReplanFSM::execFSMCallback, this);
}

void ReplanFSM::autoTriggerCallback(const ros::TimerEvent& e) {
    geometry_msgs::PoseStamped dummy_msg;
    dummy_msg.header.stamp = ros::Time::now();
    dummy_msg.header.frame_id = "map";
    dummy_msg.pose.position.x = target_x_;
    dummy_msg.pose.position.y = target_y_;
    dummy_msg.pose.orientation.w = 1.0; 

    ParkingCallback(dummy_msg);
}

void ReplanFSM::OdomCallback(const nav_msgs::Odometry& msg)
{
    Eigen::Vector3d center_pos(msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z);
    Eigen::Vector3d pos2center(-car_d_cr_, 0, 0);

    Eigen::Quaterniond quaternion(msg.pose.pose.orientation.w, msg.pose.pose.orientation.x, 
                                  msg.pose.pose.orientation.y, msg.pose.pose.orientation.z);
    Eigen::Matrix3d R = quaternion.toRotationMatrix();
    Eigen::Vector3d pos = center_pos /*+ R * pos2center*/;

    cur_pos_ = pos.head(2);
    cur_vel_ = msg.twist.twist.linear.x;
    cur_yaw_ = tf::getYaw(msg.pose.pose.orientation);

    static tf::TransformBroadcaster br;
    tf::Transform transform;
    transform.setOrigin(tf::Vector3(cur_pos_(0), cur_pos_(1), 0.0));
    tf::Quaternion q;
    q.setRPY(0, 0, cur_yaw_);
    transform.setRotation(q);
    br.sendTransform(tf::StampedTransform(transform, msg.header.stamp, "map", "car_"+to_string(car_id_)+"_pos"));
    have_odom_=true;
}

void ReplanFSM::ParkingCallback(const geometry_msgs::PoseStamped &msg)
{
    std::cout << "Triggered parking mode!" << std::endl;
    // end_pt_ << msg.pose.position.x, msg.pose.position.y, 
    //            tf::getYaw(msg.pose.orientation), 1.0e-2;
    end_pt_ << target_x_, target_y_, 
               target_yaw_, 1.0e-2;
    std::cout<<"end_pt: "<<end_pt_.transpose()<<std::endl;
    
    have_target_ = true;
}

void ReplanFSM::execFSMCallback(const ros::TimerEvent &e)
{
    // try{
    // if (!nh_.ok()) {
    // ROS_ERROR("NodeHandle is not OK");
    // return; 
    // }
    if (!planner_ptr_) {
        ROS_ERROR("execFSMCallback detected planner_ptr_ is NULL!");
        return;
    }
    if (!mapping_ptr_) {
        ROS_ERROR("execFSMCallback detected planner_ptr_ is NULL!");
        return;
    }

    exec_timer_.stop();
    static int fsm_num = 0;
    fsm_num++;
    if (fsm_num == 50)
    {
    //   printFSMExecState();
    //   if (!have_odom_)
    //     cout << "no odom." << endl;
        // std::cout<<"initcount"<<initcount<<std::endl;
      if (!have_target_ && initcount == cars_num_ ){
        ros::Duration(3.0).sleep();
        cout << "wait for goal or trigger." << endl;
        initcount = 0;
      }
      fsm_num = 0;
    }

    switch (exec_state_)
    {
        case INIT:
        {
            if(!have_odom_)
            {
                goto force_return;
                // return;
            }

            changeFSMExecState(WAIT_TARGET, "FSM");
            break;
        }

        case WAIT_TARGET:
        {
            if(!have_target_ /*|| !have_trigger_*/){
                goto force_return;}

            else
            {
                changeFSMExecState(SEQUENTIAL_START, "FSM");
            }
            break;
        }

        case SEQUENTIAL_START:
        {
            // Eigen::Vector4d init_state;
            init_state_ << cur_pos_, cur_yaw_, cur_vel_;

            double start_time = ros::Time::now().toSec() + time_budget_;
            start_world_time_ = start_time;
            
            ros::Time t1 = ros::Time::now();
            planner_ptr_->setInitStateAndInput(init_state_, start_time);
            planner_ptr_->setParkingEnd(end_pt_);
            planner_ptr_->getKinoPath(end_pt_, true);
            planner_ptr_->displayPolyH(planner_ptr_->display_hPolys());
            planner_ptr_->displayKinoPath(planner_ptr_->display_kino_path());
            planner_ptr_->RunMINCOParking();
            // planner_ptr_->broadcastTraj2SwarmBridge();
            ros::Time t2 = ros::Time::now();
            double time_spent_in_planning = (t2 - t1).toSec();
            if(time_budget_ > time_spent_in_planning)
            {
                ros::Duration(time_budget_ - time_spent_in_planning).sleep();
            }
            else
            {
                ROS_ERROR("Out of time budget!");
            }
            // planner_ptr_->publishTraj2Controller();
            planner_ptr_->publishTraj2Simulator();
            
            planner_ptr_->displayMincoTraj(planner_ptr_->trajectory());

            changeFSMExecState(EXEC_TRAJ, "FSM");

            break;
        }

        // case GEN_NEW_TRAJ:
        // {
            
        // }

        case REPLAN_TRAJ:
        {
            break;
            // goto force_return;
        }

        case EXEC_TRAJ:
        {
            ros::Time t_now = ros::Time::now();
            
            // reach end
            if((cur_pos_ - end_pt_.head(2)).norm() < 0.5 && abs(cur_yaw_ - end_pt_(2) < 0.15 && abs(cur_vel_) < 0.2))
            {
                changeFSMExecState(WAIT_TARGET, "FSM");
                have_target_ = false;
                goto force_return;
            }

            break;
        }
    }

    force_return:;
    exec_timer_.start();
    // }catch (const std::exception& ex) {
    //     ROS_ERROR("Exception in execFSMCallback: %s", ex.what());
    // } catch (...) {
    //     ROS_ERROR("Unknown exception in execFSMCallback");
    // }
    
}

void ReplanFSM::changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call)
{

    static string state_str[8] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP", "SEQUENTIAL_START"};
    int pre_s = int(exec_state_);
    exec_state_ = new_state;
    cout << "[" + pos_call + "]: from " + state_str[pre_s] + " to " + state_str[int(new_state)] << endl;
    initcount++;    
}
