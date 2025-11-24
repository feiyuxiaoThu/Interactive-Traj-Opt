#include "plan_manage/traj_optimizer.h"
// using namespace std;

// countnum = 0;
static int countnum = 0;

namespace plan_manage
{
  /* main planning API */
  bool PolyTrajOptimizer::OptimizeTrajectory(
      const std::vector<Eigen::MatrixXd> &iniStates, const std::vector<Eigen::MatrixXd> &finStates,
      std::vector<Eigen::MatrixXd> &initInnerPts, const Eigen::VectorXd &initTs,
      std::vector<std::vector<Eigen::MatrixXd>> &hPoly_container,std::vector<int> singuls,double now, double help_eps)
  {
    trajnum = initInnerPts.size();
    epis = help_eps;
    cfgHs_container = hPoly_container;
    iniState_container = iniStates;
    finState_container = finStates;
    singul_container = singuls;
    variable_num_ = 0;
    jerkOpt_container.clear();
    jerkOpt_container_debug.clear();
    piece_num_container.clear();
    jerkOpt_container.resize(cars_num_);
    jerkOpt_container_debug.resize(cars_num_);
    piece_num_container.resize(cars_num_);
    double final_cost;

    cout <<"initInnerPts[0] :" <<initInnerPts[0] << endl;

    if(initTs.size()!=trajnum){
      ROS_ERROR("initTs.size()!=trajnum");
      return false;
    }

    // for each vehicle, there is only one trajectory, we don't account for the multi-segment cases
    cur_iter_num_ = 0;
    if_all_received_ = false;
    cout << "car_id_: " << car_id_ << endl;
    vec_OptimizeVariables_[car_id_]->car_id = car_id_;
    vec_OptimizeVariables_[car_id_]->iter_num = cur_iter_num_;
    vec_OptimizeVariables_[car_id_]->start_state = iniStates[0];
    vec_OptimizeVariables_[car_id_]->final_state = finStates[0];
    vec_OptimizeVariables_[car_id_]->inner_points = initInnerPts[0];
    vec_OptimizeVariables_[car_id_]->durations = initTs;

    // spinner.start();
    publishTrajVariables();
    while(ros::ok()) // this vehicle will keep waiting for the variables from other vehicles
    {
      if(countnum == cars_num_-1){
        // ros::Duration(0.5).sleep();
        ros::spinOnce();
        // cars_num_=cars_num_-1;
      }
      else{
          // publishTrajVariables();
          std::cout<<"inwhile"<<car_id_<<" "<<countnum<<std::endl;
          countnum++;
        ros::spin();
      }
              // ros::spinOnce();
      if(!if_all_received_)
      {
        // publishTrajVariables();
        // ros::Duration(0.5).sleep();
      }
      else
      {
        // if(car_id_ == 0)
        std::cout << "received all messages!!!!!!!!!!!!" << std::endl;
        break;
      }
      std::cout<<"inwhile"<<car_id_<<"countnum"<<countnum <<std::endl;
    }
    if(car_id_ != 0){
      std::cout<<"is car_"<<car_id_<<" not car_0"<<std::endl;
      // while(true){
      //   publishTrajVariables();
      // };
      // return false;
    }else{
      std::cout<<"is car_"<<car_id_<<std::endl;
    }


    // all received variables are equipped in the vector
    for(int id = 0; id < cars_num_; id++)
    {
      if(id == car_id_)
        continue;
      
      vec_OptimizeVariables_[id]->car_id = id;
      vec_OptimizeVariables_[id]->iter_num = 0;
      vec_OptimizeVariables_[id]->start_state = rec_OptimizeVariables_[id][id]->start_state;
      vec_OptimizeVariables_[id]->final_state = rec_OptimizeVariables_[id][id]->final_state;
      vec_OptimizeVariables_[id]->inner_points = rec_OptimizeVariables_[id][id]->inner_points;
      vec_OptimizeVariables_[id]->durations = rec_OptimizeVariables_[id][id]->durations;
    }

    std::vector<Eigen::VectorXd> init_Ts_all_vehicles;
    init_Ts_all_vehicles.resize(cars_num_);
    for(int i = 0; i < cars_num_; i++){
      Eigen::MatrixXd init_inner_pts = vec_OptimizeVariables_[i]->inner_points;
      Eigen::MatrixXd startState = vec_OptimizeVariables_[i]->start_state;
      Eigen::MatrixXd finalState = vec_OptimizeVariables_[i]->final_state;
      int piece_num = init_inner_pts.cols() + 1;
      piece_num_container[i] = piece_num;   
      init_Ts_all_vehicles[i].resize(piece_num);   
      init_Ts_all_vehicles[i].setConstant(vec_OptimizeVariables_[i]->durations.sum() / piece_num);      // There is an Eigen::VectorXd, which is the time duration of each piece in the trajectory

      cout << "car" << i << " piece num: " << piece_num << endl;
      //check
      if(init_inner_pts.cols()==0){
        ROS_ERROR("There is only a piece?");
        return false;
      }

      if(piece_num != init_Ts_all_vehicles[i].size())
        ROS_ERROR("piece num cannot correspond!");

      /*----------------configure the corridors(out of the for loop)----------------*/
      if(cfgHs_container[i].size()!=(piece_num - 2) * (traj_resolution_ + 1) + 2 * (destraj_resolution_ + 1)){
        std::cout<<"cfgHs size: "<<cfgHs_container[i].size()<<std::endl;
        ROS_ERROR("cfgHs size error!");
        return false;
      }
      for (int k = 0; k < (piece_num - 2) * (traj_resolution_ + 1) + 2 * (destraj_resolution_ + 1); k++)
      {
        cfgHs_container[i][k].topRows<2>().colwise().normalize(); // norm vector outside
      }

      jerkOpt_container[i].reset(startState, finalState, piece_num);
      jerkOpt_container_debug[i].reset(startState, finalState, piece_num);
      variable_num_ += 2 * (piece_num - 1);

      Eigen::VectorXd init_T_vec(piece_num);
      init_T_vec = init_Ts_all_vehicles[i];
      // init_T_vec.setConstant(init_T_all_vehicles[i] / piece_num);
      jerkOpt_container[i].generate(init_inner_pts, init_T_vec);
      variable_num_ += piece_num;
    }  
    // variable_num_ += cars_num_;
    
    cout << "Variable num: " << variable_num_ << endl;

    calculateCrossingPoint();
    // ros::Time t0 = ros::Time::now();
    auto t0 = std::chrono::high_resolution_clock::now();
    int restart_nums = 0, rebound_times = 0;
    bool flag_force_return, flag_still_occ, flag_success;
    Eigen::VectorXd x;
    x.resize(variable_num_);
    int offset = 0;
    for(int i = 0; i < cars_num_; i++){
      memcpy(x.data() + offset, vec_OptimizeVariables_[i]->inner_points.data(), vec_OptimizeVariables_[i]->inner_points.size() * sizeof(x[0]));
      offset += vec_OptimizeVariables_[i]->inner_points.size();
    }
    for(int i = 0; i < cars_num_; i++)
    {
      Eigen::Map<Eigen::VectorXd> Vt(x.data()+offset, init_Ts_all_vehicles[i].size());
      RealT2VirtualT(init_Ts_all_vehicles[i], Vt);
      offset += init_Ts_all_vehicles[i].size();      
    }


    lbfgs::lbfgs_parameter_t lbfgs_params;
    lbfgs_params.mem_size = 64;//128
    lbfgs_params.past = 3; //3 
    lbfgs_params.g_epsilon = 0.0;
    // lbfgs_params.max_linesearch = 200;
    lbfgs_params.min_step = 1.0e-16;
    lbfgs_params.delta = 1.0e-5;
    lbfgs_params.max_iterations = 1000;

    t_now_ = now;

    cur_iter_num_++;
    if_all_received_ = false;
    fill(if_received_vec_.begin(), if_received_vec_.end(), false);

    /* ---------- prepare ---------- */
    iter_num_ = 0;
    // flag_force_return = false;
    force_stop_type_ = DONT_STOP;
    flag_still_occ = false;
    flag_success = false;
    /* ---------- optimize ---------- */
    auto t1 = std::chrono::high_resolution_clock::now();
    std::cout<<"begin to optimize!\n";

    /* Stage 1 optimization: focus on smoothness and topology */
    wei_surround_ = wei_surround_stage1_;
    wei_topo_ = wei_topo_stage1_;
    int result = lbfgs::lbfgs_optimize(
        x,
        final_cost,
        PolyTrajOptimizer::costFunctionCallback,
        NULL,
        PolyTrajOptimizer::earlyExitCallback,
        this,
        lbfgs_params);

    /* Stage 2 optimization: refine with higher weights for constraints */
    wei_surround_ = wei_surround_stage2_;
    wei_topo_ = wei_topo_stage2_;
    result = lbfgs::lbfgs_optimize(
        x,
        final_cost,
        PolyTrajOptimizer::costFunctionCallback2,
        NULL,
        PolyTrajOptimizer::earlyExitCallback2,
        this,
        lbfgs_params);


    auto t2 = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double, std::milli> time_ms = t2 - t1;
    std::chrono::duration<double, std::milli> total_time_ms = t2 - t0;
    visualizeTheGradualPath(); 
    /* ---------- get result and check collision ---------- */
    if (result == lbfgs::LBFGS_CONVERGENCE ||
        result == lbfgs::LBFGS_CANCELED ||
        result == lbfgs::LBFGS_STOP||result == lbfgs::LBFGSERR_MAXIMUMITERATION)
    {
      flag_force_return = false;
      flag_success = true;
      printf("\033[32miter=%d,time(ms)=%5.3f,total_t(ms)=%5.3f,cost=%5.3f\n\033[0m", iter_num_, time_ms.count(), total_time_ms.count(), final_cost);

    } 
    else if (result == lbfgs::LBFGSERR_MAXIMUMLINESEARCH){
      printf("\033[32miter=%d,time(ms)=%5.3f,total_t(ms)=%5.3f,cost=%5.3f\n\033[0m", iter_num_, time_ms.count(), total_time_ms.count(), final_cost);
      ROS_WARN("Lbfgs: The line-search routine reaches the maximum number of evaluations.");
      flag_force_return = false;
      flag_success = true;
    }
    else
    {
      printf("\033[31m[PolyTrajOptimizer]iter=%d,time(ms)=%5.3f, error.\n\033[0m", iter_num_, time_ms.count());
      ROS_WARN("Solver error. Return = %d, %s. Skip this planning.", result, lbfgs::lbfgs_strerror(result));
    }

    return flag_success;
  }

  /* callbacks by the L-BFGS optimizer */
  double PolyTrajOptimizer::costFunctionCallback(void *func_data, const Eigen::VectorXd &x, Eigen::VectorXd &grad)
  { 
    double total_smcost = 0.0, total_timecost = 0.0, penalty_cost = 0.0;
    PolyTrajOptimizer *opt = reinterpret_cast<PolyTrajOptimizer *>(func_data);
    int offset = 0;

    std::vector<Eigen::Map<const Eigen::MatrixXd>> P_container;
    std::vector<Eigen::Map<Eigen::MatrixXd>> gradP_container;
    std::vector<Eigen::Map<const Eigen::VectorXd>> arrayt_container;    
    std::vector<Eigen::Map<Eigen::VectorXd>> arraygradt_container; 
    std::vector<Eigen::VectorXd> arraygradT_container;
    std::vector<Eigen::VectorXd> arrayT_container;
    // std::vector<double> trajtimes; trajtimes.push_back(0.0);

    for(int id = 0; id < opt->cars_num_; id++){
      Eigen::Map<const Eigen::MatrixXd> P(x.data()+offset, 2, opt->piece_num_container[id] - 1);
      Eigen::Map<Eigen::MatrixXd> gradP(grad.data()+offset, 2, opt->piece_num_container[id] - 1);
      offset += 2 * (opt->piece_num_container[id] - 1);
      gradP.setZero();
      P_container.push_back(P);
      gradP_container.push_back(gradP);
    }
    for(int id = 0; id < opt->cars_num_; id++)
    {
      Eigen::Map<const Eigen::VectorXd> t(x.data()+offset, opt->piece_num_container[id]);
      Eigen::Map<Eigen::VectorXd> gradt(grad.data()+offset, opt->piece_num_container[id]);
      Eigen::VectorXd T(opt->piece_num_container[id]);
      opt->VirtualT2RealT(t, T); 
      offset += opt->piece_num_container[id];
      arrayt_container.push_back(t);
      arraygradt_container.push_back(gradt);  
      
      Eigen::VectorXd arraygradT(opt->piece_num_container[id]);
      Eigen::VectorXd arrayT(opt->piece_num_container[id]);
      arrayT = T;
      arraygradT.setZero();
      arrayT_container.push_back(arrayT);
      arraygradT_container.push_back(arraygradT);   
    }

    for(int id = 0; id < opt->cars_num_; id++)
    {
      // if(T[id] > 500.0 || T[id] < 0.1)
      if(arrayT_container[id].sum() > 500.0 || arrayT_container[id].sum() < 0.1)
      {
        gradP_container[id].setZero();
        // gradt(id) = 0;
        arraygradt_container[id].setZero();
        return 9999999999999.0;
      }
    }
    double smoothness_cost, time_of_cost, collision_penalty, dynamic_penalty, feasibility_penalty, topology_penalty, uniform_penalty;

    // double smoo_cost = 0;
    Eigen::VectorXd smoo_cost;
    smoo_cost.resize(opt->cars_num_);
    smoo_cost.setZero();

    int cur_car_id = opt->car_id_;
    Eigen::VectorXd obs_surround_feas_qvar_costs(5);
    obs_surround_feas_qvar_costs.setZero();
    // opt->jerkOpt_container[cur_car_id].generate(P_container[cur_car_id], arrayT_container[cur_car_id]);

    for(int id = 0; id < opt->cars_num_; id++)
    {
      opt->jerkOpt_container[id].generate(P_container[id], arrayT_container[id]);
      plan_utils::Trajectory traj = opt->jerkOpt_container[id].getTraj(1);
      opt->swarm_traj_container_.at(id) = traj; 
    }

    
    for(int id = 0; id < opt->cars_num_; id++)
      opt->initAndGetSmoothnessGradCost2PT(arraygradT_container[id], smoo_cost(id), id); // Smoothness cost

    opt->calculateCrossingPoint();
    // opt->addUniformGradCost2CT(arraygradT_container, obs_surround_feas_qvar_costs(4));
    opt->addTopoGradCost2CT(arraygradT_container, obs_surround_feas_qvar_costs(3));
    opt->addPVAGradCost2CT(arraygradT_container, obs_surround_feas_qvar_costs); // feasibility, collision avoidance, topology

    total_smcost = smoo_cost.sum();
    penalty_cost = obs_surround_feas_qvar_costs.sum();

    smoothness_cost = total_smcost;
    collision_penalty = obs_surround_feas_qvar_costs(0);
    dynamic_penalty = obs_surround_feas_qvar_costs(1);
    feasibility_penalty = obs_surround_feas_qvar_costs(2);
    topology_penalty = obs_surround_feas_qvar_costs(3);
    uniform_penalty = obs_surround_feas_qvar_costs(4);
    // std::cout<<"Trajid: "<<trajid<<" penalty: "<<obs_surround_feas_qvar_costs.transpose()<<std::endl;

    double time_cost = 0.0;
    int offset_time = 0;
    for(int id = 0; id < opt->cars_num_; id++)
    {
      double car_i_time_cost;
      opt->jerkOpt_container[id].getGrad2TP(arraygradT_container[id], gradP_container[id]); // gradC->gradT, gradC->gradP

      Eigen::VectorXd Real_T, Virtual_t;
      Real_T.resize(opt->piece_num_container[id]);
      Virtual_t.resize(opt->piece_num_container[id]);
      Real_T = arrayT_container[id];
      Virtual_t = arrayt_container[id];
      /************* non-uniform time version ***************/
      // opt->VirtualTGradCost(Real_T, Virtual_t, arraygradT_container[id], arraygradt_container[id], car_i_time_cost);
      /******************************************************/
      
      /**************** uniform time version ****************/
      Eigen::VectorXd arraygradt(opt->piece_num_container[id]);
      double gradT_mean = arraygradT_container[id].mean();
      arraygradT_container[id].setConstant(gradT_mean);
      opt->VirtualTGradCost(Real_T, Virtual_t, arraygradT_container[id], arraygradt_container[id], car_i_time_cost);
      /******************************************************/

      time_cost += car_i_time_cost;

      //debug time: don't optimize time in this stage
      arraygradt_container[id].setZero();
           
      // if(id == cur_car_id)
      //   time_cost = car_i_time_cost;
    }
 
    total_timecost = time_cost;

    //debug time: don't optimize time in this stage
    total_timecost = 0;

    time_of_cost = total_timecost;

    opt->iter_num_ += 1;

    // std::cout << "sm_cost: " << smoothness_cost << " time_cost: " << time_of_cost << /*" colli_pen: " << collision_penalty << */" dyn_pen: " << dynamic_penalty << " feas_pen: " << feasibility_penalty << " topo_pena: " << topology_penalty << std::endl;
    double total_cost = total_smcost + total_timecost + penalty_cost;

    //for visualization and debugging
    opt->vis_total_cost_       = total_cost;
    opt->vis_sm_cost_          = total_smcost;
    opt->vis_time_cost_        = total_timecost;
    opt->vis_collision_cost_   = collision_penalty;
    opt->vis_dyna_cost_        = dynamic_penalty;
    opt->vis_feasibility_cost_ = feasibility_penalty;
    opt->vis_topo_cost_        = topology_penalty;
    opt->vis_uniform_cost_     = uniform_penalty;


    opt->visualizeTheGradualPath();
    // ros::Duration(0.5).sleep();

    std::cout << "total cost: " << opt->vis_total_cost_ <<" sm_cost: " << opt->vis_sm_cost_ << " time_cost: " << opt->vis_time_cost_ << " dyn_pen: " << opt->vis_dyna_cost_ << " feas_pen: " << opt->vis_feasibility_cost_ << " topo_pena: " << opt->vis_topo_cost_  << " uniform penalty: " << opt->vis_uniform_cost_ << std::endl;

    double disturbance = 0.000001;
    // double cost_disturbance = opt->costFunction_debug(x, disturbance);
    // if(cost_disturbance - (total_smcost + total_timecost + penalty_cost) > 1)
    // {
    //   ROS_ERROR("Wrong with the cost calculation!");
    //   cout << "Calculated cost: " << total_cost << "Numerical cost: " << cost_disturbance << endl;
    // }
      
    // double grad_t_car_0 = (cost_disturbance - total_cost) / disturbance;
    
    // opt->t_debug_ = t(0);
    // opt->T_debug_ = T(0);
    // opt->calculated_gradient_debug_ = gradt(0);
    // opt->numerical_gradient_debug_ = grad_t_car_0;
    // opt->total_cost_debug_ = total_smcost + total_timecost + penalty_cost - dynamic_penalty;
    // opt->dynamic_avoidance_cost_debug_ = dynamic_penalty;

    // if(std::fabs(grad(88) - grad_t_car_0) > 5.0) 
    // {
    //   ROS_ERROR("Something wrong with the gradient");
    //   double cost_disturbance_again = opt->costFunction_debug(x, -disturbance);
    //   double numerical_gradient_again = (cost_disturbance_again - total_cost) / (-disturbance);
    //   // cout << "total cost: " << total_cost << "cost disturbance: " << cost_disturbance << "cost disturbance again: " << cost_disturbance_again << endl;
    //   cout << "Calculated gradient: " << grad(88) <<" numerical gradient: " << grad_t_car_0 << " numberical gradient again: " << numerical_gradient_again << endl;
    // }
      
    // cout << "Calculated cost: " << total_cost << "Numerical cost: " << cost_disturbance << endl;

    return total_smcost + total_timecost + penalty_cost;
  }

  double PolyTrajOptimizer::costFunctionCallback2(void *func_data, const Eigen::VectorXd &x, Eigen::VectorXd &grad)
  { 
    double total_smcost = 0.0, total_timecost = 0.0, penalty_cost = 0.0;
    PolyTrajOptimizer *opt = reinterpret_cast<PolyTrajOptimizer *>(func_data);
    int offset = 0;

    std::vector<Eigen::Map<const Eigen::MatrixXd>> P_container;
    std::vector<Eigen::Map<Eigen::MatrixXd>> gradP_container;
    std::vector<Eigen::Map<const Eigen::VectorXd>> arrayt_container;    
    std::vector<Eigen::Map<Eigen::VectorXd>> arraygradt_container; 
    std::vector<Eigen::VectorXd> arraygradT_container;
    std::vector<Eigen::VectorXd> arrayT_container;
    // std::vector<double> trajtimes; trajtimes.push_back(0.0);

    for(int id = 0; id < opt->cars_num_; id++){
      Eigen::Map<const Eigen::MatrixXd> P(x.data()+offset, 2, opt->piece_num_container[id] - 1);
      Eigen::Map<Eigen::MatrixXd> gradP(grad.data()+offset, 2, opt->piece_num_container[id] - 1);
      offset += 2 * (opt->piece_num_container[id] - 1);
      gradP.setZero();
      P_container.push_back(P);
      gradP_container.push_back(gradP);
    }
    for(int id = 0; id < opt->cars_num_; id++)
    {
      Eigen::Map<const Eigen::VectorXd> t(x.data()+offset, opt->piece_num_container[id]);
      Eigen::Map<Eigen::VectorXd> gradt(grad.data()+offset, opt->piece_num_container[id]);
      Eigen::VectorXd T(opt->piece_num_container[id]);
      opt->VirtualT2RealT(t, T); 
      offset += opt->piece_num_container[id];
      arrayt_container.push_back(t);
      arraygradt_container.push_back(gradt);  
      
      Eigen::VectorXd arraygradT(opt->piece_num_container[id]);
      Eigen::VectorXd arrayT(opt->piece_num_container[id]);
      arrayT = T;
      arraygradT.setZero();
      arrayT_container.push_back(arrayT);
      arraygradT_container.push_back(arraygradT);   
    }

    for(int id = 0; id < opt->cars_num_; id++)
    {
      // if(T[id] > 500.0 || T[id] < 0.1)
      if(arrayT_container[id].sum() > 500.0 || arrayT_container[id].sum() < 0.1)
      {
        gradP_container[id].setZero();
        // gradt(id) = 0;
        arraygradt_container[id].setZero();
        return 9999999999999.0;
      }
    }
    double smoothness_cost, time_of_cost, collision_penalty, dynamic_penalty, feasibility_penalty, topology_penalty, uniform_penalty;

    // double smoo_cost = 0;
    Eigen::VectorXd smoo_cost;
    smoo_cost.resize(opt->cars_num_);
    smoo_cost.setZero();

    int cur_car_id = opt->car_id_;
    Eigen::VectorXd obs_surround_feas_qvar_costs(5);
    obs_surround_feas_qvar_costs.setZero();
    // opt->jerkOpt_container[cur_car_id].generate(P_container[cur_car_id], arrayT_container[cur_car_id]);

    for(int id = 0; id < opt->cars_num_; id++)
    {
      opt->jerkOpt_container[id].generate(P_container[id], arrayT_container[id]);
      plan_utils::Trajectory traj = opt->jerkOpt_container[id].getTraj(1);
      opt->swarm_traj_container_.at(id) = traj; 
    }

    
    for(int id = 0; id < opt->cars_num_; id++)
      opt->initAndGetSmoothnessGradCost2PT(arraygradT_container[id], smoo_cost(id), id); // Smoothness cost

    opt->calculateCrossingPoint();
    // opt->addUniformGradCost2CT(arraygradT_container, obs_surround_feas_qvar_costs(4));
    opt->addTopoGradCost2CT_2(arraygradT_container, obs_surround_feas_qvar_costs(3));
    opt->addPVAGradCost2CT(arraygradT_container, obs_surround_feas_qvar_costs); // feasibility, collision avoidance, topology

    total_smcost = smoo_cost.sum();
    penalty_cost = obs_surround_feas_qvar_costs.sum();

    smoothness_cost = total_smcost;
    collision_penalty = obs_surround_feas_qvar_costs(0);
    dynamic_penalty = obs_surround_feas_qvar_costs(1);
    feasibility_penalty = obs_surround_feas_qvar_costs(2);
    topology_penalty = obs_surround_feas_qvar_costs(3);
    uniform_penalty = obs_surround_feas_qvar_costs(4);
    // std::cout<<"Trajid: "<<trajid<<" penalty: "<<obs_surround_feas_qvar_costs.transpose()<<std::endl;

    double time_cost = 0.0;
    int offset_time = 0;
    for(int id = 0; id < opt->cars_num_; id++)
    {
      double car_i_time_cost;
      opt->jerkOpt_container[id].getGrad2TP(arraygradT_container[id], gradP_container[id]); // gradC->gradT, gradC->gradP

      Eigen::VectorXd Real_T, Virtual_t;
      Real_T.resize(opt->piece_num_container[id]);
      Virtual_t.resize(opt->piece_num_container[id]);
      Real_T = arrayT_container[id];
      Virtual_t = arrayt_container[id];

      /************* non-uniform time version ***************/
      // opt->VirtualTGradCost(Real_T, Virtual_t, arraygradT_container[id], arraygradt_container[id], car_i_time_cost);
      /******************************************************/
      
      /**************** uniform time version ****************/
      Eigen::VectorXd arraygradt(opt->piece_num_container[id]);
      double gradT_mean = arraygradT_container[id].mean();
      arraygradT_container[id].setConstant(gradT_mean);
      opt->VirtualTGradCost(Real_T, Virtual_t, arraygradT_container[id], arraygradt_container[id], car_i_time_cost);
      /******************************************************/

      time_cost += car_i_time_cost;

      //debug time
      // arraygradt_container[id].setZero();
           
      // if(id == cur_car_id)
      //   time_cost = car_i_time_cost;
    }
 
    total_timecost = time_cost;

    //debug time
    // total_timecost = 0;

    time_of_cost = total_timecost;

    opt->iter_num_ += 1;

    // std::cout << "sm_cost: " << smoothness_cost << " time_cost: " << time_of_cost << /*" colli_pen: " << collision_penalty << */" dyn_pen: " << dynamic_penalty << " feas_pen: " << feasibility_penalty << " topo_pena: " << topology_penalty << std::endl;
    double total_cost = total_smcost + total_timecost + penalty_cost;

    //for visualization and debugging
    opt->vis_total_cost_       = total_cost;
    opt->vis_sm_cost_          = total_smcost;
    opt->vis_time_cost_        = total_timecost;
    opt->vis_collision_cost_   = collision_penalty;
    opt->vis_dyna_cost_        = dynamic_penalty;
    opt->vis_feasibility_cost_ = feasibility_penalty;
    opt->vis_topo_cost_        = topology_penalty;
    opt->vis_uniform_cost_     = uniform_penalty;


    opt->visualizeTheGradualPath();
    // ros::Duration(0.5).sleep();

    std::cout << "total cost: " << opt->vis_total_cost_ <<" sm_cost: " << opt->vis_sm_cost_ << " time_cost: " << opt->vis_time_cost_ << " dyn_pen: " << opt->vis_dyna_cost_ << " feas_pen: " << opt->vis_feasibility_cost_ << " topo_pena: " << opt->vis_topo_cost_  << " uniform penalty: " << opt->vis_uniform_cost_ << std::endl;

    double disturbance = 0.000001;
    // double cost_disturbance = opt->costFunction_debug(x, disturbance);
    // if(cost_disturbance - (total_smcost + total_timecost + penalty_cost) > 1)
    // {
    //   ROS_ERROR("Wrong with the cost calculation!");
    //   cout << "Calculated cost: " << total_cost << "Numerical cost: " << cost_disturbance << endl;
    // }
      
    // double grad_t_car_0 = (cost_disturbance - total_cost) / disturbance;
    
    // opt->t_debug_ = t(0);
    // opt->T_debug_ = T(0);
    // opt->calculated_gradient_debug_ = gradt(0);
    // opt->numerical_gradient_debug_ = grad_t_car_0;
    // opt->total_cost_debug_ = total_smcost + total_timecost + penalty_cost - dynamic_penalty;
    // opt->dynamic_avoidance_cost_debug_ = dynamic_penalty;

    // if(std::fabs(grad(88) - grad_t_car_0) > 5.0) 
    // {
    //   ROS_ERROR("Something wrong with the gradient");
    //   double cost_disturbance_again = opt->costFunction_debug(x, -disturbance);
    //   double numerical_gradient_again = (cost_disturbance_again - total_cost) / (-disturbance);
    //   // cout << "total cost: " << total_cost << "cost disturbance: " << cost_disturbance << "cost disturbance again: " << cost_disturbance_again << endl;
    //   cout << "Calculated gradient: " << grad(88) <<" numerical gradient: " << grad_t_car_0 << " numberical gradient again: " << numerical_gradient_again << endl;
    // }
      
    // cout << "Calculated cost: " << total_cost << "Numerical cost: " << cost_disturbance << endl;

    return total_smcost + total_timecost + penalty_cost;
  }

  double PolyTrajOptimizer::costFunction_debug(const Eigen::VectorXd& x, double disturbance)
  {
    double total_disturbance_cost = 0;
    Eigen::VectorXd x_debug(x.size());
    x_debug = x;
    x_debug(88) += disturbance;

    double total_smcost = 0.0, total_timecost = 0.0, penalty_cost = 0.0;
    int offset = 0;

    std::vector<Eigen::Map<const Eigen::MatrixXd>> P_container;
    std::vector<Eigen::VectorXd> arrayT_container;
    for(int id = 0; id < cars_num_; id++){
      Eigen::Map<const Eigen::MatrixXd> P(x_debug.data()+offset, 2, piece_num_container[id] - 1);
      offset += 2 * (piece_num_container[id] - 1);
      P_container.push_back(P);
    }
    Eigen::Map<const Eigen::VectorXd> t(x_debug.data()+offset, cars_num_);
    Eigen::VectorXd T(cars_num_);
    VirtualT2RealT(t, T);

    for(int id = 0; id < cars_num_; id++){
      Eigen::VectorXd arrayT(piece_num_container[id]);
      arrayT.setConstant(T[id]/piece_num_container[id]);
      arrayT_container.push_back(arrayT);
    }

    // double smoo_cost = 0;
    // int cur_car_id = car_id_;
    Eigen::VectorXd smoo_cost(cars_num_);
    smoo_cost.setZero();
    Eigen::VectorXd obs_surround_feas_qvar_costs(3);
    obs_surround_feas_qvar_costs.setZero();

    for(int id = 0; id < cars_num_; id++)
    {
      jerkOpt_container_debug[id].generate(P_container[id], arrayT_container[id]);
      plan_utils::Trajectory traj = jerkOpt_container_debug[id].getTraj(1);
      swarm_traj_container_debug_.at(id) = traj; 
    }

    for(int id = 0; id < cars_num_; id++)
      initAndGetSmoothnessCost(smoo_cost(id), id);
    addPVACost(obs_surround_feas_qvar_costs);
    total_smcost = smoo_cost.sum();
    penalty_cost = obs_surround_feas_qvar_costs.sum();
    for(int id = 0; id < cars_num_; id++)
      total_timecost += wei_time_ * T(id);

    total_disturbance_cost = total_smcost + total_timecost + penalty_cost;

    return total_disturbance_cost;
  }

  int PolyTrajOptimizer::earlyExitCallback(void *func_data, const Eigen::VectorXd &x, const Eigen::VectorXd &g, const double fx, const double step, int k, int ls)
  {
    PolyTrajOptimizer *opt = reinterpret_cast<PolyTrajOptimizer *>(func_data);
    // cout << "*****************************************" << endl;
    // cout << "virtual t: " << opt->t_debug_ << " Real T: " << opt->T_debug_ << endl;
    // cout << "calculated gradient: " << opt->calculated_gradient_debug_ << " numerical gradient: " << opt->numerical_gradient_debug_ << endl;
    // cout << "total cost: " << opt->total_cost_debug_ << " dynamic avoidance cost: " << opt->dynamic_avoidance_cost_debug_ << endl;
    // cout << "step: " << step << " ls: " << ls << endl;


    // std::cout << "total cost: " << opt->vis_total_cost_ <<" sm_cost: " << opt->vis_sm_cost_ << " time_cost: " << opt->vis_time_cost_ << " dyn_pen: " << opt->vis_dyna_cost_ << " feas_pen: " << opt->vis_feasibility_cost_ << " topo_pena: " << opt->vis_topo_cost_ << std::endl;
    // opt->visualizeTheGradualPath(); // for debugging and visualizing
    // ros::Duration(0.2).sleep();    // for debugging and visualizing

    // find the crossing point
    // opt->calculateCrossingPoint();
    //

    if(opt->vis_topo_cost_ < 1e-5)
    {
      // opt->force_stop_type_ == STOP_FOR_REBOUND;
      // return (opt->force_stop_type_ == STOP_FOR_ERROR || opt->force_stop_type_ == STOP_FOR_REBOUND);
      cout << "go to the second stage of optimization!" << endl;
      return 1;
    }

    // return (opt->force_stop_type_ == STOP_FOR_ERROR || opt->force_stop_type_ == STOP_FOR_REBOUND);
    return 0;

    
  }

  int PolyTrajOptimizer::earlyExitCallback2(void *func_data, const Eigen::VectorXd &x, const Eigen::VectorXd &g, const double fx, const double step, int k, int ls)
  {
    PolyTrajOptimizer *opt = reinterpret_cast<PolyTrajOptimizer *>(func_data);
    // cout << "*****************************************" << endl;
    // cout << "virtual t: " << opt->t_debug_ << " Real T: " << opt->T_debug_ << endl;
    // cout << "calculated gradient: " << opt->calculated_gradient_debug_ << " numerical gradient: " << opt->numerical_gradient_debug_ << endl;
    // cout << "total cost: " << opt->total_cost_debug_ << " dynamic avoidance cost: " << opt->dynamic_avoidance_cost_debug_ << endl;
    // cout << "step: " << step << " ls: " << ls << endl;


    // std::cout << "total cost: " << opt->vis_total_cost_ <<" sm_cost: " << opt->vis_sm_cost_ << " time_cost: " << opt->vis_time_cost_ << " dyn_pen: " << opt->vis_dyna_cost_ << " feas_pen: " << opt->vis_feasibility_cost_ << " topo_pena: " << opt->vis_topo_cost_ << std::endl;
    // opt->visualizeTheGradualPath(); // for debugging and visualizing
    // ros::Duration(0.2).sleep();    // for debugging and visualizing

    // find the crossing point
    // opt->calculateCrossingPoint();
    //


    // return (opt->force_stop_type_ == STOP_FOR_ERROR || opt->force_stop_type_ == STOP_FOR_REBOUND);
    return 0;

    
  }

  /* mappings between real world time and unconstrained virtual time */
  template <typename EIGENVEC>
  void PolyTrajOptimizer::RealT2VirtualT(const Eigen::VectorXd &RT, EIGENVEC &VT)
  {
    for (int i = 0; i < RT.size(); ++i)
    {
      VT(i) = RT(i) > 1.0 ? (sqrt(2.0 * RT(i) - 1.0) - 1.0)
                          : (1.0 - sqrt(2.0 / RT(i) - 1.0));
    }
  }

  template <typename EIGENVEC>
  void PolyTrajOptimizer::VirtualT2RealT(const EIGENVEC &VT, Eigen::VectorXd &RT)
  {
    for (int i = 0; i < VT.size(); ++i)
    {
      RT(i) = VT(i) > 0.0 ? ((0.5 * VT(i) + 1.0) * VT(i) + 1.0)
                          : 1.0 / ((0.5 * VT(i) - 1.0) * VT(i) + 1.0);
    }
  }

  template <typename EIGENVEC, typename EIGENVECGD>
  void PolyTrajOptimizer::VirtualTGradCost(
      const Eigen::VectorXd &RT, const EIGENVEC &VT,
      const Eigen::VectorXd &gdRT, EIGENVECGD &gdVT,
      double &costT)
  {
    for (int i = 0; i < VT.size(); ++i)
    {
      double gdVT2Rt;
      if (VT(i) > 0)
      {
        gdVT2Rt = VT(i) + 1.0;
      }
      else
      {
        double denSqrt = (0.5 * VT(i) - 1.0) * VT(i) + 1.0;
        gdVT2Rt = (1.0 - VT(i)) / (denSqrt * denSqrt);
      }

      gdVT(i) = (gdRT(i) + wei_time_) * gdVT2Rt;
    }

    costT = RT.sum() * wei_time_;
  }
  void PolyTrajOptimizer::VirtualTGradCost(const double &RT, const double &VT, const double &gdRT, double &gdVT, double& costT){
    double gdVT2Rt;
    if (VT > 0)
    {
      gdVT2Rt = VT + 1.0;
    }
    else
    {
      double denSqrt = (0.5 * VT - 1.0) * VT + 1.0;
      gdVT2Rt = (1.0 - VT) / (denSqrt * denSqrt);
    }

    gdVT = (gdRT + wei_time_) * gdVT2Rt;
    costT = RT * wei_time_;
  }

  void PolyTrajOptimizer::VirtualTGrad(const double &RT, const double &VT, const double &gdRT, double &gdVT)
  {
    double gdVT2Rt;
    if (VT > 0)
    {
      gdVT2Rt = VT + 1.0;
    }
    else
    {
      double denSqrt = (0.5 * VT - 1.0) * VT + 1.0;
      gdVT2Rt = (1.0 - VT) / (denSqrt * denSqrt);
    }

    gdVT = gdRT * gdVT2Rt;
  }


  /* gradient and cost evaluation functions */
  template <typename EIGENVEC>
  void PolyTrajOptimizer::initAndGetSmoothnessGradCost2PT(EIGENVEC &gdT, double &cost, int trajid)
  {
    jerkOpt_container[trajid].initGradCost(gdT, cost);
  }

  void PolyTrajOptimizer::initAndGetSmoothnessCost(double &cost, int car_id)
  {
    jerkOpt_container_debug[car_id].initSmoothCost(cost);
  }

  template <typename EIGENVEC>
  void PolyTrajOptimizer::initGradOfSurroundCars(EIGENVEC &gdT, int id)
  {
    jerkOpt_container[id].initGradOnly(gdT);
  }

  void PolyTrajOptimizer::addUniformGradCost2CT(std::vector<Eigen::VectorXd> &gdTs, double &cost)
  {
    for(int id = 0; id < cars_num_; id++)
    {
      Eigen::VectorXd piece_durations = jerkOpt_container[id].get_T1();
      int piece_num = piece_durations.size();
      double average_time = piece_durations.sum() / piece_num;
      for(int i = 0; i < piece_num; i++)
      {
        double time_diff = piece_durations(i) - average_time;
        cost += wei_uniform_ * time_diff * time_diff;
        for(int j = 0; j < piece_num; j++)
        {
          if(j == i)
            gdTs[id](j) += 2 * wei_uniform_ * time_diff * (1 - 1 / piece_num);
          else
            gdTs[id](j) += 2 * wei_uniform_ * time_diff * (- 1 / piece_num);
        }

      }
    }
  }

  void PolyTrajOptimizer::addTopoGradCost2CT(std::vector<Eigen::VectorXd> &gdTs, double &total_cost)
  {
    double viola_topo;
    double cost_topo, violaTopoPena, violaTopoPenaD;

    Eigen::Matrix<double, 6, 2> gradViolaTopoc, gradViolaTopoc_hat;
    double gradViolaTopot, gradViolaTopot_hat;
    for(int ego_car = 0; ego_car < cars_num_; ego_car++)
    {
      plan_utils::Trajectory ego_segment = swarm_traj_container_.at(ego_car);
      for(int sur_car = 0; sur_car < cars_num_; sur_car++)
      {
        if(sur_car == ego_car)
          continue;

        int decision_int = decision_int_matrix_(ego_car, sur_car);
        if(decision_int != 1 && decision_int != -1)
          continue;

        plan_utils::Trajectory surround_segment = swarm_traj_container_.at(sur_car);
        double T_ego = jerkOpt_container[ego_car].get_T1().sum();
        double T_hat = jerkOpt_container[sur_car].get_T1().sum();
        double t_star = get_t_star(ego_car, sur_car);

        double t_star_ego = min(max(t_star, 0.0), T_ego);
        double t_star_sur = min(max(t_star, 0.0), T_hat);
        Eigen::Vector2d ego_pos_star, ego_vel_star, ego_acc_star;
        Eigen::Vector2d sur_pos_star, sur_vel_star, sur_acc_star;
        ego_pos_star = ego_segment.getPos(t_star_ego);
        ego_vel_star = ego_segment.getdSigma(t_star_ego);
        ego_acc_star = ego_segment.getddSigma(t_star_ego);
        sur_pos_star = surround_segment.getPos(t_star_sur);
        sur_vel_star = surround_segment.getdSigma(t_star_sur);
        sur_acc_star = surround_segment.getddSigma(t_star_sur);

        Eigen::Vector2d pos_diff_star = sur_pos_star - ego_pos_star;
        Eigen::Vector2d vel_diff_star = sur_vel_star - ego_vel_star;
        Eigen::Vector2d acc_diff_star = sur_acc_star - ego_acc_star;

        /***************get some coefficients just at t* **************/
        ////////////////////////     ego car     ///////////////////////
        int M = jerkOpt_container[ego_car].get_N();            // piece num of the ego car
        Eigen::VectorXd T_vec_ego = jerkOpt_container[ego_car].get_T1();
        // double delta_T = T_ego / M;                         // duration of one piece of the ego trajectory
        int pieceid_star = 0;                                  // locate the piece id of the ego trajectory
        double piece_start_time = 0.0;
        for(pieceid_star = 0; pieceid_star < M; pieceid_star++)
        {
          // if(t_star > pieceid_star * delta_T - 1e-5 && t_star < (pieceid_star + 1) * delta_T + 1e-5)
          // {
          //   break;
          // }
          if(t_star >= piece_start_time && t_star < piece_start_time + T_vec_ego(pieceid_star))
              break;
          piece_start_time += T_vec_ego(pieceid_star);
        }
        int time_int_pena_star;
        double t_ego;
        if(t_star > T_ego - 1e-5)
        {
          pieceid_star = M - 1;
          time_int_pena_star = 1;
          // t_ego = delta_T;
          t_ego = T_vec_ego(pieceid_star);
        }
        else
        {
          time_int_pena_star = -1;
          // t_ego = t_star - delta_T * pieceid_star;
          t_ego = t_star - piece_start_time;
        }
        if(t_ego < 0 || t_ego > T_vec_ego(pieceid_star))
        {
          ROS_ERROR("Wrong with the t bar!!!");
          // cout << "t_ego: " << t_ego << " T_ego: " << T_vec_ego(pieceid_star) << endl;
          // cout << "piece id star: " << pieceid_star << " total piece num: " << M << endl;
        }
          
        
        double s1_ego = t_ego;
        double s2_ego = s1_ego * s1_ego;
        double s3_ego = s2_ego * s1_ego;
        double s4_ego = s2_ego * s2_ego;
        double s5_ego = s3_ego * s2_ego;

        Eigen::Matrix<double, 6, 1> beta0_star, beta1_star;
        beta0_star << 1.0, s1_ego, s2_ego, s3_ego, s4_ego, s5_ego;
        beta1_star << 0.0, 1.0, 2.0 * s1_ego, 3.0 * s2_ego, 4.0 * s3_ego, 5.0 * s4_ego;
        /////////////////////////////////////////////////////////////////

        ////////////////////////     sur car     ///////////////////////
        int M_hat = jerkOpt_container[sur_car].get_N();            // piece num of the surround car
        Eigen::VectorXd T_vec_sur = jerkOpt_container[sur_car].get_T1();
        // double delta_T_hat = T_hat / M_hat;                        // duration of one piece of the surround trajectory
        int piece_id_hat_star = 0;                                 // locate the piece id of the surround trajectory
        double piece_start_time_hat = 0.0;
        for(piece_id_hat_star = 0; piece_id_hat_star < M_hat; piece_id_hat_star++)
        {
          if(t_star >= piece_start_time_hat && t_star < piece_start_time_hat + T_vec_sur[piece_id_hat_star])
            break;
          piece_start_time_hat += T_vec_sur[piece_id_hat_star];
          // if(t_star > piece_id_hat_star * delta_T_hat - 1e-5 && t_star < (piece_id_hat_star + 1) * delta_T_hat + 1e-5)
          // {
          //   break;
          // }
        }
        int time_int_pena_star_hat;
        double t_hat;
        if(t_star > T_hat - 1e-5)
        {
          piece_id_hat_star = M_hat - 1;
          time_int_pena_star_hat = 1;
          // t_hat = delta_T_hat;
          t_hat = T_vec_sur[piece_id_hat_star];
        }
        else
        {
          time_int_pena_star_hat = -1;
          // t_hat = t_star - delta_T_hat * piece_id_hat_star;
          t_hat = t_star - piece_start_time_hat;
        }
        if(t_hat < 0 || t_hat > T_vec_sur[piece_id_hat_star])
          ROS_ERROR("Wrong with the t_hat!!!");
        double s1_sur = t_hat;
        double s2_sur = s1_sur * s1_sur;
        double s3_sur = s2_sur * s1_sur;
        double s4_sur = s2_sur * s2_sur;
        double s5_sur = s3_sur * s2_sur;

        Eigen::Matrix<double, 6, 1> beta0_hat_star, beta1_hat_star;
        beta0_hat_star << 1.0, s1_sur, s2_sur, s3_sur, s4_sur, s5_sur;
        beta1_hat_star << 0.0, 1.0, 2.0 * s1_sur, 3.0 * s2_sur, 4.0 * s3_sur, 5.0 * s4_sur;
        /////////////////////////////////////////////////////////////////

        /* calculate partial t* over partial c and c_hat, T and T_hat */
        double partial_f_2_over_partial_t_2 =(2 * pos_diff_star.transpose() * acc_diff_star
                                            + 2 * vel_diff_star.transpose() * vel_diff_star)(0, 0);
        Eigen::Matrix<double, 6, 2> partial_f_2_over_partial_c_t = -2 * beta0_star * vel_diff_star.transpose() - 2 * beta1_star * pos_diff_star.transpose();
        Eigen::Matrix<double, 6, 2> partial_f_2_over_partial_p_hat_t = 2 * beta0_hat_star * vel_diff_star.transpose() + 2 * beta1_hat_star * pos_diff_star.transpose();
        Eigen::Matrix<double, 6, 2> partial_t_star_over_partial_c = - partial_f_2_over_partial_c_t / partial_f_2_over_partial_t_2;
        Eigen::Matrix<double, 6, 2> partial_t_star_over_partial_c_hat = - partial_f_2_over_partial_p_hat_t / partial_f_2_over_partial_t_2;

        double partial_f_2_over_partial_T_t = -2 * time_int_pena_star * (vel_diff_star.transpose() * ego_vel_star + pos_diff_star.transpose() * ego_acc_star)(0, 0);
        double partial_f_2_over_partial_T_hat_t = 2 * time_int_pena_star_hat * (vel_diff_star.transpose() * sur_vel_star + pos_diff_star.transpose() * sur_acc_star)(0, 0);
        double partial_t_star_over_partial_T = - partial_f_2_over_partial_T_t / partial_f_2_over_partial_t_2;
        double partial_t_star_over_partial_T_hat = - partial_f_2_over_partial_T_hat_t / partial_f_2_over_partial_t_2;
        /**************************************************************/

        for(double pt = t_star; pt >= t_star - 1e-3; pt -= delta_t_)
        {
          double pt_time_ego = min(max(pt, 0.0), T_ego);
          double pt_time_sur = min(max(pt, 0.0), T_hat);
          Eigen::Vector2d ego_pos, ego_vel, ego_acc;
          Eigen::Vector2d sur_pos, sur_vel, sur_acc;

          ego_pos = ego_segment.getPos(pt_time_ego);
          ego_vel = ego_segment.getdSigma(pt_time_ego);
          ego_acc = ego_segment.getddSigma(pt_time_ego);
          sur_pos = surround_segment.getPos(pt_time_sur);
          sur_vel = surround_segment.getdSigma(pt_time_sur);
          sur_acc = surround_segment.getddSigma(pt_time_sur);

          /***************get some coefficients just at pt **************/
          int pieceid_ego = 0;                                  // locate the piece id of the ego trajectory
          piece_start_time = 0.0;
          for(pieceid_ego = 0; pieceid_ego < M; pieceid_ego++)
          {
            // if(pt_time_ego > pieceid_ego * delta_T - 1e-5 && pt_time_ego < (pieceid_ego + 1) * delta_T + 1e-5)
            // {
            //   break;
            // }
            if(pt_time_ego >= piece_start_time && pt_time_ego < piece_start_time + T_vec_ego(pieceid_ego))
                break;
            piece_start_time += T_vec_ego(pieceid_ego);
          }
          int time_int_pena_ego;
          // double t_ego;
          if(pt_time_ego > T_ego - 1e-5)
          {
            pieceid_ego = M - 1;
            time_int_pena_ego = 1;
            // t_ego = delta_T;
            t_ego = T_vec_ego(pieceid_ego);
          }
          else
          {
            time_int_pena_ego = -1;
            // t_ego = pt_time_ego - delta_T * pieceid_ego;
            t_ego = pt_time_ego - piece_start_time;
          }
          s1_ego = t_ego;
          s2_ego = s1_ego * s1_ego;
          s3_ego = s2_ego * s1_ego;
          s4_ego = s2_ego * s2_ego;
          s5_ego = s3_ego * s2_ego;

          Eigen::Matrix<double, 6, 1> beta0_ego, beta1_ego;
          beta0_ego << 1.0, s1_ego, s2_ego, s3_ego, s4_ego, s5_ego;
          beta1_ego << 0.0, 1.0, 2.0 * s1_ego, 3.0 * s2_ego, 4.0 * s3_ego, 5.0 * s4_ego;


          int pieceid_sur = 0;                                 // locate the piece id of the surround trajectory
          piece_start_time_hat = 0.0;
          for(pieceid_sur = 0; pieceid_sur < M_hat; pieceid_sur++)
          {
            // if(pt_time_sur > pieceid_sur * delta_T_hat - 1e-5 && pt_time_sur < (pieceid_sur + 1) * delta_T_hat + 1e-5)
            // {
            //   break;
            // }
            if(pt_time_sur >= piece_start_time_hat && pt_time_sur < piece_start_time_hat + T_vec_sur[pieceid_sur])
              break;
            piece_start_time_hat += T_vec_sur[pieceid_sur];
          }
          int time_int_pena_hat;
          // double t_hat;
          if(pt_time_sur > T_hat - 1e-5)
          {
            pieceid_sur = M_hat - 1;
            time_int_pena_hat = 1;
            // t_hat = delta_T_hat;
            t_hat = T_vec_sur[pieceid_sur];
          }
          else
          {
            time_int_pena_hat = -1;
            // t_hat = pt_time_sur - delta_T_hat * pieceid_sur;
            t_hat = pt_time_sur - piece_start_time_hat;
          }
          s1_sur = t_hat;
          s2_sur = s1_sur * s1_sur;
          s3_sur = s2_sur * s1_sur;
          s4_sur = s2_sur * s2_sur;
          s5_sur = s3_sur * s2_sur;

          Eigen::Matrix<double, 6, 1> beta0_sur, beta1_sur;
          beta0_sur << 1.0, s1_sur, s2_sur, s3_sur, s4_sur, s5_sur;
          beta1_sur << 0.0, 1.0, 2.0 * s1_sur, 3.0 * s2_sur, 4.0 * s3_sur, 5.0 * s4_sur;
          /***************get some coefficients just at pt **************/

          Eigen::Vector2d pos_diff = sur_pos - ego_pos;
          Eigen::Vector2d vel_diff = sur_vel - ego_vel;
          Eigen::Vector2d acc_diff = sur_acc - ego_acc;
          viola_topo = (vel_diff.transpose() * B_h * pos_diff)(0, 0);          
          if(decision_int == 1 && viola_topo < 2.0)
          {
            cost_topo = -viola_topo + 2.0;

            positiveSmoothedL1(cost_topo, violaTopoPena, violaTopoPenaD);
            total_cost += wei_topo_ * violaTopoPena;
              
            double partial_G_over_partial_t_star =(vel_diff.transpose() * B_h * ego_vel
                                                 + pos_diff.transpose() * B_h.transpose() * ego_acc
                                                 + vel_diff.transpose() * B_h.transpose() * sur_vel
                                                 + pos_diff.transpose() * B_h * sur_acc)(0, 0); 
            // cout << "G over t_star: " << partial_G_over_partial_t_star << " t_star over p: " << partial_t_star_over_partial_p.transpose() << endl;
            // cout << "added topo penalty: " << wei_topo_ * violaTopoPena << endl;

            /*--------t_star constrain part------------*/
            gradViolaTopoc = partial_G_over_partial_t_star * partial_t_star_over_partial_c;
            gradViolaTopot = partial_G_over_partial_t_star * partial_t_star_over_partial_T;
            jerkOpt_container[ego_car].get_gdC().block<6, 2>(pieceid_star * 6, 0) += wei_topo_ * violaTopoPenaD * gradViolaTopoc;
            if(time_int_pena_star > 0) //t_bar only corresponds to the last piece
              gdTs[ego_car](pieceid_star) += wei_topo_ * violaTopoPenaD * gradViolaTopot; 
            else if(time_int_pena_star < 0) //t_bar corresponds to each piece before this piece
            {
              for(int id = 0; id < pieceid_star; id++)
                gdTs[ego_car](id) += wei_topo_ * violaTopoPenaD * gradViolaTopot;
            }
               
            
            gradViolaTopoc_hat = partial_G_over_partial_t_star * partial_t_star_over_partial_c_hat;
            gradViolaTopot_hat = partial_G_over_partial_t_star * partial_t_star_over_partial_T_hat;
            jerkOpt_container[sur_car].get_gdC().block<6, 2>(piece_id_hat_star * 6, 0) += wei_topo_ * violaTopoPenaD * gradViolaTopoc_hat;
            if(time_int_pena_star_hat > 0) //t_hat only corresponds to the last piece
              gdTs[sur_car](piece_id_hat_star) += wei_topo_ * violaTopoPenaD * gradViolaTopot_hat;
            else if(time_int_pena_star_hat < 0) //t_hat corresponds to each piece before this piece
            {
              for(int id = 0; id < piece_id_hat_star; id++)
                gdTs[sur_car](id) += wei_topo_ * violaTopoPenaD * gradViolaTopot_hat;
            }
            
            /**********************************************/

            /*----------direct constrain part----------*/
            gradViolaTopoc = beta0_ego * vel_diff.transpose() * B_h + beta1_ego * pos_diff.transpose() * B_h.transpose();
            gradViolaTopot = (vel_diff.transpose() * B_h * ego_vel + pos_diff.transpose() * B_h.transpose() * ego_acc)(0, 0);
            jerkOpt_container[ego_car].get_gdC().block<6, 2>(pieceid_ego * 6, 0) += wei_topo_ * violaTopoPenaD * gradViolaTopoc;
            if(time_int_pena_ego > 0)
              gdTs[ego_car](pieceid_ego) += wei_topo_ * violaTopoPenaD * gradViolaTopot * time_int_pena_ego;  
            else if(time_int_pena_ego < 0)  
            {
              for(int id = 0; id < pieceid_ego; id++)
                gdTs[ego_car](id) += wei_topo_ * violaTopoPenaD * gradViolaTopot * time_int_pena_ego;  
            }

            gradViolaTopoc_hat = beta0_sur * vel_diff.transpose() * B_h.transpose() + beta1_sur * pos_diff.transpose() * B_h;
            gradViolaTopot_hat = (vel_diff.transpose() * B_h.transpose() * sur_vel + pos_diff.transpose() * B_h * sur_acc)(0, 0);
            jerkOpt_container[sur_car].get_gdC().block<6, 2>(pieceid_sur * 6, 0) += wei_topo_ * violaTopoPenaD * gradViolaTopoc_hat;
            if(time_int_pena_hat > 0)
              gdTs[sur_car](pieceid_sur) += wei_topo_ * violaTopoPenaD * gradViolaTopot_hat * time_int_pena_hat;
            else if(time_int_pena_hat < 0)
            {
              for(int id = 0; id < pieceid_sur; id++)
                gdTs[sur_car](id) += wei_topo_ * violaTopoPenaD * gradViolaTopot_hat * time_int_pena_hat;
            }
              

            /**********************************************/
          }

          if(decision_int == -1 && viola_topo > -2.0)
          {
            cost_topo = viola_topo + 2.0;

            positiveSmoothedL1(cost_topo, violaTopoPena, violaTopoPenaD);
            total_cost += wei_topo_ * violaTopoPena;

            /**************************************************************/       
            double partial_G_over_partial_t_star =(vel_diff.transpose() * B_h.transpose() * ego_vel
                                                 + pos_diff.transpose() * B_h * ego_acc
                                                 + vel_diff.transpose() * B_h * sur_vel
                                                 + pos_diff.transpose() * B_h.transpose() * sur_acc)(0, 0); 
            // cout << "G over t_star: " << partial_G_over_partial_t_star << " t_star over p: " << partial_t_star_over_partial_p.transpose() << endl;

            /*--------t_star constrain part---------------*/
            gradViolaTopoc = partial_G_over_partial_t_star * partial_t_star_over_partial_c;
            gradViolaTopot = partial_G_over_partial_t_star * partial_t_star_over_partial_T;
            jerkOpt_container[ego_car].get_gdC().block<6, 2>(pieceid_star * 6, 0) += wei_topo_ * violaTopoPenaD * gradViolaTopoc;
            if(time_int_pena_star > 0) //t_bar only corresponds to the last piece
              gdTs[ego_car](pieceid_star) += wei_topo_ * violaTopoPenaD * gradViolaTopot; 
            else if(time_int_pena_star < 0) //t_bar corresponds to each piece before this piece
            {
              for(int id = 0; id < pieceid_star; id++)
                gdTs[ego_car](id) += wei_topo_ * violaTopoPenaD * gradViolaTopot;
            }
            
            gradViolaTopoc_hat = partial_G_over_partial_t_star * partial_t_star_over_partial_c_hat;
            gradViolaTopot_hat = partial_G_over_partial_t_star * partial_t_star_over_partial_T_hat;
            jerkOpt_container[sur_car].get_gdC().block<6, 2>(piece_id_hat_star * 6, 0) += wei_topo_ * violaTopoPenaD * gradViolaTopoc_hat;
            if(time_int_pena_star_hat > 0) //t_hat only corresponds to the last piece
              gdTs[sur_car](piece_id_hat_star) += wei_topo_ * violaTopoPenaD * gradViolaTopot_hat;
            else if(time_int_pena_star_hat < 0) //t_hat corresponds to each piece before this piece
            {
              for(int id = 0; id < piece_id_hat_star; id++)
                gdTs[sur_car](id) += wei_topo_ * violaTopoPenaD * gradViolaTopot_hat;
            }
            /**********************************************/

            /*----------direct constrain part-------------*/
            gradViolaTopoc = beta0_ego * vel_diff.transpose() * B_h.transpose() + beta1_ego * pos_diff.transpose() * B_h;
            gradViolaTopot = (vel_diff.transpose() * B_h.transpose() * ego_vel + pos_diff.transpose() * B_h * ego_acc)(0, 0);
            jerkOpt_container[ego_car].get_gdC().block<6, 2>(pieceid_ego * 6, 0) += wei_topo_ * violaTopoPenaD * gradViolaTopoc;
            if(time_int_pena_ego > 0)
              gdTs[ego_car](pieceid_ego) += wei_topo_ * violaTopoPenaD * gradViolaTopot * time_int_pena_ego;  
            else if(time_int_pena_ego < 0)  
            {
              for(int id = 0; id < pieceid_ego; id++)
                gdTs[ego_car](id) += wei_topo_ * violaTopoPenaD * gradViolaTopot * time_int_pena_ego;  
            }    

            gradViolaTopoc_hat = beta0_sur * vel_diff.transpose() * B_h + beta1_sur * pos_diff.transpose() * B_h.transpose();
            gradViolaTopot_hat = (vel_diff.transpose() * B_h * sur_vel + pos_diff.transpose() * B_h.transpose() * sur_acc)(0, 0);
            jerkOpt_container[sur_car].get_gdC().block<6, 2>(pieceid_sur * 6, 0) += wei_topo_ * violaTopoPenaD * gradViolaTopoc_hat;
            if(time_int_pena_hat > 0)
              gdTs[sur_car](pieceid_sur) += wei_topo_ * violaTopoPenaD * gradViolaTopot_hat * time_int_pena_hat;
            else if(time_int_pena_hat < 0)
            {
              for(int id = 0; id < pieceid_sur; id++)
                gdTs[sur_car](id) += wei_topo_ * violaTopoPenaD * gradViolaTopot_hat * time_int_pena_hat;
            }
            /**********************************************/   
          }


        }
        
      }
    }
  }

  void PolyTrajOptimizer::addTopoGradCost2CT_2(std::vector<Eigen::VectorXd> &gdTs, double &total_cost)
  {
    double viola_topo;
    double cost_topo, violaTopoPena, violaTopoPenaD;

    Eigen::Matrix<double, 6, 2> gradViolaTopoc, gradViolaTopoc_hat;
    double gradViolaTopot, gradViolaTopot_hat;
    for(int ego_car = 0; ego_car < cars_num_; ego_car++)
    {
      plan_utils::Trajectory ego_segment = swarm_traj_container_.at(ego_car);
      for(int sur_car = 0; sur_car < cars_num_; sur_car++)
      {
        if(sur_car == ego_car)
          continue;

        int decision_int = decision_int_matrix_(ego_car, sur_car);
        if(decision_int != 1 && decision_int != -1)
          continue;

        plan_utils::Trajectory surround_segment = swarm_traj_container_.at(sur_car);
        double T_ego = jerkOpt_container[ego_car].get_T1().sum();
        double T_hat = jerkOpt_container[sur_car].get_T1().sum();
        double t_star = get_t_star(ego_car, sur_car);

        double t_star_ego = min(max(t_star, 0.0), T_ego);
        double t_star_sur = min(max(t_star, 0.0), T_hat);
        Eigen::Vector2d ego_pos_star, ego_vel_star, ego_acc_star;
        Eigen::Vector2d sur_pos_star, sur_vel_star, sur_acc_star;
        ego_pos_star = ego_segment.getPos(t_star_ego);
        ego_vel_star = ego_segment.getdSigma(t_star_ego);
        ego_acc_star = ego_segment.getddSigma(t_star_ego);
        sur_pos_star = surround_segment.getPos(t_star_sur);
        sur_vel_star = surround_segment.getdSigma(t_star_sur);
        sur_acc_star = surround_segment.getddSigma(t_star_sur);

        Eigen::Vector2d pos_diff_star = sur_pos_star - ego_pos_star;
        Eigen::Vector2d vel_diff_star = sur_vel_star - ego_vel_star;
        Eigen::Vector2d acc_diff_star = sur_acc_star - ego_acc_star;

        /***************get some coefficients just at t* **************/
        ////////////////////////     ego car     ///////////////////////
        int M = jerkOpt_container[ego_car].get_N();            // piece num of the ego car
        Eigen::VectorXd T_vec_ego = jerkOpt_container[ego_car].get_T1();
        // double delta_T = T_ego / M;                         // duration of one piece of the ego trajectory
        int pieceid_star = 0;                                  // locate the piece id of the ego trajectory
        double piece_start_time = 0.0;
        for(pieceid_star = 0; pieceid_star < M; pieceid_star++)
        {
          // if(t_star > pieceid_star * delta_T - 1e-5 && t_star < (pieceid_star + 1) * delta_T + 1e-5)
          // {
          //   break;
          // }
          if(t_star >= piece_start_time && t_star < piece_start_time + T_vec_ego(pieceid_star))
              break;
          piece_start_time += T_vec_ego(pieceid_star);
        }
        int time_int_pena_star;
        double t_ego;
        if(t_star > T_ego - 1e-5)
        {
          pieceid_star = M - 1;
          time_int_pena_star = 1;
          // t_ego = delta_T;
          t_ego = T_vec_ego(pieceid_star);
        }
        else
        {
          time_int_pena_star = -1;
          // t_ego = t_star - delta_T * pieceid_star;
          t_ego = t_star - piece_start_time;
        }
        if(t_ego < 0 || t_ego > T_vec_ego(pieceid_star))
        {
          ROS_ERROR("Wrong with the t bar!!!");
          // cout << "t_ego: " << t_ego << " T_ego: " << T_vec_ego(pieceid_star) << endl;
          // cout << "piece id star: " << pieceid_star << " total piece num: " << M << endl;
        }
          
        
        double s1_ego = t_ego;
        double s2_ego = s1_ego * s1_ego;
        double s3_ego = s2_ego * s1_ego;
        double s4_ego = s2_ego * s2_ego;
        double s5_ego = s3_ego * s2_ego;

        Eigen::Matrix<double, 6, 1> beta0_star, beta1_star;
        beta0_star << 1.0, s1_ego, s2_ego, s3_ego, s4_ego, s5_ego;
        beta1_star << 0.0, 1.0, 2.0 * s1_ego, 3.0 * s2_ego, 4.0 * s3_ego, 5.0 * s4_ego;
        /////////////////////////////////////////////////////////////////

        ////////////////////////     sur car     ///////////////////////
        int M_hat = jerkOpt_container[sur_car].get_N();            // piece num of the surround car
        Eigen::VectorXd T_vec_sur = jerkOpt_container[sur_car].get_T1();
        // double delta_T_hat = T_hat / M_hat;                        // duration of one piece of the surround trajectory
        int piece_id_hat_star = 0;                                 // locate the piece id of the surround trajectory
        double piece_start_time_hat = 0.0;
        for(piece_id_hat_star = 0; piece_id_hat_star < M_hat; piece_id_hat_star++)
        {
          if(t_star >= piece_start_time_hat && t_star < piece_start_time_hat + T_vec_sur[piece_id_hat_star])
            break;
          piece_start_time_hat += T_vec_sur[piece_id_hat_star];
          // if(t_star > piece_id_hat_star * delta_T_hat - 1e-5 && t_star < (piece_id_hat_star + 1) * delta_T_hat + 1e-5)
          // {
          //   break;
          // }
        }
        int time_int_pena_star_hat;
        double t_hat;
        if(t_star > T_hat - 1e-5)
        {
          piece_id_hat_star = M_hat - 1;
          time_int_pena_star_hat = 1;
          // t_hat = delta_T_hat;
          t_hat = T_vec_sur[piece_id_hat_star];
        }
        else
        {
          time_int_pena_star_hat = -1;
          // t_hat = t_star - delta_T_hat * piece_id_hat_star;
          t_hat = t_star - piece_start_time_hat;
        }
        if(t_hat < 0 || t_hat > T_vec_sur[piece_id_hat_star])
          ROS_ERROR("Wrong with the t_hat!!!");
        double s1_sur = t_hat;
        double s2_sur = s1_sur * s1_sur;
        double s3_sur = s2_sur * s1_sur;
        double s4_sur = s2_sur * s2_sur;
        double s5_sur = s3_sur * s2_sur;

        Eigen::Matrix<double, 6, 1> beta0_hat_star, beta1_hat_star;
        beta0_hat_star << 1.0, s1_sur, s2_sur, s3_sur, s4_sur, s5_sur;
        beta1_hat_star << 0.0, 1.0, 2.0 * s1_sur, 3.0 * s2_sur, 4.0 * s3_sur, 5.0 * s4_sur;
        /////////////////////////////////////////////////////////////////

        /* calculate partial t* over partial c and c_hat, T and T_hat */
        double partial_f_2_over_partial_t_2 =(2 * pos_diff_star.transpose() * acc_diff_star
                                            + 2 * vel_diff_star.transpose() * vel_diff_star)(0, 0);
        Eigen::Matrix<double, 6, 2> partial_f_2_over_partial_c_t = -2 * beta0_star * vel_diff_star.transpose() - 2 * beta1_star * pos_diff_star.transpose();
        Eigen::Matrix<double, 6, 2> partial_f_2_over_partial_p_hat_t = 2 * beta0_hat_star * vel_diff_star.transpose() + 2 * beta1_hat_star * pos_diff_star.transpose();
        Eigen::Matrix<double, 6, 2> partial_t_star_over_partial_c = - partial_f_2_over_partial_c_t / partial_f_2_over_partial_t_2;
        Eigen::Matrix<double, 6, 2> partial_t_star_over_partial_c_hat = - partial_f_2_over_partial_p_hat_t / partial_f_2_over_partial_t_2;

        double partial_f_2_over_partial_T_t = -2 * time_int_pena_star * (vel_diff_star.transpose() * ego_vel_star + pos_diff_star.transpose() * ego_acc_star)(0, 0);
        double partial_f_2_over_partial_T_hat_t = 2 * time_int_pena_star_hat * (vel_diff_star.transpose() * sur_vel_star + pos_diff_star.transpose() * sur_acc_star)(0, 0);
        double partial_t_star_over_partial_T = - partial_f_2_over_partial_T_t / partial_f_2_over_partial_t_2;
        double partial_t_star_over_partial_T_hat = - partial_f_2_over_partial_T_hat_t / partial_f_2_over_partial_t_2;
        /**************************************************************/

        for(double pt = t_star; pt >= t_star - 1e-3; pt -= delta_t_)
        {
          double pt_time_ego = min(max(pt, 0.0), T_ego);
          double pt_time_sur = min(max(pt, 0.0), T_hat);
          Eigen::Vector2d ego_pos, ego_vel, ego_acc;
          Eigen::Vector2d sur_pos, sur_vel, sur_acc;

          ego_pos = ego_segment.getPos(pt_time_ego);
          ego_vel = ego_segment.getdSigma(pt_time_ego);
          ego_acc = ego_segment.getddSigma(pt_time_ego);
          sur_pos = surround_segment.getPos(pt_time_sur);
          sur_vel = surround_segment.getdSigma(pt_time_sur);
          sur_acc = surround_segment.getddSigma(pt_time_sur);

          /***************get some coefficients just at pt **************/
          int pieceid_ego = 0;                                  // locate the piece id of the ego trajectory
          piece_start_time = 0.0;
          for(pieceid_ego = 0; pieceid_ego < M; pieceid_ego++)
          {
            // if(pt_time_ego > pieceid_ego * delta_T - 1e-5 && pt_time_ego < (pieceid_ego + 1) * delta_T + 1e-5)
            // {
            //   break;
            // }
            if(pt_time_ego >= piece_start_time && pt_time_ego < piece_start_time + T_vec_ego(pieceid_ego))
                break;
            piece_start_time += T_vec_ego(pieceid_ego);
          }
          int time_int_pena_ego;
          // double t_ego;
          if(pt_time_ego > T_ego - 1e-5)
          {
            pieceid_ego = M - 1;
            time_int_pena_ego = 1;
            // t_ego = delta_T;
            t_ego = T_vec_ego(pieceid_ego);
          }
          else
          {
            time_int_pena_ego = -1;
            // t_ego = pt_time_ego - delta_T * pieceid_ego;
            t_ego = pt_time_ego - piece_start_time;
          }
          s1_ego = t_ego;
          s2_ego = s1_ego * s1_ego;
          s3_ego = s2_ego * s1_ego;
          s4_ego = s2_ego * s2_ego;
          s5_ego = s3_ego * s2_ego;

          Eigen::Matrix<double, 6, 1> beta0_ego, beta1_ego;
          beta0_ego << 1.0, s1_ego, s2_ego, s3_ego, s4_ego, s5_ego;
          beta1_ego << 0.0, 1.0, 2.0 * s1_ego, 3.0 * s2_ego, 4.0 * s3_ego, 5.0 * s4_ego;


          int pieceid_sur = 0;                                 // locate the piece id of the surround trajectory
          piece_start_time_hat = 0.0;
          for(pieceid_sur = 0; pieceid_sur < M_hat; pieceid_sur++)
          {
            // if(pt_time_sur > pieceid_sur * delta_T_hat - 1e-5 && pt_time_sur < (pieceid_sur + 1) * delta_T_hat + 1e-5)
            // {
            //   break;
            // }
            if(pt_time_sur >= piece_start_time_hat && pt_time_sur < piece_start_time_hat + T_vec_sur[pieceid_sur])
              break;
            piece_start_time_hat += T_vec_sur[pieceid_sur];
          }
          int time_int_pena_hat;
          // double t_hat;
          if(pt_time_sur > T_hat - 1e-5)
          {
            pieceid_sur = M_hat - 1;
            time_int_pena_hat = 1;
            // t_hat = delta_T_hat;
            t_hat = T_vec_sur[pieceid_sur];
          }
          else
          {
            time_int_pena_hat = -1;
            // t_hat = pt_time_sur - delta_T_hat * pieceid_sur;
            t_hat = pt_time_sur - piece_start_time_hat;
          }
          s1_sur = t_hat;
          s2_sur = s1_sur * s1_sur;
          s3_sur = s2_sur * s1_sur;
          s4_sur = s2_sur * s2_sur;
          s5_sur = s3_sur * s2_sur;

          Eigen::Matrix<double, 6, 1> beta0_sur, beta1_sur;
          beta0_sur << 1.0, s1_sur, s2_sur, s3_sur, s4_sur, s5_sur;
          beta1_sur << 0.0, 1.0, 2.0 * s1_sur, 3.0 * s2_sur, 4.0 * s3_sur, 5.0 * s4_sur;
          /***************get some coefficients just at pt **************/

          Eigen::Vector2d pos_diff = sur_pos - ego_pos;
          Eigen::Vector2d vel_diff = sur_vel - ego_vel;
          Eigen::Vector2d acc_diff = sur_acc - ego_acc;
          viola_topo = (vel_diff.transpose() * B_h * pos_diff)(0, 0);          
          if(decision_int == 1 && viola_topo < 2.0)
          {
            cost_topo = -viola_topo + 2.0;

            positiveSmoothedL1(cost_topo, violaTopoPena, violaTopoPenaD);
            total_cost += wei_topo_ * violaTopoPena;
              
            double partial_G_over_partial_t_star =(vel_diff.transpose() * B_h * ego_vel
                                                 + pos_diff.transpose() * B_h.transpose() * ego_acc
                                                 + vel_diff.transpose() * B_h.transpose() * sur_vel
                                                 + pos_diff.transpose() * B_h * sur_acc)(0, 0); 
            // cout << "G over t_star: " << partial_G_over_partial_t_star << " t_star over p: " << partial_t_star_over_partial_p.transpose() << endl;
            // cout << "added topo penalty: " << wei_topo_ * violaTopoPena << endl;

            /*--------t_star constrain part------------*/
            gradViolaTopoc = partial_G_over_partial_t_star * partial_t_star_over_partial_c;
            gradViolaTopot = partial_G_over_partial_t_star * partial_t_star_over_partial_T;
            jerkOpt_container[ego_car].get_gdC().block<6, 2>(pieceid_star * 6, 0) += wei_topo_ * violaTopoPenaD * gradViolaTopoc;
            if(time_int_pena_star > 0) //t_bar only corresponds to the last piece
              gdTs[ego_car](pieceid_star) += wei_topo_ * violaTopoPenaD * gradViolaTopot; 
            else if(time_int_pena_star < 0) //t_bar corresponds to each piece before this piece
            {
              for(int id = 0; id < pieceid_star; id++)
                gdTs[ego_car](id) += wei_topo_ * violaTopoPenaD * gradViolaTopot;
            }
               
            
            gradViolaTopoc_hat = partial_G_over_partial_t_star * partial_t_star_over_partial_c_hat;
            gradViolaTopot_hat = partial_G_over_partial_t_star * partial_t_star_over_partial_T_hat;
            jerkOpt_container[sur_car].get_gdC().block<6, 2>(piece_id_hat_star * 6, 0) += wei_topo_ * violaTopoPenaD * gradViolaTopoc_hat;
            if(time_int_pena_star_hat > 0) //t_hat only corresponds to the last piece
              gdTs[sur_car](piece_id_hat_star) += wei_topo_ * violaTopoPenaD * gradViolaTopot_hat;
            else if(time_int_pena_star_hat < 0) //t_hat corresponds to each piece before this piece
            {
              for(int id = 0; id < piece_id_hat_star; id++)
                gdTs[sur_car](id) += wei_topo_ * violaTopoPenaD * gradViolaTopot_hat;
            }
            
            /**********************************************/

            /*----------direct constrain part----------*/
            gradViolaTopoc = beta0_ego * vel_diff.transpose() * B_h + beta1_ego * pos_diff.transpose() * B_h.transpose();
            gradViolaTopot = (vel_diff.transpose() * B_h * ego_vel + pos_diff.transpose() * B_h.transpose() * ego_acc)(0, 0);
            jerkOpt_container[ego_car].get_gdC().block<6, 2>(pieceid_ego * 6, 0) += wei_topo_ * violaTopoPenaD * gradViolaTopoc;
            if(time_int_pena_ego > 0)
              gdTs[ego_car](pieceid_ego) += wei_topo_ * violaTopoPenaD * gradViolaTopot * time_int_pena_ego;  
            else if(time_int_pena_ego < 0)  
            {
              for(int id = 0; id < pieceid_ego; id++)
                gdTs[ego_car](id) += wei_topo_ * violaTopoPenaD * gradViolaTopot * time_int_pena_ego;  
            }

            gradViolaTopoc_hat = beta0_sur * vel_diff.transpose() * B_h.transpose() + beta1_sur * pos_diff.transpose() * B_h;
            gradViolaTopot_hat = (vel_diff.transpose() * B_h.transpose() * sur_vel + pos_diff.transpose() * B_h * sur_acc)(0, 0);
            jerkOpt_container[sur_car].get_gdC().block<6, 2>(pieceid_sur * 6, 0) += wei_topo_ * violaTopoPenaD * gradViolaTopoc_hat;
            if(time_int_pena_hat > 0)
              gdTs[sur_car](pieceid_sur) += wei_topo_ * violaTopoPenaD * gradViolaTopot_hat * time_int_pena_hat;
            else if(time_int_pena_hat < 0)
            {
              for(int id = 0; id < pieceid_sur; id++)
                gdTs[sur_car](id) += wei_topo_ * violaTopoPenaD * gradViolaTopot_hat * time_int_pena_hat;
            }
              

            /**********************************************/
          }

          if(decision_int == -1 && viola_topo > -2.0)
          {
            cost_topo = viola_topo + 2.0;

            positiveSmoothedL1(cost_topo, violaTopoPena, violaTopoPenaD);
            total_cost += wei_topo_ * violaTopoPena;

            /**************************************************************/       
            double partial_G_over_partial_t_star =(vel_diff.transpose() * B_h.transpose() * ego_vel
                                                 + pos_diff.transpose() * B_h * ego_acc
                                                 + vel_diff.transpose() * B_h * sur_vel
                                                 + pos_diff.transpose() * B_h.transpose() * sur_acc)(0, 0); 
            // cout << "G over t_star: " << partial_G_over_partial_t_star << " t_star over p: " << partial_t_star_over_partial_p.transpose() << endl;

            /*--------t_star constrain part---------------*/
            gradViolaTopoc = partial_G_over_partial_t_star * partial_t_star_over_partial_c;
            gradViolaTopot = partial_G_over_partial_t_star * partial_t_star_over_partial_T;
            jerkOpt_container[ego_car].get_gdC().block<6, 2>(pieceid_star * 6, 0) += wei_topo_ * violaTopoPenaD * gradViolaTopoc;
            if(time_int_pena_star > 0) //t_bar only corresponds to the last piece
              gdTs[ego_car](pieceid_star) += wei_topo_ * violaTopoPenaD * gradViolaTopot; 
            else if(time_int_pena_star < 0) //t_bar corresponds to each piece before this piece
            {
              for(int id = 0; id < pieceid_star; id++)
                gdTs[ego_car](id) += wei_topo_ * violaTopoPenaD * gradViolaTopot;
            }
            
            gradViolaTopoc_hat = partial_G_over_partial_t_star * partial_t_star_over_partial_c_hat;
            gradViolaTopot_hat = partial_G_over_partial_t_star * partial_t_star_over_partial_T_hat;
            jerkOpt_container[sur_car].get_gdC().block<6, 2>(piece_id_hat_star * 6, 0) += wei_topo_ * violaTopoPenaD * gradViolaTopoc_hat;
            if(time_int_pena_star_hat > 0) //t_hat only corresponds to the last piece
              gdTs[sur_car](piece_id_hat_star) += wei_topo_ * violaTopoPenaD * gradViolaTopot_hat;
            else if(time_int_pena_star_hat < 0) //t_hat corresponds to each piece before this piece
            {
              for(int id = 0; id < piece_id_hat_star; id++)
                gdTs[sur_car](id) += wei_topo_ * violaTopoPenaD * gradViolaTopot_hat;
            }
            /**********************************************/

            /*----------direct constrain part-------------*/
            gradViolaTopoc = beta0_ego * vel_diff.transpose() * B_h.transpose() + beta1_ego * pos_diff.transpose() * B_h;
            gradViolaTopot = (vel_diff.transpose() * B_h.transpose() * ego_vel + pos_diff.transpose() * B_h * ego_acc)(0, 0);
            jerkOpt_container[ego_car].get_gdC().block<6, 2>(pieceid_ego * 6, 0) += wei_topo_ * violaTopoPenaD * gradViolaTopoc;
            if(time_int_pena_ego > 0)
              gdTs[ego_car](pieceid_ego) += wei_topo_ * violaTopoPenaD * gradViolaTopot * time_int_pena_ego;  
            else if(time_int_pena_ego < 0)  
            {
              for(int id = 0; id < pieceid_ego; id++)
                gdTs[ego_car](id) += wei_topo_ * violaTopoPenaD * gradViolaTopot * time_int_pena_ego;  
            }    

            gradViolaTopoc_hat = beta0_sur * vel_diff.transpose() * B_h + beta1_sur * pos_diff.transpose() * B_h.transpose();
            gradViolaTopot_hat = (vel_diff.transpose() * B_h * sur_vel + pos_diff.transpose() * B_h.transpose() * sur_acc)(0, 0);
            jerkOpt_container[sur_car].get_gdC().block<6, 2>(pieceid_sur * 6, 0) += wei_topo_ * violaTopoPenaD * gradViolaTopoc_hat;
            if(time_int_pena_hat > 0)
              gdTs[sur_car](pieceid_sur) += wei_topo_ * violaTopoPenaD * gradViolaTopot_hat * time_int_pena_hat;
            else if(time_int_pena_hat < 0)
            {
              for(int id = 0; id < pieceid_sur; id++)
                gdTs[sur_car](id) += wei_topo_ * violaTopoPenaD * gradViolaTopot_hat * time_int_pena_hat;
            }
            /**********************************************/   
          }


        }
        
      }
    }
  }


  void PolyTrajOptimizer::addPVAGradCost2CT(std::vector<Eigen::VectorXd>  &gdTs, Eigen::VectorXd &costs)
  {
    for(int car = 0; car < cars_num_; car++)
    {
      int M = gdTs[car].size();                                // number of pieces
      Eigen::VectorXd T_vec = jerkOpt_container[car].get_T1(); // piece durations of the trajectory
      double T = T_vec.sum();                                  // total duration of the trajectory
      // double delta_T = T / M;                               // time duration of one piece
      int K = std::floor(T / delta_t_);                        // number of constraint points     

      // Eigen::Vector2d outerNormal;
      Eigen::Vector2d sigma, dsigma, ddsigma, dddsigma, ddddsigma;
      double z_h0, z_h1, z_h2, z_h3, z_h4;    
      double vel2_reci, vel2_reci_e, vel3_2_reci_e, acc2, cur2, cur;
      Eigen::Matrix<double, 6, 1> beta0, beta1, beta2, beta3, beta4;
      double s1, s2, s3, s4, s5;

      Eigen::Matrix<double, 6, 2> gradViolaPc, gradViolaVc, gradViolaAc, gradViolaKc, gradViolaKLc, gradViolaKRc, gradViolaTopoc;
      double gradViolaPt, gradViolaVt, gradViolaAt, gradViolaKt, gradViolaKLt, gradViolaKRt, gradViolaTopot;
      double violaPos, violaVel, violaAcc, violaCur, violaCurL, violaCurR, violaDynamicObs, violaTopo;
      double violaPosPenaD, violaVelPenaD, violaAccPenaD, violaCurPenaD, violaCurPenaDL, violaCurPenaDR, violaDynamicObsPenaD, violaTopoPenaD;
      double violaPosPena, violaVelPena, violaAccPena, violaCurPena, violaCurPenaL, violaCurPenaR, violaDynamicObsPena, violaTopoPena;

      int singul_ = 1;

      double omg_j;
      // costs.setZero();
      Eigen::Matrix2d ego_R, help_R;

      /*----------------fixed time sampling strategy-----------------------*/
      /*----------constrain on feasibility and dynamic avoidance-----------*/
      // cout << "K:   " << K << endl;
      bool overhalf;
      if(T - K * delta_t_ < 0.5 * delta_t_)
      {
        overhalf = false;
      }
      else
      {
        overhalf = true;
        K++;
      }


      for(int j = 0; j <= K; j++) // iterate over all constrain points
      {
        // double constrain_pt_t = (j == K + 1) ? T : j * delta_t_;
        double constrain_pt_t;
        if(overhalf && j == K)
          constrain_pt_t = T;
        else
          constrain_pt_t = j * delta_t_;

        //--- locate piece id: i ---
        int i = 0;
        double piece_start_time = 0.0;
        for(i = 0; i < M; i++)
        {
          if(constrain_pt_t >= piece_start_time && constrain_pt_t < piece_start_time + T_vec(i))
            break;
          piece_start_time += T_vec(i);
          // if(constrain_pt_t > delta_T * i - 1e-3 && constrain_pt_t < delta_T * (i + 1) + 1e-3)
          //   break;
        }
        /**************************/
        // int time_int_pena = (j == K + 1) ? 1 : (-i);

        // double t_bar = constrain_pt_t - i * delta_T;
        double t_bar;
        if(constrain_pt_t > T - 1e-5)
        {
          i = M - 1;
          t_bar = T_vec(i);
        }
        else
        {
          t_bar = constrain_pt_t - piece_start_time;
        }
        const Eigen::Matrix<double, 6, 2> &c = jerkOpt_container[car].get_b().block<6, 2>(i * 6, 0);
        
        s1 = t_bar;
        s2 = s1 * s1;
        s3 = s2 * s1;
        s4 = s2 * s2;
        s5 = s4 * s1;

        beta0 << 1.0, s1, s2, s3, s4, s5;
        beta1 << 0.0, 1.0, 2.0 * s1, 3.0 * s2, 4.0 * s3, 5.0 * s4;
        beta2 << 0.0, 0.0, 2.0, 6.0 * s1, 12.0 * s2, 20.0 * s3;
        beta3 << 0.0, 0.0, 0.0, 6.0, 24.0 * s1, 60.0 * s2;
        beta4 << 0.0, 0.0, 0.0, 0.0, 24.0, 120 * s1;

        sigma = c.transpose() * beta0;
        dsigma = c.transpose() * beta1;
        ddsigma = c.transpose() * beta2;
        dddsigma = c.transpose() * beta3;
        ddddsigma = c.transpose() * beta4;
        
        int time_int_pena;
        if(overhalf && j == K)
          time_int_pena = 1;
        else 
          time_int_pena = -1;


        if(j == 0)
          omg_j = 0.5;
        else if(j == K)
          omg_j = T / delta_t_ - K + 0.5;
        else
          omg_j = 1.0;


        z_h0 = dsigma.norm();
        z_h1 = ddsigma.transpose() * dsigma;
        z_h2 = dddsigma.transpose() * dsigma;
        z_h3 = ddsigma.transpose() * B_h * dsigma;

        if ( z_h0 < 1e-4 )
        {
          continue;
        }
        //avoid siguality

        vel2_reci = 1.0 / (z_h0 * z_h0);
        vel2_reci_e = 1.0 / (z_h0 * z_h0+epis);
        vel3_2_reci_e = vel2_reci_e * sqrt(vel2_reci_e);
        z_h0 = 1.0 / z_h0;
        z_h4 = z_h1 * vel2_reci;
        
        acc2 = z_h1 * z_h1 * vel2_reci;
        cur2 = z_h3 * z_h3 * (vel2_reci_e * vel2_reci_e * vel2_reci_e);
        cur = z_h3 * vel3_2_reci_e;

        // add feasibility with curvature
        violaCur = cur2 - max_cur_ * max_cur_;
        violaCurL = cur-max_cur_;
        violaCurR = -cur-max_cur_;

        ego_R << dsigma(0), -dsigma(1),
                dsigma(1), dsigma(0);
        ego_R = singul_ * ego_R * z_h0;

        Eigen::Matrix2d temp_a, temp_v;
        temp_a << ddsigma(0), -ddsigma(1),
                  ddsigma(1), ddsigma(0);
        temp_v << dsigma(0), -dsigma(1),
                  dsigma(1), dsigma(0);
        Eigen::Matrix2d R_dot = singul_ * (temp_a * z_h0 - temp_v * vel2_reci * z_h0 * z_h1);

        violaVel = 1.0 / vel2_reci - max_vel_ * max_vel_;
        violaAcc = acc2 - max_acc_ * max_acc_;
        if (violaVel > 0.0)
        {
          positiveSmoothedL1(violaVel, violaVelPena, violaVelPenaD);

          gradViolaVc = 2.0 * beta1 * dsigma.transpose(); // 6*2
          gradViolaVt = 2.0 * z_h1;                       // 1*1
          jerkOpt_container[car].get_gdC().block<6, 2>(i * 6, 0) += delta_t_ * omg_j * wei_feas_ * violaVelPenaD * gradViolaVc;
          if(time_int_pena > 0)
            gdTs[car](i) += delta_t_ * omg_j * wei_feas_ * violaVelPenaD * gradViolaVt * /*(-i)*/time_int_pena;
          else if(time_int_pena < 0)
          {
            for(int id = 0; id < i; id++)
              gdTs[car](id) += delta_t_ * omg_j * wei_feas_ * violaVelPenaD * gradViolaVt * /*(-i)*/time_int_pena;
          }
          // gdTs[car](i) += delta_t_ * omg_j * wei_feas_ * violaVelPenaD * gradViolaVt * /*(-i)*/time_int_pena;
          costs(2) += delta_t_ * omg_j * wei_feas_ * violaVelPena;

        }
          
        if (violaAcc > 0.0)
        {
          positiveSmoothedL1(violaAcc, violaAccPena, violaAccPenaD);

          gradViolaAc = 2.0 * beta1 * (z_h4 * ddsigma.transpose() - z_h4 * z_h4 * dsigma.transpose()) +
                        2.0 * beta2 * z_h4 * dsigma.transpose(); // 6*2
          gradViolaAt = 2.0 * (z_h4 * (ddsigma.squaredNorm() + z_h2) - z_h4 * z_h4 * z_h1);
          jerkOpt_container[car].get_gdC().block<6, 2>(i * 6, 0) += delta_t_ * omg_j * wei_feas_ * violaAccPenaD * gradViolaAc;
          if(time_int_pena > 0)
            gdTs[car](i) += delta_t_ * omg_j * wei_feas_ * violaAccPenaD * gradViolaAt * /*(-i)*/time_int_pena;
          else if(time_int_pena < 0)
          {
            for(int id = 0; id < i; id++)
              gdTs[car](id) += delta_t_ * omg_j * wei_feas_ * violaAccPenaD * gradViolaAt * /*(-i)*/time_int_pena;
          }
          // gdTs[car](i) += delta_t_ * omg_j * wei_feas_ * violaAccPenaD * gradViolaAt * /*(-i)*/time_int_pena;
          costs(2) += delta_t_ * omg_j * wei_feas_ * violaAccPena;
        }            

        /*******************************/    
        costs(1) += dynamicObsGradCostP(omg_j, time_int_pena, constrain_pt_t, beta0, beta1, i, j, K, sigma, dsigma, ddsigma, ego_R, help_R, gdTs, car);
      }
      /*-----------------------------------------------------------------------------------*/
      /*--------------------------fixed time sampling strategy-----------------------------*/


      /*-----------------------fixed number sampling strategy------------------------------*/
      /*------This part mainly constrains the curvature and static obstacle avoidance------*/

      // output gradT gradC 
      int N = gdTs[car].size();
      Eigen::Vector2d outerNormal;

      double step, alpha;

      double approxcur2, approxviolaCur,approxviolaCurPenaD,approxviolaCurPena;
      Eigen::Matrix<double, 6, 2> gradapproxViolaKc;
      double gradapproxViolaKt;
      
      std::vector<Eigen::MatrixXd> cfgHs = cfgHs_container[car];

      double omg;
      int i_dp = 0; // the index of constrain points
      // costs.setZero();
      // double z_h0, z_h1, z_h2, z_h3, z_h4;
      double t = 0;

      int pointid = -1;


      for (int i = 0; i < N; ++i)
      {
        int K;
        if(i==0 || i==N-1){
          K = destraj_resolution_;
        }
        else{
          K = traj_resolution_;
        }
        const Eigen::Matrix<double, 6, 2> &c = jerkOpt_container[car].get_b().block<6, 2>(i * 6, 0);
        step = jerkOpt_container[car].get_T1()(i) / K; // T_i /k
        s1 = 0.0;

        for (int j = 0; j <= K; ++j)
        {
          s2 = s1 * s1;
          s3 = s2 * s1;
          s4 = s2 * s2;
          s5 = s4 * s1;
          beta0 << 1.0, s1, s2, s3, s4, s5;
          beta1 << 0.0, 1.0, 2.0 * s1, 3.0 * s2, 4.0 * s3, 5.0 * s4;
          beta2 << 0.0, 0.0, 2.0, 6.0 * s1, 12.0 * s2, 20.0 * s3;
          beta3 << 0.0, 0.0, 0.0, 6.0, 24.0 * s1, 60.0 * s2;
          beta4 << 0.0, 0.0, 0.0, 0.0, 24.0, 120 * s1;
          alpha = 1.0 / K * j;
          
          //update s1 for the next iteration
          s1 += step;
          pointid++;

          sigma = c.transpose() * beta0;
          dsigma = c.transpose() * beta1;
          ddsigma = c.transpose() * beta2;
          dddsigma = c.transpose() * beta3;
          ddddsigma = c.transpose() * beta4;
          
          // ctrl_points_.col(i_dp) = sigma;
          omg = (j == 0 || j == K) ? 0.5 : 1.0;

          // some help values
          
          z_h0 = dsigma.norm();
          z_h1 = ddsigma.transpose() * dsigma;
          z_h2 = dddsigma.transpose() * dsigma;
          z_h3 = ddsigma.transpose() * B_h * dsigma;
        
          if (j != K || (j == K && i == N - 1))
          {
            ++i_dp;
          }


          // add cost z_h0 = ||v||
          if ( z_h0 < 1e-4 || (j==0&&i==0) || (i==N-1&&j==K))
          {
            continue;
          }
          //avoid siguality

          vel2_reci = 1.0 / (z_h0 * z_h0);
          vel2_reci_e = 1.0 / (z_h0 * z_h0+epis);
          vel3_2_reci_e = vel2_reci_e * sqrt(vel2_reci_e);
          z_h0 = 1.0 / z_h0;

          z_h4 = z_h1 * vel2_reci;
          violaVel = 1.0 / vel2_reci - max_vel_ * max_vel_;
          acc2 = z_h1 * z_h1 * vel2_reci;
          cur2 = z_h3 * z_h3 * (vel2_reci_e * vel2_reci_e * vel2_reci_e);
          cur = z_h3 * vel3_2_reci_e;
          violaAcc = acc2 - max_acc_ * max_acc_;

          //@hzc: add feasibility with curvature
          violaCur = cur2 - max_cur_ * max_cur_;
          violaCurL = cur-max_cur_;
          violaCurR = -cur-max_cur_;

          ego_R << dsigma(0), -dsigma(1),
                  dsigma(1), dsigma(0);
          ego_R = singul_ * ego_R * z_h0;

          Eigen::Matrix2d temp_a, temp_v;
          temp_a << ddsigma(0), -ddsigma(1),
                    ddsigma(1), ddsigma(0);
          temp_v << dsigma(0), -dsigma(1),
                    dsigma(1), dsigma(0);
          Eigen::Matrix2d R_dot = singul_ * (temp_a * z_h0 - temp_v * vel2_reci * z_h0 * z_h1);

          /***********add constraints on the static obstacle avoidane****************/
          for(auto le : vec_le_)
          {
            Eigen::Vector2d bpt = sigma + ego_R * le;

            Eigen::Matrix2d temp_l_Bl;
            temp_l_Bl << le(0), -le(1),
                         le(1), le(0);          

            int corr_k = cfgHs[pointid].cols();

            for(int k = 0; k < corr_k; k++)
            {
              outerNormal = cfgHs[pointid].col(k).head<2>();
              violaPos = outerNormal.dot(bpt - cfgHs[pointid].col(k).tail<2>());

              if(violaPos > 0)
              {
                positiveSmoothedL1(violaPos, violaPosPena, violaPosPenaD);
                
                gradViolaPc = beta0 * outerNormal.transpose() + 
                              beta1 * outerNormal.transpose() * (singul_ * temp_l_Bl * z_h0 - ego_R * le * dsigma.transpose() * vel2_reci);
                
                gradViolaPt = alpha * outerNormal.transpose() * (dsigma + R_dot * le);

                jerkOpt_container[car].get_gdC().block<6, 2>(i * 6, 0) += omg * step * wei_obs_ * violaPosPenaD * gradViolaPc;
                gdTs[car](i) += omg * wei_obs_ * (violaPosPenaD * gradViolaPt * step + violaPosPena / K);

                costs(0) += omg * step * wei_obs_ * violaPosPena; // cost is the same
              }
            }
          }


          /*violaCurL = cur-max_cur_;
          violaCurR = -cur-max_cur_;*/

          if(violaCurL > 0.0){
            positiveSmoothedL1(violaCurL, violaCurPenaL, violaCurPenaDL);
            //@hzc
            gradViolaKLc = beta1 * (vel3_2_reci_e * ddsigma.transpose()*B_h - 3 * vel3_2_reci_e * vel2_reci_e * z_h3 * dsigma.transpose()) 
                          + beta2 * vel3_2_reci_e * dsigma.transpose() * B_h.transpose(); // 6*2
            gradViolaKLt  = alpha*vel3_2_reci_e*(dddsigma.transpose()*B_h*dsigma-3*vel2_reci_e*z_h3*z_h1);
            jerkOpt_container[car].get_gdC().block<6, 2>(i * 6, 0) += omg * step * wei_feas_ * 10.0 * violaCurPenaDL * gradViolaKLc;
            gdTs[car](i) += omg * wei_feas_ * 10.0 * (violaCurPenaDL * gradViolaKLt * step + violaCurPenaL / K);
            costs(2) += omg * step * wei_feas_ * 10.0 * violaCurPenaL;
          }
          if(violaCurR > 0.0){
            positiveSmoothedL1(violaCurR, violaCurPenaR, violaCurPenaDR);
            //@hzc
            gradViolaKRc = -(beta1 * (vel3_2_reci_e * ddsigma.transpose()*B_h - 3 * vel3_2_reci_e * vel2_reci_e * z_h3 * dsigma.transpose()) 
                          + beta2 * vel3_2_reci_e * dsigma.transpose() * B_h.transpose()); // 6*2
            gradViolaKRt  = -(alpha*vel3_2_reci_e*(dddsigma.transpose()*B_h*dsigma-3*vel2_reci_e*z_h3*z_h1));
            jerkOpt_container[car].get_gdC().block<6, 2>(i * 6, 0) += omg * step * wei_feas_ * 10.0 * violaCurPenaDR * gradViolaKRc;
            gdTs[car](i) += omg * wei_feas_ * 10.0 * (violaCurPenaDR * gradViolaKRt * step + violaCurPenaR / K);
            costs(2) += omg * step * wei_feas_ * 10.0 * violaCurPenaR;
          }
        }
        t += jerkOpt_container[car].get_T1()(i);
      }
      /*-------------------------------------------------------------------------------------------*/
      /*----------------------------fixed number sampling strategy---------------------------------*/

    }
  }

  void PolyTrajOptimizer::addPVACost(Eigen::VectorXd &costs)
  {
    for(int car = 0; car < cars_num_; car++)
    {
      int M = jerkOpt_container_debug[car].get_T1().size();
      double T = jerkOpt_container_debug[car].get_T1().sum();
      double delta_T = T / M; 
      int K = std::floor(T / delta_t_);

      Eigen::Vector2d sigma, dsigma, ddsigma, dddsigma, ddddsigma;
      double z_h0, z_h1, z_h2, z_h3, z_h4;    
      double vel2_reci, vel2_reci_e, vel3_2_reci_e, acc2, cur2, cur;
      Eigen::Matrix<double, 6, 1> beta0, beta1, beta2, beta3, beta4;
      double s1, s2, s3, s4, s5;

      double violaPos, violaVel, violaAcc, violaCur, violaCurL, violaCurR, violaDynamicObs;
      double violaPosPenaD, violaVelPenaD, violaAccPenaD, violaCurPenaD, violaCurPenaDL, violaCurPenaDR, violaDynamicObsPenaD;
      double violaPosPena, violaVelPena, violaAccPena, violaCurPena, violaCurPenaL, violaCurPenaR, violaDynamicObsPena;      
    
      int singul_ = 1;

      double omg_j;
      // costs.setZero();  
      Eigen::Matrix2d ego_R, help_R;    

      bool overhalf;
      if(T - K * delta_t_ < 0.5 * delta_t_)
      {
        overhalf = false;
      }
      else
      {
        overhalf = true;
        K++;
      }    

      for(int j = 0; j <= K; j++)
      {
        // double constrain_pt_t = (j == K + 1) ? T : j * delta_t_;
        double constrain_pt_t;
        if(overhalf && j == K)
          constrain_pt_t = T;
        else
          constrain_pt_t = j * delta_t_;

        int i = 0;
        for(i = 0; i < M; i++)
        {
          if(constrain_pt_t > delta_T * i - 1e-3 && constrain_pt_t < delta_T * (i + 1) + 1e-3)
            break;
        }

        // int time_int_pena = (j == K + 1) ? 1 : (-i);

        double t_bar = constrain_pt_t - i * delta_T;
        const Eigen::Matrix<double, 6, 2> &c = jerkOpt_container_debug[car].get_b().block<6, 2>(i * 6, 0);

        s1 = t_bar;
        s2 = s1 * s1;
        s3 = s2 * s1;
        s4 = s2 * s2;
        s5 = s4 * s1;

        beta0 << 1.0, s1, s2, s3, s4, s5;
        beta1 << 0.0, 1.0, 2.0 * s1, 3.0 * s2, 4.0 * s3, 5.0 * s4;
        beta2 << 0.0, 0.0, 2.0, 6.0 * s1, 12.0 * s2, 20.0 * s3;
        beta3 << 0.0, 0.0, 0.0, 6.0, 24.0 * s1, 60.0 * s2;
        beta4 << 0.0, 0.0, 0.0, 0.0, 24.0, 120 * s1;

        sigma = c.transpose() * beta0;
        dsigma = c.transpose() * beta1;
        ddsigma = c.transpose() * beta2;
        dddsigma = c.transpose() * beta3;

        int time_int_pena;
        if(overhalf && j == K)
          time_int_pena = 1;
        else 
          time_int_pena = -i;


        if(j == 0)
          omg_j = 0.5;
        else if(j == K)
          omg_j = T / delta_t_ - K + 0.5;
        else
          omg_j = 1.0;      


        // if(j == 0)
        //   omg_j = 0.5;
        // else if(j == K)
        // {
        //   omg_j = 0.5 * (T / delta_t_ - K + 1);
        // }
        // else if(j == K + 1)
        // {
        //   omg_j = 0.5 * (T / delta_t_ - K);
        // }
        // else
        //   omg_j = 1.0;

        z_h0 = dsigma.norm();
        z_h1 = ddsigma.transpose() * dsigma;
        z_h2 = dddsigma.transpose() * dsigma;
        z_h3 = ddsigma.transpose() * B_h * dsigma;

        // if ( z_h0 < 1e-4 )
        // {
        //   continue;
        // }

        vel2_reci = 1.0 / (z_h0 * z_h0);
        vel2_reci_e = 1.0 / (z_h0 * z_h0+epis);
        vel3_2_reci_e = vel2_reci_e * sqrt(vel2_reci_e);
        z_h0 = 1.0 / z_h0;
        z_h4 = z_h1 * vel2_reci;
        
        acc2 = z_h1 * z_h1 * vel2_reci;
        cur2 = z_h3 * z_h3 * (vel2_reci_e * vel2_reci_e * vel2_reci_e);
        cur = z_h3 * vel3_2_reci_e;

        violaCur = cur2 - max_cur_ * max_cur_;
        violaCurL = cur-max_cur_;
        violaCurR = -cur-max_cur_;

        ego_R << dsigma(0), -dsigma(1),
                dsigma(1), dsigma(0);
        ego_R = singul_ * ego_R * z_h0;

        Eigen::Matrix2d temp_a, temp_v;
        temp_a << ddsigma(0), -ddsigma(1),
                  ddsigma(1), ddsigma(0);
        temp_v << dsigma(0), -dsigma(1),
                  dsigma(1), dsigma(0);
        Eigen::Matrix2d R_dot = singul_ * (temp_a * z_h0 - temp_v * vel2_reci * z_h0 * z_h1);

        violaVel = 1.0 / vel2_reci - max_vel_ * max_vel_;
        violaAcc = acc2 - max_acc_ * max_acc_;

        if (violaVel > 0.0)
        {
          positiveSmoothedL1(violaVel, violaVelPena, violaVelPenaD);
          costs(2) += delta_t_ * omg_j * wei_feas_ * violaVelPena;
        }

        if (violaAcc > 0.0)
        {
          positiveSmoothedL1(violaAcc, violaAccPena, violaAccPenaD);
          costs(2) += delta_t_ * omg_j * wei_feas_ * violaAccPena;
        }      

        costs(1) += dynamicObsCost(omg_j, time_int_pena, constrain_pt_t, beta0, beta1, i, K, sigma, dsigma, ddsigma, ego_R, help_R, car);

      }

      int N = jerkOpt_container_debug[car].get_T1().size();
      double step, alpha;
      double approxcur2, approxviolaCur,approxviolaCurPenaD,approxviolaCurPena;    

      double omg;
      int i_dp = 0; // the index of constrain points
      double t = 0;
      int pointid = -1;

      for (int i = 0; i < N; ++i)
      {
        int K;
        if(i==0 || i==N-1){
          K = destraj_resolution_;
        }
        else{
          K = traj_resolution_;
        }
        const Eigen::Matrix<double, 6, 2> &c = jerkOpt_container_debug[car].get_b().block<6, 2>(i * 6, 0);
        step = jerkOpt_container_debug[car].get_T1()(i) / K; // T_i /k
        s1 = 0.0;

        for (int j = 0; j <= K; ++j)
        {
          s2 = s1 * s1;
          s3 = s2 * s1;
          s4 = s2 * s2;
          s5 = s4 * s1;
          beta0 << 1.0, s1, s2, s3, s4, s5;
          beta1 << 0.0, 1.0, 2.0 * s1, 3.0 * s2, 4.0 * s3, 5.0 * s4;
          beta2 << 0.0, 0.0, 2.0, 6.0 * s1, 12.0 * s2, 20.0 * s3;
          beta3 << 0.0, 0.0, 0.0, 6.0, 24.0 * s1, 60.0 * s2;
          beta4 << 0.0, 0.0, 0.0, 0.0, 24.0, 120 * s1;
          alpha = 1.0 / K * j;
          
          //update s1 for the next iteration
          s1 += step;
          pointid++;

          sigma = c.transpose() * beta0;
          dsigma = c.transpose() * beta1;
          ddsigma = c.transpose() * beta2;
          dddsigma = c.transpose() * beta3;
          ddddsigma = c.transpose() * beta4;
          
          // ctrl_points_.col(i_dp) = sigma;
          omg = (j == 0 || j == K) ? 0.5 : 1.0;

          // some help values
          
          z_h0 = dsigma.norm();
          z_h1 = ddsigma.transpose() * dsigma;
          z_h2 = dddsigma.transpose() * dsigma;
          z_h3 = ddsigma.transpose() * B_h * dsigma;
        
          if (j != K || (j == K && i == N - 1))
          {
            ++i_dp;
          }


          // add cost z_h0 = ||v||
          if ( z_h0 < 1e-4 || (j==0&&i==0) || (i==N-1&&j==K))
          {
            continue;
          }
          //avoid siguality

          vel2_reci = 1.0 / (z_h0 * z_h0);
          vel2_reci_e = 1.0 / (z_h0 * z_h0+epis);
          vel3_2_reci_e = vel2_reci_e * sqrt(vel2_reci_e);
          z_h0 = 1.0 / z_h0;

          z_h4 = z_h1 * vel2_reci;
          violaVel = 1.0 / vel2_reci - max_vel_ * max_vel_;
          acc2 = z_h1 * z_h1 * vel2_reci;
          cur2 = z_h3 * z_h3 * (vel2_reci_e * vel2_reci_e * vel2_reci_e);
          cur = z_h3 * vel3_2_reci_e;
          violaAcc = acc2 - max_acc_ * max_acc_;

          //@hzc: add feasibility with curvature
          violaCur = cur2 - max_cur_ * max_cur_;
          violaCurL = cur-max_cur_;
          violaCurR = -cur-max_cur_;

          ego_R << dsigma(0), -dsigma(1),
                  dsigma(1), dsigma(0);
          ego_R = singul_ * ego_R * z_h0;

          Eigen::Matrix2d temp_a, temp_v;
          temp_a << ddsigma(0), -ddsigma(1),
                    ddsigma(1), ddsigma(0);
          temp_v << dsigma(0), -dsigma(1),
                    dsigma(1), dsigma(0);
          Eigen::Matrix2d R_dot = singul_ * (temp_a * z_h0 - temp_v * vel2_reci * z_h0 * z_h1);

          /*violaCurL = cur-max_cur_;
          violaCurR = -cur-max_cur_;*/

          if(violaCurL > 0.0){
            positiveSmoothedL1(violaCurL, violaCurPenaL, violaCurPenaDL);
            costs(2) += omg * step * wei_feas_ * 10.0 * violaCurPenaL;
          }
          if(violaCurR > 0.0){
            positiveSmoothedL1(violaCurR, violaCurPenaR, violaCurPenaDR);
            costs(2) += omg * step * wei_feas_ * 10.0 * violaCurPenaR;
          }
        }
        t += jerkOpt_container_debug[car].get_T1()(i);
      }
    }
  }


  ///viola*, viola*Pena, viola*PenaD
  void PolyTrajOptimizer::positiveSmoothedL1(const double &x, double &f, double &df)
  {
        const double pe = 1.0e-4;
        const double half = 0.5 * pe;
        const double f3c = 1.0 / (pe * pe);
        const double f4c = -0.5 * f3c / pe;
        const double d2c = 3.0 * f3c;
        const double d3c = 4.0 * f4c;

        if (x < pe)
        {
            f = (f4c * x + f3c) * x * x * x;
            df = (d3c * x + d2c) * x * x;
        }
        else
        {
            f = x - half;
            df = 1.0;
        }
    //       df = x * x;
    // f = df *x;
    // df *= 3.0;
        return;
  }
  void PolyTrajOptimizer::positiveSmoothedL3(const double &x, double &f, double &df){
    df = x * x;
    f = df *x;
    df *= 3.0;
   

    return ;
  }

  // develop with signed distance
  // for current simulation, they add only vehicles with the same size.
  // in the future, more size can be added
  // 111
  double PolyTrajOptimizer::dynamicObsGradCostP(
                                              const double &omg_j,
                                              const int &time_int_pena,
                                              const double &t,               // current absolute time
                                              const Eigen::Matrix<double, 6, 1> &beta0,
                                              const Eigen::Matrix<double, 6, 1> &beta1,
                                              const int& pieceid,
                                              const int& j,
                                              const int& K,
                                              const Eigen::Vector2d &sigma, // the rear model
                                              const Eigen::Vector2d &dsigma,
                                              const Eigen::Vector2d &ddsigma,
                                              const Eigen::Matrix2d &ego_R,
                                              const Eigen::Matrix2d &help_R,
                                              std::vector<Eigen::VectorXd>  &gdTs,
                                              const int &cur_car_id)
  {
    

    int singul_ = 1;
    // int sur_singul = 1; //moving obstacles always move forward
    // if (surround_trajs_==NULL||surround_trajs_->size() < 1) return 0.0;
    //t means the cur-t of the constraint point
    Eigen::Matrix<double, 6, 2> gradViolaPc, gradViolaTopoc;
    double gradViolaPt, gradViolaTopot;
    // cout << "entered dynamic!!" << endl;
    double alpha = 100.0, d_min = surround_clearance_ + std::log(8.0) / alpha; // may have problems hzc

    double temp0 = dsigma.norm(); //  ||dsigma||_2
    double temp0_reci;
    if (temp0 != 0.0){
      temp0_reci = 1.0 / temp0;
    }else{
      temp0_reci = 0.0;
      ROS_ERROR("temp0_reci");
    }

    double temp3 = temp0_reci * temp0_reci; // ||dsigma||_2^2

    /*-------------prerequiste------------------*/
    int number_of_hyperplanes_of_ego_car = number_of_hyperplanes_of_ego_car_;
    int number_of_hyperplanes_of_surround_car = number_of_hyperplanes_of_surround_car_;
    std::vector<Eigen::Vector2d> vec_le = vec_le_;
    std::vector<Eigen::Vector2d> vec_lo = vec_lo_;
    // Eigen::Matrix2d ego_R_test;                     // Rotation matrix of the ego car
    // ego_R_test << dsigma(0), -dsigma(1),
    //               dsigma(1), dsigma(0);
    // ego_R_test = singul_ * temp0_reci * ego_R_test;
    /*------------------------------------------*/

    Eigen::Vector2d gradp,gradp2;
    Eigen::Vector2d gradp_hat, gradp2_hat;
    double gradt,grad_prev_t,gradt_hat;
    double totalPenalty = 0.0;
    double costp, violaDynamicObsPena, violaDynamicObsPenaD;
    double topo_activation, dynaObs_activation;
    double d_topo_activation, d_dynaObs_activation;

    // cout << "The number of swarm_traj_container is : " << swarm_traj_container_.size() << endl;

    for (size_t sur_id = 0; sur_id < cars_num_; sur_id++){
      if(sur_id == cur_car_id)
      {
        continue;
      }
      gradp.setZero();
      gradp2.setZero();
      gradp_hat.setZero();
      gradp2_hat.setZero();
      gradt = 0;
      gradt_hat = 0;
      grad_prev_t = 0;

      double pt_time;
      double constrain_t_now = t_now_ + t;
      
      plan_utils::Trajectory surround_segment = swarm_traj_container_.at(sur_id);
      pt_time = t;

      Eigen::Vector2d surround_p, surround_v, surround_a;

      surround_p = surround_segment.getPos(pt_time);
      surround_v = surround_segment.getdSigma(pt_time);
      surround_a = surround_segment.getddSigma(pt_time);
      int sur_singul = 1;
 
      double temp_sur0 = surround_v.norm();
      double temp_sur_reci0;
      if (temp_sur0 != 0.0)
      {
        
        temp_sur_reci0 = 1.0 / temp_sur0;
      }
      else
      {
        temp_sur_reci0 = 0.0;
        ROS_ERROR("temp_sur_reci0 = 0.0!");
      }

      // Eigen::Matrix2d surround_R_test = surround_trajs_->at(sur_id).traj.getR(pt_time);

      Eigen::Matrix2d surround_R_test;                // Rotation matrix of the surround dynamic car
      surround_R_test << surround_v(0), -surround_v(1),
                         surround_v(1), surround_v(0);
      surround_R_test = sur_singul * temp_sur_reci0 * surround_R_test; 

      bool too_long = false;


      // if((surround_p-sigma).norm()>car_length_ * 2.0){
      //   continue;
      // }


      int M_hat = jerkOpt_container[sur_id].get_N();            // piece num of the surround car
      Eigen::VectorXd T_vec_hat = jerkOpt_container[sur_id].get_T1(); //piece duration of the surround car
      double T_hat = T_vec_hat.sum();                           // total duration of the surround trajectory
      // double delta_T_hat = T_hat / M_hat;                    // duration of one piece of the surround trajectory
      int piece_id_hat = 0;                                     // locate the piece id of the surround trajectory
      double piece_start_time_hat = 0.0;
      for(piece_id_hat = 0; piece_id_hat < M_hat; piece_id_hat++)
      {
        if(pt_time > piece_start_time_hat && pt_time < piece_start_time_hat + T_vec_hat(piece_id_hat))
          break;
        piece_start_time_hat += T_vec_hat(piece_id_hat);
        // if(pt_time > piece_id_hat * delta_T_hat - 1e-3 && pt_time < (piece_id_hat + 1) * delta_T_hat + 1e-3)
        // {
        //   break;
        // }
      }
      int time_int_pena_hat;
      double t_hat;
      if(pt_time > T_hat - 1e-5)
      {
        too_long = true;
        piece_id_hat = M_hat - 1;
        time_int_pena_hat = 1;
        // t_hat = delta_T_hat;
        t_hat = T_vec_hat(piece_id_hat);
      }
      else
      {
        time_int_pena_hat = -1;
        // t_hat = pt_time - delta_T_hat * piece_id_hat;
        t_hat = pt_time - piece_start_time_hat;
      }
      double s1 = t_hat;
      double s2 = s1 * s1;
      double s3 = s2 * s1;
      double s4 = s2 * s2;
      double s5 = s3 * s2;

      Eigen::Matrix<double, 6, 1> beta0_hat, beta1_hat;
      beta0_hat << 1.0, s1, s2, s3, s4, s5;
      beta1_hat << 0.0, 1.0, 2.0 * s1, 3.0 * s2, 4.0 * s3, 5.0 * s4;

      if((surround_p-sigma).norm()>car_length_ * 2.0 /*|| too_long/*|| j < crossing_stamp(0) || j > crossing_stamp(1)*/){
        continue;
      }

      Eigen::VectorXd surround2ego_sum_exp_vec(number_of_hyperplanes_of_ego_car);
      Eigen::VectorXd d_U(number_of_hyperplanes_of_ego_car);
      std::vector<Eigen::Vector2d> ego_normal_vectors_vec;  ego_normal_vectors_vec.clear(); // This vector is used to store the normal vectors of each hyperplane of the ego car
      std::vector<Eigen::VectorXd> vec_d_Uo_e_vec; vec_d_Uo_e_vec.clear();
      std::vector<Eigen::Matrix2d> F_delta_le_vec;  F_delta_le_vec.clear(); // This vector stores the F(delta_le) which is later used in the gradient calculation
      std::vector<Eigen::Matrix2d> F_le_vec;  F_le_vec.clear(); // This vector stores the F(le) which is later used in the gradient calcualtion
      for(int e = 0; e < number_of_hyperplanes_of_ego_car; e++)
      {
        Eigen::Vector2d le = vec_le[e];
        Eigen::Vector2d delta_le = vec_le[e + 1] - vec_le[e];

        double delta_le_norm = delta_le.norm();
        double delta_le_norm_inverse = 1 / delta_le_norm;

        /*--------------calculate F(delta_le) below-----------------*/
        Eigen::Matrix2d temp_l_Bl;
        temp_l_Bl << delta_le(0), -delta_le(1),  //[l, Bl] in F(l)
                     delta_le(1), delta_le(0);
        Eigen::Matrix2d F_delta_le = singul_ * temp_l_Bl.transpose() * temp0_reci - dsigma * (ego_R * delta_le).transpose() * temp3;
        F_delta_le_vec.push_back(F_delta_le);
        /*----------------------------------------------------------*/

        /*-----------------calculate F(le) below--------------------*/
        temp_l_Bl << le(0), -le(1),
                     le(1), le(0);
        Eigen::Matrix2d F_le = singul_ * temp_l_Bl.transpose() * temp0_reci - dsigma * (ego_R * le).transpose() * temp3;
        F_le_vec.push_back(F_le);
        /*----------------------------------------------------------*/

        Eigen::VectorXd d_Uo_e_vec(number_of_hyperplanes_of_surround_car); // vector stores the d_Uo_e in the paper which is later put into the lse function

        Eigen::Vector2d H_tilde = B_h * ego_R * delta_le * delta_le_norm_inverse; 
        ego_normal_vectors_vec.push_back(H_tilde);
        double d_U_e_tilde = H_tilde.transpose() * (surround_p - sigma - ego_R * le);

        for(int o = 0; o < number_of_hyperplanes_of_surround_car; o++)
        {
          Eigen::Vector2d lo = vec_lo[o];
          double d_Uo_e = H_tilde.transpose() * surround_R_test * lo;
          d_Uo_e_vec(o) = d_Uo_e;
        }

        double exp_sum_d_Uo_e;
        double d_U_e = log_sum_exp(-alpha, d_Uo_e_vec, exp_sum_d_Uo_e) + d_U_e_tilde;
        d_U(e) = d_U_e;

        vec_d_Uo_e_vec.push_back(d_Uo_e_vec);

        // This vector stores the exp sum of the d_Uo_e, because lse' = sum(d_Uo_e / exp_sum_d_Uo_e)
        surround2ego_sum_exp_vec(e) = exp_sum_d_Uo_e;
      }


      Eigen::VectorXd ego2surround_sum_exp_vec(number_of_hyperplanes_of_surround_car);
      Eigen::VectorXd d_E(number_of_hyperplanes_of_surround_car);
      std::vector<Eigen::Vector2d> surround_normal_vectors_vec;  surround_normal_vectors_vec.clear(); // This vector is used to store the normal vectors of each hyperplane of the surround car
      std::vector<Eigen::VectorXd> vec_d_Ee_o_vec; vec_d_Ee_o_vec.clear();
      std::vector<Eigen::Matrix2d> F_delta_lo_vec;  F_delta_lo_vec.clear(); // This vector stores the F(delta_lo) which is later used in the gradient calculation
      std::vector<Eigen::Matrix2d> F_lo_vec;  F_lo_vec.clear(); // This vector stores the F(lo) which is later used in the gradient calcualtion
      for(int o = 0; o < number_of_hyperplanes_of_surround_car; o++)
      {
        Eigen::Vector2d lo = vec_lo[o];
        Eigen::Vector2d delta_lo = vec_lo[o + 1] - vec_lo[o];

        double delta_lo_norm = delta_lo.norm();
        double delta_lo_norm_inverse = 1 / delta_lo_norm;

        /*---------------calculate F(delta_lo) below---------------*/
        Eigen::Matrix2d temp_l_Bl;
        temp_l_Bl << delta_lo(0), -delta_lo(1),
                     delta_lo(1), delta_lo(0);
        Eigen::Matrix2d F_delta_lo = singul_ * temp_l_Bl.transpose() / surround_v.norm() - surround_v * (surround_R_test * delta_lo).transpose() / pow(surround_v.norm(), 2);
        F_delta_lo_vec.push_back(F_delta_lo);
        /*---------------------------------------------------------*/

        /*---------------calculate F(lo) below-----------------*/
        temp_l_Bl << lo(0), -lo(1),
                     lo(1), lo(0);
        Eigen::Matrix2d F_lo = singul_ * temp_l_Bl.transpose() / surround_v.norm() - surround_v * (surround_R_test * lo).transpose() / pow(surround_v.norm(), 2);
        F_lo_vec.push_back(F_lo);
        /*-----------------------------------------------------*/

        Eigen::VectorXd d_Ee_o_vec(number_of_hyperplanes_of_ego_car); // vector stores the d_Ee_o in the paper which is later put into the lse function

        Eigen::Vector2d H_tilde = B_h * surround_R_test * delta_lo * delta_lo_norm_inverse;
        surround_normal_vectors_vec.push_back(H_tilde);
        double d_E_o_tilde = H_tilde.transpose() * (sigma - surround_p - surround_R_test * lo);

        for(int e = 0; e < number_of_hyperplanes_of_ego_car; e++)
        {
          Eigen::Vector2d le = vec_le[e];
          double d_Ee_o = H_tilde.transpose() * ego_R * le;
          d_Ee_o_vec(e) = d_Ee_o;
        }
        
        double exp_sum_d_Ee_o;
        double d_E_o = log_sum_exp(-alpha, d_Ee_o_vec, exp_sum_d_Ee_o) + d_E_o_tilde;
        d_E(o) = d_E_o;

        vec_d_Ee_o_vec.push_back(d_Ee_o_vec);

        ego2surround_sum_exp_vec(o) = exp_sum_d_Ee_o;
      }

      Eigen::VectorXd d_test(number_of_hyperplanes_of_ego_car + number_of_hyperplanes_of_surround_car);
      d_test << d_U, d_E;

      double exp_sum_d = 0;
      double d_value_test = d_min - log_sum_exp(alpha, d_test, exp_sum_d); 
      costp = d_value_test;

      if(costp <= 0) continue;
      positiveSmoothedL1(costp, violaDynamicObsPena, violaDynamicObsPenaD);
      // !!!!!!!!!!!!!!!!!This line is later put out!!!!!!!!!!!!!!!!
      totalPenalty += omg_j * delta_t_ * wei_surround_ * violaDynamicObsPena;


      /*---------------This part calculates the parital G over partial sigma and sigma_hat-----------------*/
      Eigen::Vector2d partial_G_over_partial_sigma(0.0, 0.0); 
      Eigen::Vector2d partial_G_over_partial_sigma_hat(0.0, 0.0);
      for(int e = 0; e < number_of_hyperplanes_of_ego_car; e++)
      {
        Eigen::Vector2d partial_d_U_e_tilde_over_partial_sigma = - ego_normal_vectors_vec[e];
        Eigen::Vector2d partial_d_U_e_tilde_over_partial_sigma_hat = ego_normal_vectors_vec[e];
        partial_G_over_partial_sigma -= d_test(e) / exp_sum_d * partial_d_U_e_tilde_over_partial_sigma;
        partial_G_over_partial_sigma_hat -= d_test(e) / exp_sum_d * partial_d_U_e_tilde_over_partial_sigma_hat;
        // d_test(e) / exp_sum_d  is the derivative of the lse(alpha > 0) function
      }
      for(int o = 0; o < number_of_hyperplanes_of_surround_car; o++)
      {
        Eigen::Vector2d partial_d_E_o_tilde_over_partial_sigma = surround_normal_vectors_vec[o];
        Eigen::Vector2d partial_d_E_o_tilde_over_partial_sigma_hat = - surround_normal_vectors_vec[o];
        partial_G_over_partial_sigma -= d_test(o + number_of_hyperplanes_of_ego_car) / exp_sum_d * partial_d_E_o_tilde_over_partial_sigma;
        partial_G_over_partial_sigma_hat -= d_test(o + number_of_hyperplanes_of_ego_car) / exp_sum_d * partial_d_E_o_tilde_over_partial_sigma_hat;
        // d_test(o) / exp_sum_d  is the derivative of the lse(alpha > 0) function
      }
      /*--------------------------------------------------------------------------------------*/


      /*-------------This part calculates the partial G over partial sigma_dot and sigma_dot_hat----------------*/
      Eigen::Vector2d partial_G_over_partial_dsigma(0.0, 0.0);
      Eigen::Vector2d partial_G_over_partial_dsigma_hat(0.0, 0.0);
      for(int e = 0; e < number_of_hyperplanes_of_ego_car; e++)
      {
        Eigen::Matrix2d F_delta_le = F_delta_le_vec[e];
        Eigen::Matrix2d F_le = F_le_vec[e];
        Eigen::Vector2d le = vec_le[e];
        Eigen::Vector2d delta_le = vec_le[e + 1] - vec_le[e];
        double d_Uo_e_exp_sum = surround2ego_sum_exp_vec(e);

        Eigen::Vector2d partial_d_U_e_tilde_over_partial_dsigma 
              = (F_delta_le * B_h * (-surround_p + sigma + ego_R * le) - F_le * B_h * ego_R * delta_le) / delta_le.norm();
                //  = F_delta_le * B_h * sigma / (delta_le.norm());

        Eigen::Vector2d partial_d_U_e_over_partial_dsigma = partial_d_U_e_tilde_over_partial_dsigma;
        Eigen::Vector2d partial_d_U_e_over_partial_dsigma_hat(0.0, 0.0);
        for(int o = 0; o < number_of_hyperplanes_of_surround_car; o++)
        {
          double d_Uo_e = vec_d_Uo_e_vec[e](o);
          Eigen::Matrix2d F_lo = F_lo_vec[o];
          Eigen::Vector2d lo = vec_lo[o];

          Eigen::Vector2d partial_d_Uo_e_over_partial_dsigma 
                      = F_delta_le * B_h.transpose() * (surround_R_test * lo) / (delta_le.norm());
          Eigen::Vector2d partial_d_Uo_e_over_partial_dsigma_hat
                      = F_lo * B_h * ego_R * delta_le / (delta_le.norm()); 

          partial_d_U_e_over_partial_dsigma += d_Uo_e / d_Uo_e_exp_sum * partial_d_Uo_e_over_partial_dsigma;
          partial_d_U_e_over_partial_dsigma_hat +=  d_Uo_e / d_Uo_e_exp_sum * partial_d_Uo_e_over_partial_dsigma_hat;
        }

        partial_G_over_partial_dsigma -= d_test(e) / exp_sum_d * partial_d_U_e_over_partial_dsigma;
        partial_G_over_partial_dsigma_hat -= d_test(e) / exp_sum_d * partial_d_U_e_over_partial_dsigma_hat;
      }

      for(int o = 0; o < number_of_hyperplanes_of_surround_car; o++)
      {
        Eigen::Matrix2d F_delta_lo = F_delta_lo_vec[o];
        Eigen::Matrix2d F_lo = F_lo_vec[o];
        Eigen::Vector2d lo = vec_lo[o];
        Eigen::Vector2d delta_lo = vec_lo[o + 1] - vec_lo[o];
        double d_Ee_o_exp_sum = ego2surround_sum_exp_vec(o);

        Eigen::Vector2d partial_d_E_o_tilde_over_partial_dsigma_hat
              = - F_delta_lo * B_h * (sigma - surround_p) / delta_lo.norm();

        Eigen::Vector2d partial_d_E_o_over_partial_dsigma(0.0, 0.0);
        Eigen::Vector2d partial_d_E_o_over_partial_dsigma_hat = partial_d_E_o_tilde_over_partial_dsigma_hat;
        for(int e = 0; e < number_of_hyperplanes_of_ego_car; e++)
        {
          double d_Ee_o = vec_d_Ee_o_vec[o](e);
          Eigen::Matrix2d F_le = F_le_vec[e];
          Eigen::Vector2d le = vec_le[e];

          Eigen::Vector2d partial_d_Ee_o_over_partial_dsigma
                                = F_le * B_h * surround_R_test * delta_lo / (delta_lo.norm());
          Eigen::Vector2d partial_d_Ee_o_over_partial_dsigma_hat
                                = F_delta_lo * B_h.transpose() * ego_R * le / delta_lo.norm();

          partial_d_E_o_over_partial_dsigma += d_Ee_o / d_Ee_o_exp_sum * partial_d_Ee_o_over_partial_dsigma;
          partial_d_E_o_over_partial_dsigma_hat += d_Ee_o / d_Ee_o_exp_sum * partial_d_Ee_o_over_partial_dsigma_hat;
        }

        partial_G_over_partial_dsigma -= d_test(o + number_of_hyperplanes_of_ego_car) / exp_sum_d * partial_d_E_o_over_partial_dsigma;
        partial_G_over_partial_dsigma_hat -= d_test(o + number_of_hyperplanes_of_ego_car) / exp_sum_d * partial_d_E_o_over_partial_dsigma_hat;
      }
      /*-----------------------------------------------------------------------------------------------------*/


      /*-------------This part calculates the partial G over partial t_bar and t_hat--------------------*/
      Eigen::Matrix<double, 1, 1> partial_G_over_partial_t_bar_mat
                = partial_G_over_partial_sigma.transpose() * dsigma + partial_G_over_partial_dsigma.transpose() * ddsigma;
      double partial_G_over_partial_t_bar = partial_G_over_partial_t_bar_mat(0, 0);

      Eigen::Matrix<double, 1, 1> partial_G_over_partial_t_hat_mat
                = partial_G_over_partial_sigma_hat.transpose() * surround_v + partial_G_over_partial_dsigma_hat.transpose() * surround_a;
      double partial_G_over_partial_t_hat = partial_G_over_partial_t_hat_mat(0, 0);
      // Even though partial G over partial t_bar is a double, the calculation is still a 1*1 matrix
      /*--------------------------------------------------------------------------------------*/

      // gradients to the ego car
      gradp = partial_G_over_partial_sigma;
      gradp2 = partial_G_over_partial_dsigma;
      gradt = partial_G_over_partial_t_bar;
      // grad_prev_t = partial_G_over_partial_t_hat;

      gradViolaPc = beta0 * gradp.transpose() + beta1 * gradp2.transpose();
      gradViolaPt = gradt;
      jerkOpt_container[cur_car_id].get_gdC().block<6, 2>(pieceid * 6, 0) += omg_j * delta_t_ * wei_surround_ * violaDynamicObsPenaD * gradViolaPc; // j gradient to c
      if(time_int_pena > 0)
        gdTs[cur_car_id](pieceid) += omg_j * delta_t_ * wei_surround_ * violaDynamicObsPenaD * gradViolaPt * time_int_pena;                     // j gradient to t
      else if(time_int_pena < 0)
      {
        for(int id = 0; id < pieceid; id++)
          gdTs[cur_car_id](id) += omg_j * delta_t_ * wei_surround_ * violaDynamicObsPenaD * gradViolaPt * time_int_pena;                     // j gradient to t
      }
      // gdTs[cur_car_id](pieceid) += omg_j * delta_t_ * wei_surround_ * violaDynamicObsPenaD * gradViolaPt * time_int_pena;                     // j gradient to t

      // gradients to the surround cars

      // Eigen::Vector2d gradp_hat, gradp2_hat;
      // double gradt_hat = partial_G_over_partial_t_hat;
      gradt_hat = partial_G_over_partial_t_hat;
      gradp_hat = partial_G_over_partial_sigma_hat;
      gradp2_hat = partial_G_over_partial_dsigma_hat;

      Eigen::Matrix<double, 6, 2> gradViolaPc_hat = beta0_hat * gradp_hat.transpose() + beta1_hat * gradp2_hat.transpose();
      double gradViolaPt_hat = gradt_hat;
      jerkOpt_container[sur_id].get_gdC().block<6, 2>(piece_id_hat * 6, 0) += omg_j * delta_t_ * wei_surround_ * violaDynamicObsPenaD * gradViolaPc_hat;
      if(time_int_pena_hat > 0)
        gdTs[sur_id](piece_id_hat) += omg_j * delta_t_ * wei_surround_ * violaDynamicObsPenaD * gradViolaPt_hat * time_int_pena_hat;
      else if(time_int_pena_hat < 0)
      {
        for(int id = 0; id < piece_id_hat; id++)
          gdTs[sur_id](id) += omg_j * delta_t_ * wei_surround_ * violaDynamicObsPenaD * gradViolaPt_hat * time_int_pena_hat;
      }
      // gdTs[sur_id](piece_id_hat) += omg_j * delta_t_ * wei_surround_ * violaDynamicObsPenaD * gradViolaPt_hat * time_int_pena_hat;

    }
    return totalPenalty;
  }

  double PolyTrajOptimizer::dynamicObsCost(
                                            const double &omg_j,
                                            const int &time_int_pena,
                                            const double &t,               // current absolute time
                                            const Eigen::Matrix<double, 6, 1> &beta0,
                                            const Eigen::Matrix<double, 6, 1> &beta1,
                                            const int& pieceid,
                                            const int& K,
                                            const Eigen::Vector2d &sigma, // the rear model
                                            const Eigen::Vector2d &dsigma,
                                            const Eigen::Vector2d &ddsigma,
                                            const Eigen::Matrix2d &ego_R,
                                            const Eigen::Matrix2d &help_R,
                                            const int &cur_car_id)
  {
    int singul_ = 1;
    double alpha = 100.0, d_min = surround_clearance_ + std::log(8.0) / alpha;

    double temp0 = dsigma.norm(); //  ||dsigma||_2
    double temp0_reci;
    if (temp0 != 0.0){
      temp0_reci = 1.0 / temp0;
    }else{
      temp0_reci = 0.0;
      ROS_ERROR("temp0_reci");
    }

    double temp3 = temp0_reci * temp0_reci; // ||dsigma||_2^2

    /*-------------prerequiste------------------*/
    int number_of_hyperplanes_of_ego_car = number_of_hyperplanes_of_ego_car_;
    int number_of_hyperplanes_of_surround_car = number_of_hyperplanes_of_surround_car_;
    std::vector<Eigen::Vector2d> vec_le = vec_le_;
    std::vector<Eigen::Vector2d> vec_lo = vec_lo_;
    // Eigen::Matrix2d ego_R_test;                     // Rotation matrix of the ego car
    // ego_R_test << dsigma(0), -dsigma(1),
    //               dsigma(1), dsigma(0);
    // ego_R_test = singul_ * temp0_reci * ego_R_test;
    /*------------------------------------------*/

    double totalPenalty = 0.0;
    double costp,violaDynamicObsPena,violaDynamicObsPenaD;

    for (size_t sur_id = 0; sur_id < cars_num_; sur_id++){
      if(sur_id == cur_car_id)
      {
        continue;
      }

      double pt_time;
      double constrain_t_now = t_now_ + t;
      
      plan_utils::Trajectory surround_segment = swarm_traj_container_debug_.at(sur_id);
      pt_time = t;

      Eigen::Vector2d surround_p, surround_v, surround_a;

      surround_p = surround_segment.getPos(pt_time);


      if((surround_p-sigma).norm()>car_length_ * 2.0){
        continue;
      }

      surround_v = surround_segment.getdSigma(pt_time);
      surround_a = surround_segment.getddSigma(pt_time);
      int sur_singul = 1;
 
      double temp_sur0 = surround_v.norm();
      double temp_sur_reci0;
      if (temp_sur0 != 0.0)
      {
        
        temp_sur_reci0 = 1.0 / temp_sur0;
      }
      else
      {
        temp_sur_reci0 = 0.0;
        ROS_ERROR("temp_sur_reci0 = 0.0!");
      }

      // Eigen::Matrix2d surround_R_test = surround_trajs_->at(sur_id).traj.getR(pt_time);

      Eigen::Matrix2d surround_R_test;                // Rotation matrix of the surround dynamic car
      surround_R_test << surround_v(0), -surround_v(1),
                         surround_v(1), surround_v(0);
      surround_R_test = sur_singul * temp_sur_reci0 * surround_R_test; 


      Eigen::VectorXd surround2ego_sum_exp_vec(number_of_hyperplanes_of_ego_car);
      Eigen::VectorXd d_U(number_of_hyperplanes_of_ego_car);
      std::vector<Eigen::Vector2d> ego_normal_vectors_vec;  ego_normal_vectors_vec.clear(); // This vector is used to store the normal vectors of each hyperplane of the ego car
      std::vector<Eigen::VectorXd> vec_d_Uo_e_vec; vec_d_Uo_e_vec.clear();
      std::vector<Eigen::Matrix2d> F_delta_le_vec;  F_delta_le_vec.clear(); // This vector stores the F(delta_le) which is later used in the gradient calculation
      std::vector<Eigen::Matrix2d> F_le_vec;  F_le_vec.clear(); // This vector stores the F(le) which is later used in the gradient calcualtion
      for(int e = 0; e < number_of_hyperplanes_of_ego_car; e++)
      {
        Eigen::Vector2d le = vec_le[e];
        Eigen::Vector2d delta_le = vec_le[e + 1] - vec_le[e];

        double delta_le_norm = delta_le.norm();
        double delta_le_norm_inverse = 1 / delta_le_norm;

        /*--------------calculate F(delta_le) below-----------------*/
        Eigen::Matrix2d temp_l_Bl;
        temp_l_Bl << delta_le(0), -delta_le(1),  //[l, Bl] in F(l)
                     delta_le(1), delta_le(0);
        Eigen::Matrix2d F_delta_le = singul_ * temp_l_Bl.transpose() * temp0_reci - dsigma * (ego_R * delta_le).transpose() * temp3;
        F_delta_le_vec.push_back(F_delta_le);
        /*----------------------------------------------------------*/

        /*-----------------calculate F(le) below--------------------*/
        temp_l_Bl << le(0), -le(1),
                     le(1), le(0);
        Eigen::Matrix2d F_le = singul_ * temp_l_Bl.transpose() * temp0_reci - dsigma * (ego_R * le).transpose() * temp3;
        F_le_vec.push_back(F_le);
        /*----------------------------------------------------------*/

        Eigen::VectorXd d_Uo_e_vec(number_of_hyperplanes_of_surround_car); // vector stores the d_Uo_e in the paper which is later put into the lse function

        Eigen::Vector2d H_tilde = B_h * ego_R * delta_le * delta_le_norm_inverse; 
        ego_normal_vectors_vec.push_back(H_tilde);
        double d_U_e_tilde = H_tilde.transpose() * (surround_p - sigma - ego_R * le);

        for(int o = 0; o < number_of_hyperplanes_of_surround_car; o++)
        {
          Eigen::Vector2d lo = vec_lo[o];
          double d_Uo_e = H_tilde.transpose() * surround_R_test * lo;
          d_Uo_e_vec(o) = d_Uo_e;
        }

        double exp_sum_d_Uo_e;
        double d_U_e = log_sum_exp(-alpha, d_Uo_e_vec, exp_sum_d_Uo_e) + d_U_e_tilde;
        d_U(e) = d_U_e;

        vec_d_Uo_e_vec.push_back(d_Uo_e_vec);

        // This vector stores the exp sum of the d_Uo_e, because lse' = sum(d_Uo_e / exp_sum_d_Uo_e)
        surround2ego_sum_exp_vec(e) = exp_sum_d_Uo_e;
      }


      Eigen::VectorXd ego2surround_sum_exp_vec(number_of_hyperplanes_of_surround_car);
      Eigen::VectorXd d_E(number_of_hyperplanes_of_surround_car);
      std::vector<Eigen::Vector2d> surround_normal_vectors_vec;  surround_normal_vectors_vec.clear(); // This vector is used to store the normal vectors of each hyperplane of the surround car
      std::vector<Eigen::VectorXd> vec_d_Ee_o_vec; vec_d_Ee_o_vec.clear();
      std::vector<Eigen::Matrix2d> F_delta_lo_vec;  F_delta_lo_vec.clear(); // This vector stores the F(delta_lo) which is later used in the gradient calculation
      std::vector<Eigen::Matrix2d> F_lo_vec;  F_lo_vec.clear(); // This vector stores the F(lo) which is later used in the gradient calcualtion
      for(int o = 0; o < number_of_hyperplanes_of_surround_car; o++)
      {
        Eigen::Vector2d lo = vec_lo[o];
        Eigen::Vector2d delta_lo = vec_lo[o + 1] - vec_lo[o];

        double delta_lo_norm = delta_lo.norm();
        double delta_lo_norm_inverse = 1 / delta_lo_norm;

        /*---------------calculate F(delta_lo) below---------------*/
        Eigen::Matrix2d temp_l_Bl;
        temp_l_Bl << delta_lo(0), -delta_lo(1),
                     delta_lo(1), delta_lo(0);
        Eigen::Matrix2d F_delta_lo = singul_ * temp_l_Bl.transpose() / surround_v.norm() - surround_v * (surround_R_test * delta_lo).transpose() / pow(surround_v.norm(), 2);
        F_delta_lo_vec.push_back(F_delta_lo);
        /*---------------------------------------------------------*/

        /*---------------calculate F(lo) below-----------------*/
        temp_l_Bl << lo(0), -lo(1),
                     lo(1), lo(0);
        Eigen::Matrix2d F_lo = singul_ * temp_l_Bl.transpose() / surround_v.norm() - surround_v * (surround_R_test * lo).transpose() / pow(surround_v.norm(), 2);
        F_lo_vec.push_back(F_lo);
        /*-----------------------------------------------------*/

        Eigen::VectorXd d_Ee_o_vec(number_of_hyperplanes_of_ego_car); // vector stores the d_Ee_o in the paper which is later put into the lse function

        Eigen::Vector2d H_tilde = B_h * surround_R_test * delta_lo * delta_lo_norm_inverse;
        surround_normal_vectors_vec.push_back(H_tilde);
        double d_E_o_tilde = H_tilde.transpose() * (sigma - surround_p - surround_R_test * lo);

        for(int e = 0; e < number_of_hyperplanes_of_ego_car; e++)
        {
          Eigen::Vector2d le = vec_le[e];
          double d_Ee_o = H_tilde.transpose() * ego_R * le;
          d_Ee_o_vec(e) = d_Ee_o;
        }
        
        double exp_sum_d_Ee_o;
        double d_E_o = log_sum_exp(-alpha, d_Ee_o_vec, exp_sum_d_Ee_o) + d_E_o_tilde;
        d_E(o) = d_E_o;

        vec_d_Ee_o_vec.push_back(d_Ee_o_vec);

        ego2surround_sum_exp_vec(o) = exp_sum_d_Ee_o;
      }

      Eigen::VectorXd d_test(number_of_hyperplanes_of_ego_car + number_of_hyperplanes_of_surround_car);
      d_test << d_U, d_E;

      double exp_sum_d = 0;
      double d_value_test = d_min - log_sum_exp(alpha, d_test, exp_sum_d); 
      costp = d_value_test;

      if(costp <= 0) continue;
      positiveSmoothedL1(costp, violaDynamicObsPena, violaDynamicObsPenaD);
      // !!!!!!!!!!!!!!!!!This line is later put out!!!!!!!!!!!!!!!!
      totalPenalty += omg_j * delta_t_ * wei_surround_ * violaDynamicObsPena;

    }
    return totalPenalty;



  }

  double PolyTrajOptimizer::log_sum_exp(double alpha, Eigen::VectorXd &all_dists, double &exp_sum)
  {
    // all_dists will be std::exp(alpha * (all_dists(j) - d_max));
    double d_0;
    if (alpha > 0)
    {
      d_0 = all_dists.maxCoeff();
    }
    else
    {
      d_0 = all_dists.minCoeff();
    }

    exp_sum = 0;
    for (unsigned int j = 0; j < all_dists.size(); j++)
    {
      all_dists(j) = std::exp(alpha * (all_dists(j) - d_0));
      exp_sum += all_dists(j);
    }

    return std::log(exp_sum) / alpha + d_0;
  }

  void PolyTrajOptimizer::init(ros::NodeHandle& nh)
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
      nh_.param("/optimizing/traj_resolution", traj_resolution_, 8);
      nh_.param("/optimizing/des_traj_resolution", destraj_resolution_, 20);
      nh_.param("/optimizing/wei_sta_obs", wei_obs_, 7000.0);
      // nh_.param("/optimizing/wei_dyn_obs", wei_surround_, 20000.0);
      nh_.param("/optimizing/wei_feas", wei_feas_, 1000.0);
      // nh_.param("/optimizing/wei_topo", wei_topo_, 20000.0);
      nh_.param("/optimizing/wei_uniform", wei_uniform_, 000.0);
      nh_.param("/optimizing/wei_sqrvar", wei_sqrvar_, 100.0);
      nh_.param("/optimizing/wei_time", wei_time_, 100.0);

      /* two-stage optimization parameters */
      nh_.param("/optimizing/wei_surround_stage1", wei_surround_stage1_, 0.0);
      nh_.param("/optimizing/wei_topo_stage1", wei_topo_stage1_, 3000.0);
      nh_.param("/optimizing/wei_surround_stage2", wei_surround_stage2_, 40000.0);
      nh_.param("/optimizing/wei_topo_stage2", wei_topo_stage2_, 40000.0);
      nh_.param("/optimizing/dyn_obs_clearance", surround_clearance_, 1.0);
      nh_.param("/optimizing/max_vel", max_vel_, 6.0);
      nh_.param("/optimizing/min_vel", min_vel_, -6.0);
      nh_.param("/optimizing/max_acc", max_acc_, 5.0);
      nh_.param("/optimizing/min_acc", min_acc_, -5.0);
      nh_.param("/optimizing/max_cur", max_cur_, 0.350877);
      nh_.param("/optimizing/half_margin", half_margin, 0.25);

      nh_.getParam("/cars_num", cars_num_);
      cout<<"cars_num: "<<cars_num_<<endl;
      // nh_.param("vehicle/car_id", car_id_, 0);
      nh_.getParam("/car_length", car_length_);
      nh_.getParam("/car_width", car_width_);
      nh_.getParam("/car_d_cr", car_d_cr_);
      nh_.getParam("/wheelbase", car_wheelbase_);

      decision_int_vector_.resize(cars_num_ * cars_num_);
      std::fill(decision_int_vector_.begin(), decision_int_vector_.end(), 0);
      nh_.param("/decision_int", decision_int_vector_, decision_int_vector_);

      decision_int_matrix_.resize(cars_num_, cars_num_);
      for(int i = 0; i < cars_num_; i++)
        for(int j = 0; j < cars_num_; j++)
        {
          int ctns = i * cars_num_ + j;
          decision_int_matrix_(i, j) = decision_int_vector_[ctns];
        }

      t_star_vector_.resize((cars_num_ * (cars_num_ - 1)) / 2);
      // for(int i = 0; i < cars_num_; i++)
      // {
      //   cout << "decision int row: " << decision_int_matrix_.row(i) << endl;
      // }

      // cout << "decision int vector size: " << decision_int_vector_.size() << endl;
      // for(int i = 0; i < cars_num_ * cars_num_; i++)
      //   cout << "decision int variables: " << decision_int_vector_[i] << endl;

      B_h << 0, -1,
             1, 0;
      delta_t_ = 0.2;

      vec_OptimizeVariables_.resize(cars_num_);
      if_received_vec_.resize(cars_num_);
      for(int i = 0; i < cars_num_; i++)
      {
        if_received_vec_[i] = false;
        Variable_Ptr var = new OptimizeVariables;
        var->car_id = i;
        var->iter_num = 0;
        vec_OptimizeVariables_.at(i) = var;
      }

      rec_OptimizeVariables_.resize(cars_num_);
      for(int i = 0; i < cars_num_; i++)
      {
        rec_OptimizeVariables_[i].resize(cars_num_);
        for(int j = 0; j < cars_num_; j++)
        {
          Variable_Ptr var = new OptimizeVariables;
          var->car_id = j;
          var->iter_num = 0;
          rec_OptimizeVariables_[i][j] = var;
        }
      }

      swarm_traj_container_.resize(cars_num_);
      swarm_traj_container_debug_.resize(cars_num_);

      car_width_ += 2 * half_margin;
      car_length_ += 2 * half_margin;

      double half_wid = 0.5 * car_width_;
      double half_len = 0.5 * car_length_;

      lz_set_.push_back(Eigen::Vector2d(  half_len,  half_wid));
      lz_set_.push_back(Eigen::Vector2d(- half_len,  half_wid));
      lz_set_.push_back(Eigen::Vector2d(  half_len, -half_wid));
      lz_set_.push_back(Eigen::Vector2d(- half_len, -half_wid));
    
      Eigen::Vector2d le_1, le_2, le_3, le_4;        // vertexs of the ego car in the body frame
      Eigen::Vector2d lo_1, lo_2, lo_3, lo_4;        // vertexs of the surround car in the body frame
      vec_le_.clear(); vec_lo_.clear();
      le_1 << car_d_cr_ + car_length_ / 2.0, car_width_ / 2.0;
      le_2 << car_d_cr_ + car_length_ / 2.0, -car_width_ / 2.0;
      le_3 << car_d_cr_ - car_length_ / 2.0, -car_width_ / 2.0;
      le_4 << car_d_cr_ - car_length_ / 2.0, car_width_ / 2.0;
      lo_1 = le_1; lo_2 = le_2; lo_3 = le_3; lo_4 = le_4;

      // attention here! These vectors store one more of the vertexs! The vertexs are stored Clockwise！
      vec_le_.push_back(le_1); vec_le_.push_back(le_2); vec_le_.push_back(le_3); vec_le_.push_back(le_4); 
      vec_le_.push_back(le_1); // !!!!!
      vec_lo_.push_back(lo_1); vec_lo_.push_back(lo_2); vec_lo_.push_back(lo_3); vec_lo_.push_back(lo_4); 
      vec_lo_.push_back(lo_1); // !!!!!   

      number_of_hyperplanes_of_ego_car_ = vec_le_.size() - 1;
      number_of_hyperplanes_of_surround_car_ = vec_lo_.size() - 1;  

      // debugGradPathPub_ = nh_.advertise<nav_msgs::Path>("vis/car_"+to_string(car_id_)+"gradualTraj", 10); // for debugging and visualization
      debugGradPathPub_ = nh_.advertise<visualization_msgs::MarkerArray>("vis/unified_trajectories", 10); // for debugging and visualization
      debugCrossPointPub_ = nh_.advertise<visualization_msgs::Marker>("vis/car_"+to_string(car_id_)+"crossPoints", 10);
      TrajPathPub_ = nh_.advertise<swarm_bridge::Trajectory>("/broadcast_traj_from_planner", 1000); // for swarm communication
      swarm_traj_sub_ = nh_.subscribe("/broadcast_traj_to_planner", 1000, &PolyTrajOptimizer::SwarmTrajCallback, this);

  }
  
  void PolyTrajOptimizer::publishTrajVariables()
  {
    swarm_bridge::Trajectory traj_msg;
    traj_msg.traj_type = 1;
    traj_msg.car_id = car_id_;
    traj_msg.iter_num = cur_iter_num_;
    for(int id = 0; id < cars_num_; id++)
    {
      if(id != car_id_ && cur_iter_num_ == 0)
        continue;
      
      swarm_bridge::SingleMinco sm;
      Eigen::MatrixXd poses = vec_OptimizeVariables_[id]->inner_points;
      Eigen::VectorXd ts = vec_OptimizeVariables_[id]->durations;
      int direction = 1;
      Eigen::MatrixXd init = vec_OptimizeVariables_[id]->start_state;
      Eigen::MatrixXd fina = vec_OptimizeVariables_[id]->final_state;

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

      sm.reverse = false; 
      sm.msg_id = id;     

      for(int i = 0; i < poses.cols(); i++)
      {
        geometry_msgs::Point temp;
        temp.x = poses(0, i);
        temp.y = poses(1, i);
        temp.z = 0;
        sm.pos_pts.push_back(temp);
      }
      for(int i = 0; i < ts.size(); i++)
      {
        sm.t_pts.push_back(ts(i));
      }
      traj_msg.minco_path.trajs.push_back(sm);
    }
    // if(cur_iter_num_ > 0)
    //   cout << "car_id: " << car_id_ << " number of trajs published: " << traj_msg.minco_path.trajs.size() << endl;
    TrajPathPub_.publish(traj_msg);

  }

  void PolyTrajOptimizer::SwarmTrajCallback(const swarm_bridge::Trajectory& traj_msg)
  {
    int car_id = traj_msg.car_id;
    int iter_num = traj_msg.iter_num;
    if(iter_num != cur_iter_num_)
    {
      // ROS_ERROR("Wrong! The iteration number is not correct!");
      return;
    }
    if(if_all_received_)
      return;
    
    // if(iter_num > 0)
    //   cout << "received from car_id: " << car_id << " received traj sizes: " << traj_msg.minco_path.trajs.size() << endl;
    for(int id = 0; id < cars_num_; id++)
    {
      if(cur_iter_num_ == 0 && id != car_id)
        continue;

      swarm_bridge::SingleMinco sm;
      if(cur_iter_num_ == 0)
        sm = traj_msg.minco_path.trajs.front();
      else
        sm = traj_msg.minco_path.trajs.at(id);

      Eigen::MatrixXd start_state(2, 3), final_state(2, 3);
      Eigen::MatrixXd inner_points(2, sm.pos_pts.size());
      Eigen::VectorXd durations(sm.t_pts.size());
      start_state.row(0) = Eigen::Vector3d(sm.head_x.x, sm.head_x.y, sm.head_x.z);
      start_state.row(1) = Eigen::Vector3d(sm.head_y.x, sm.head_y.y, sm.head_y.z);
      final_state.row(0) = Eigen::Vector3d(sm.tail_x.x, sm.tail_x.y, sm.tail_x.z);
      final_state.row(1) = Eigen::Vector3d(sm.tail_y.x, sm.tail_y.y, sm.tail_y.z);


      for(int i = 0; i < sm.pos_pts.size(); i++)
      {
        inner_points.col(i) = Eigen::Vector2d(sm.pos_pts[i].x, sm.pos_pts[i].y);
      }
      for(int i = 0; i < sm.t_pts.size(); i++)
      {
        durations(i) = sm.t_pts[i];
      }
      
      rec_OptimizeVariables_[car_id][id]->car_id = id;
      rec_OptimizeVariables_[car_id][id]->iter_num = iter_num;
      rec_OptimizeVariables_[car_id][id]->start_state = start_state;
      rec_OptimizeVariables_[car_id][id]->final_state = final_state;
      rec_OptimizeVariables_[car_id][id]->inner_points = inner_points;
      rec_OptimizeVariables_[car_id][id]->durations = durations;

    }

    if_received_vec_[car_id] = true;
    int number_of_received_messages = 0;
    for(int i = 0; i < cars_num_; i++)
    {
      if(if_received_vec_[i] == true)
        number_of_received_messages++;
    }
    if(number_of_received_messages >= cars_num_)
    {
      if_all_received_ = true;
      // cout << "current iter num: " << iter_num << endl;
    }
  }

  void PolyTrajOptimizer::visualizeTheGradualPath()
  {
      visualization_msgs::MarkerArray marker_array;
      
      constexpr float BASE_HEIGHT = 0.4f;      
      constexpr float LINE_WIDTH = 0.1f;      
      constexpr float ALPHA = 1.0f;            
      constexpr float COLOR[3] = {1.0, 0.0, 0.0}; 

      for(int car_id = 0; car_id < cars_num_; ++car_id)
      {
          visualization_msgs::Marker path_marker;
          
          path_marker.header.frame_id = "map";
          path_marker.header.stamp = ros::Time::now();
          path_marker.ns = "uniform_trajectory";
          path_marker.id = car_id;  
          path_marker.type = visualization_msgs::Marker::LINE_STRIP;
          path_marker.action = visualization_msgs::Marker::ADD;

          path_marker.scale.x = LINE_WIDTH;
          path_marker.color.r = COLOR[0];
          path_marker.color.g = COLOR[1];
          path_marker.color.b = COLOR[2];
          path_marker.color.a = ALPHA;

          geometry_msgs::Point pt;
          const auto& traj = swarm_traj_container_[car_id];
          for(double t=0; t<=traj.getTotalDuration(); t+=0.02)
          {
              Eigen::Vector2d pos = traj.getPos(t);
              pt.x = pos.x();
              pt.y = pos.y();
              pt.z = BASE_HEIGHT;
              path_marker.points.push_back(pt);
          }

          marker_array.markers.push_back(path_marker);
      }

      debugGradPathPub_.publish(marker_array);

    visualization_msgs::Marker marker;
    marker.header.frame_id = "map";
    marker.header.stamp = ros::Time::now();
    marker.ns = "points";
    marker.id = 0;
    marker.type = visualization_msgs::Marker::POINTS;
    marker.action = visualization_msgs::Marker::ADD;
    marker.scale.x = 0.5;
    marker.scale.y = 0.5;
  }


  void PolyTrajOptimizer::calculateCrossingPoint()
  {
    for(int i = 0; i < cars_num_; i++)
      for(int j = i + 1; j < cars_num_; j++)
      {
        plan_utils::Trajectory ego_segment = jerkOpt_container[i].getTraj(1);
        plan_utils::Trajectory sur_segment = jerkOpt_container[j].getTraj(1);
        double ego_duration = jerkOpt_container[i].get_T1().sum();
        double sur_duration = jerkOpt_container[j].get_T1().sum();
        int idx = ((2 * cars_num_ - 1 - i) * i) / 2 + j - i - 1;

        double dis = 999999.9;
        double last_dis = 999999.9;
        double min_dis = 999999.9;
        double t_star_init = 0.0;
        int min_id = 0;
        for(int k = 1; ; k++)
        {
          double cur_t = k * delta_t_;
          if(cur_t > max(ego_duration, sur_duration))
          {
            break;
          }

          Eigen::Vector2d ego_pos = ego_segment.getPos(cur_t);
          Eigen::Vector2d sur_pos = sur_segment.getPos(cur_t);
          dis = (ego_pos - sur_pos).norm();
          if(dis < min_dis)
          {
            min_dis = dis;
            t_star_init = cur_t;
            // min_id = k;
          }

          if(dis < 2 * car_length_)
          {
            t_star_init = cur_t;
            break;
          }
        }

        int decision_int = decision_int_matrix_(i, j);
        double t_star;
        if(decision_int == 1 || decision_int == -1)
          t_star = gradient_descent(t_star_init, ego_segment, sur_segment, ego_duration, sur_duration, i, j);
        else
          t_star = t_star_init;

        t_star_vector_[idx] = t_star;

      }
  }

  double PolyTrajOptimizer::gradient_descent(const double& t_star_init, const plan_utils::Trajectory& ego_segment, const plan_utils::Trajectory& sur_segment, 
                                             const double& ego_duration, const double& sur_duration, int& a, int& b)
  {
    double t_star = t_star_init;

    int max_iter = 300;
    double step = 0.01;
    double stop_tol = 1e-3;
    double max_t_star = max(ego_duration, sur_duration);

    // int iter_num = 0;
    // double last_gradient = 0.0;
    double step_length = 0.0;
    double cost = 0.0;
    double next_cost = 9999999999.9;

    for(int i = 0; i < max_iter; i++)
    {
      Eigen::Vector2d ego_pos, ego_vel, sur_pos, sur_vel;
      if(t_star > ego_duration && t_star < sur_duration)
      {
        ego_pos = ego_segment.getPos(ego_duration);
        ego_vel = ego_segment.getdSigma(ego_duration);
        sur_pos = sur_segment.getPos(t_star);
        sur_vel = sur_segment.getdSigma(t_star);        
      }
      else if(t_star > sur_duration && t_star < ego_duration)
      {
        ego_pos = ego_segment.getPos(t_star);
        ego_vel = ego_segment.getdSigma(t_star);
        sur_pos = sur_segment.getPos(sur_duration);
        sur_vel = sur_segment.getdSigma(sur_duration);        
      }
      else
      {
        ego_pos = ego_segment.getPos(t_star);
        ego_vel = ego_segment.getdSigma(t_star);
        sur_pos = sur_segment.getPos(t_star);
        sur_vel = sur_segment.getdSigma(t_star);        
      }


      double gradient = 2 * (ego_pos - sur_pos).transpose() * (ego_vel - sur_vel);
      double distance = (ego_pos - sur_pos).norm();
      if(fabs(gradient * step) > delta_t_)
      {
        if(gradient > 0)
          step_length = -delta_t_;
        else if(gradient < 0)
          step_length = delta_t_;
      }
      else
        step_length = -gradient * step;
      
      double t_star_temp, dis_temp, gradient_temp;
      Eigen::Vector2d ego_pos_temp, sur_pos_temp, ego_vel_temp, sur_vel_temp;
      int iter_times = 0;
      int last_choice = 0;
      int current_choice = 0;
      while(1)
      {
        iter_times += 1;
        t_star_temp = t_star + step_length;
        ego_pos_temp = ego_segment.getPos(min(t_star_temp, ego_duration));
        sur_pos_temp = sur_segment.getPos(min(t_star_temp, sur_duration));
        ego_vel_temp = ego_segment.getdSigma(min(t_star_temp, ego_duration));
        sur_vel_temp = sur_segment.getdSigma(min(t_star_temp, sur_duration));
        dis_temp = (ego_pos_temp - sur_pos_temp).norm();
        gradient_temp = 2 * (ego_pos_temp - sur_pos_temp).transpose() * (ego_vel_temp - sur_vel_temp);

        if(fabs(gradient_temp) < stop_tol)
          break;
        
        if(gradient_temp * gradient < 0)
        {
          step_length /= 2.0;
          current_choice = -1;
        }
        else if(gradient_temp * gradient >= 0)
        {
          step_length *= 2.0;
          current_choice = 1;
        }

        if(step_length > delta_t_)
        {
          step_length = delta_t_;
          break;
        }

        if(last_choice == -1 && current_choice == 1)
        {
          step_length /= 2.0;
          break;
        }
        else if(last_choice == 1 && current_choice == -1)
        {
          break;
        }
          
        if(t_star < 0 || t_star > max_t_star)
          break;



        // if(iter_times > 20)
        //   break;
        last_choice = current_choice;
      }

      t_star += step_length;

      // iter_num = i;
      // last_gradient = gradient;

      if(i == max_iter - 1)
      {
        ROS_WARN("Maximum iterations in the lower level optimization");
        // gradient_descent_debug(t_star_init, ego_segment, sur_segment, ego_duration, sur_duration, a, b);
      }
       

      if(fabs(gradient) < stop_tol)
        break;      
      
      if(t_star < 0 || t_star > max_t_star)
      {
        // ROS_WARN("Something might be wrong with the lower optimization");

        // t_star = t_star_init;
        if(t_star < 0)
          t_star = 0.0;
        else if(t_star > max_t_star)
          t_star = max_t_star;
        break;
      }

    }
    
    return t_star;

  }

  double PolyTrajOptimizer::get_t_star(const int i, const int j)
  {
    int idx;
    if(i < j)
      idx = ((2 * cars_num_ - 1 - i) * i) / 2 + j - i - 1;
    else if(i > j)
      idx = ((2 * cars_num_ - 1 - j) * j) / 2 + i - j - 1;
    else
    {
      cout << "Wrong! Shouldn't be the same!" << endl;
      return 0.0;
    }
    // cout << "crossing stamp: " << crossing_stamp_vector_[idx].transpose() << endl;
    return t_star_vector_[idx];
  }

} // namespace plan_manage