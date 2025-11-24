#ifndef _TRAJ_OPTIMIZER_H_
#define _TRAJ_OPTIMIZER_H_

#include <Eigen/Eigen>
#include <ros/ros.h>
#include <chrono>

#include <plan_utils/traj_container.hpp>

#include "geo_utils2d/lbfgs.hpp"
#include "geo_utils2d/geoutils2d.hpp"
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include <geometry_msgs/PoseArray.h>
#include <nav_msgs/Path.h>
#include "swarm_bridge/Trajectory.h"
#include <std_msgs/Empty.h>




namespace plan_manage
{

  using namespace std;


  class PolyTrajOptimizer
  {

  private:

    ros::Publisher TrajPathPub_;
    ros::Publisher debugGradPathPub_;
    ros::Publisher debugCrossPointPub_;
    ros::Subscriber swarm_traj_sub_;
    ros::Publisher sync_signal_pub_;
    ros::Subscriber sync_signal_sub_;
    struct OptimizeVariables
    {
      int car_id;
      int iter_num;
      Eigen::MatrixXd start_state;
      Eigen::MatrixXd final_state;     

      Eigen::MatrixXd inner_points;
      Eigen::VectorXd durations;
    };
    typedef OptimizeVariables* Variable_Ptr;

    std::vector<Variable_Ptr> vec_OptimizeVariables_; // variables stored by one vehicle, that will be published and optimized
    std::vector<std::vector<Variable_Ptr>> rec_OptimizeVariables_; // received variables stored by all vehicles, that will store the received and averaged
    
    int cur_iter_num_; // this iter_num_ is the iteration
    bool if_all_received_;
    std::vector<bool> if_received_vec_;

    void calculateCrossingPoint();
    double gradient_descent(const double& t_star_init, const plan_utils::Trajectory& ego_segment, const plan_utils::Trajectory& sur_segment, 
                            const double& ego_duration, const double& sur_duration, int& a, int& b);
    void gradient_descent_debug(const double& t_star_init, const plan_utils::Trajectory& ego_segment, const plan_utils::Trajectory& sur_segment, 
                                             const double& ego_duration, const double& sur_duration, int& a, int& b);
    double get_t_star(const int i, const int j);
     
    void publishTrajVariables();
    void updateDualVariables(const int variable_num, const Eigen::VectorXd& x);  // update Z_ and y_, perhaps rho_eqa_ should also be updated

    ros::NodeHandle nh_;
    plan_utils::SurroundTrajData *surround_trajs_{NULL}; // Can not use shared_ptr and no need to free
    // std::vector<plan_utils::TrajContainer> swarm_traj_container_;
    std::vector<plan_utils::Trajectory> swarm_traj_container_;
    std::vector<plan_utils::Trajectory> swarm_traj_container_debug_;
    std::vector<int> decision_int_vector_;
    std::vector<double> t_star_vector_;
    Eigen::MatrixXi decision_int_matrix_;

    int car_id_, cars_num_;
    int traj_resolution_; // number of distinctive constrain points each piece
    int destraj_resolution_; //number of distinctive constrain points of the first and last piece (should be more dense!
    int variable_num_;     // optimization variables
    int iter_num_;         // iteration of the solver(L-BFGS)

    enum FORCE_STOP_OPTIMIZE_TYPE
    {
      DONT_STOP,
      STOP_FOR_REBOUND,
      STOP_FOR_ERROR
    } force_stop_type_;

    /* optimization parameters */
    double wei_obs_;                         // obstacle weight
    double wei_surround_;                    // surround weight
    double wei_feas_;                        // feasibility weight
    double wei_topo_;                        // topology weight
    double wei_uniform_;                     // uniform time weight
    double wei_sqrvar_;                      // squared variance weight
    double wei_time_;                        // time weight

    /* two-stage optimization parameters */
    double wei_surround_stage1_;             // surround weight for stage 1 optimization
    double wei_topo_stage1_;                 // topology weight for stage 1 optimization
    double wei_surround_stage2_;             // surround weight for stage 2 optimization
    double wei_topo_stage2_;                 // topology weight for stage 2 optimization
    double surround_clearance_;              // safe distance
    double max_vel_, max_acc_, max_cur_;     // dynamic limits
    double min_vel_, min_acc_;
    double half_margin;                      // safe margin
    double car_length_, car_width_, car_d_cr_, car_wheelbase_;

    double t_now_;
    double delta_t_;
    double L_, max_phidot_;
    std::vector<Eigen::Vector2d> lz_set_;
    std::vector<Eigen::Vector2d> vec_le_, vec_lo_;
    int number_of_hyperplanes_of_ego_car_, number_of_hyperplanes_of_surround_car_;
    std::vector<bool> have_received_trajs_;
    // Each col of cfgHs denotes a facet (outter_normal^T,point^T)^T
    Eigen::Matrix<double, 2, 2> B_h;
    double epis;
    std::vector<int> singul_container;
    std::vector<Eigen::MatrixXd> iniState_container;
    std::vector<Eigen::MatrixXd> finState_container;
    std::vector<std::vector<Eigen::MatrixXd>> cfgHs_container;
    int trajnum;

    /*debug*/
    Eigen::MatrixXd ctrl_points_;
    std::vector<Eigen::Vector2d> cos_points;
    std::vector<Eigen::Vector2d> key_points;
    std::vector<Eigen::MatrixXd> debug_hPolys;
    std::vector<plan_utils::MinJerkOpt> jerkOpt_container;
    std::vector<plan_utils::MinJerkOpt> jerkOpt_container_debug;
    std::vector<int> piece_num_container;

    double t_debug_, T_debug_, numerical_gradient_debug_, calculated_gradient_debug_;
    double total_cost_debug_, dynamic_avoidance_cost_debug_;

  public:
    
    PolyTrajOptimizer() {}
    ~PolyTrajOptimizer() {}

    /* set variables */
    void init(ros::NodeHandle &nh);
    ros::Publisher debug_pub,debug_pub1,debug_galaxy_poly_pub_,debug_key_points_pub;
    void visualizeTheGradualPath();
    void SwarmTrajCallback(const swarm_bridge::Trajectory& traj_msg);

    /* helper functions */
    inline const std::vector<plan_utils::MinJerkOpt> *getMinJerkOptPtr(void) { return &jerkOpt_container; }
    inline int get_traj_resolution_() { return traj_resolution_; };
    inline int get_destraj_resolution_() { return destraj_resolution_; };
    inline double getsurroundClearance(void) { return surround_clearance_; }

    /* main planning API */
    bool OptimizeTrajectory(const std::vector<Eigen::MatrixXd> &iniStates, const std::vector<Eigen::MatrixXd> &finStates,
                            std::vector<Eigen::MatrixXd> &initInnerPts, const Eigen::VectorXd &initTs,
                            std::vector<std::vector<Eigen::MatrixXd>> &hPoly_container,std::vector<int> singuls,double now = ros::Time::now().toSec(),double help_eps = 1.0e-4);


    double log_sum_exp(double alpha, Eigen::VectorXd &all_dists, double &exp_sum);
    double vis_total_cost_, vis_sm_cost_, vis_time_cost_, vis_collision_cost_, vis_dyna_cost_, vis_feasibility_cost_, vis_topo_cost_, vis_uniform_cost_;

    // static double costFunctionCallback(void *func_data, const double *x, double *grad, const int n);
    // static int earlyExitCallback(void *func_data, const double *x, const int k);

  private:
    /* callbacks by the L-BFGS optimizer */
    static double costFunctionCallback(void *func_data, const Eigen::VectorXd &x, Eigen::VectorXd &grad);
    static double costFunctionCallback2(void *func_data, const Eigen::VectorXd &x, Eigen::VectorXd &grad);

    double costFunction_debug(const Eigen::VectorXd &x, double disturbance);

    static int earlyExitCallback(void *func_data, const Eigen::VectorXd &x, const Eigen::VectorXd &g, const double fx, const double step, int k, int ls);
    static int earlyExitCallback2(void *func_data, const Eigen::VectorXd &x, const Eigen::VectorXd &g, const double fx, const double step, int k, int ls);
    /* mappings between real world time and unconstrained virtual time */
    template <typename EIGENVEC>
    void RealT2VirtualT(const Eigen::VectorXd &RT, EIGENVEC &VT);

    template <typename EIGENVEC>
    void VirtualT2RealT(const EIGENVEC &VT, Eigen::VectorXd &RT);

    template <typename EIGENVEC, typename EIGENVECGD>
    void VirtualTGradCost(const Eigen::VectorXd &RT, const EIGENVEC &VT,
                          const Eigen::VectorXd &gdRT, EIGENVECGD &gdVT,
                          double &costT);
    void VirtualTGradCost(const double &RT, const double & VT, const double & gdRT, double & gdVT, double & costT);
    void VirtualTGrad(const double &RT, const double &VT, const double &gdRT, double &gdVT);
    /* gradient and cost evaluation functions */
    template <typename EIGENVEC>
    void initAndGetSmoothnessGradCost2PT(EIGENVEC &gdT, double &cost, int trajid);

    void initAndGetSmoothnessCost(double &cost, int car_id);

    template <typename EIGENVEC>
    void initGradOfSurroundCars(EIGENVEC &gdT, int id);
    //std::vector<Eigen::VectorXd> 
    void addUniformGradCost2CT(std::vector<Eigen::VectorXd> &gdTs, double &cost);
    void addTopoGradCost2CT(std::vector<Eigen::VectorXd> &gdTs, double &total_cost);
    void addTopoGradCost2CT_2(std::vector<Eigen::VectorXd> &gdTs, double &total_cost);
    void addPVAGradCost2CT(std::vector<Eigen::VectorXd>  &gdTs, Eigen::VectorXd &costs);
    void addPVACost(Eigen::VectorXd &costs);

    double dynamicObsGradCostP( const double &omg_j,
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
                                const int &cur_car_id);
    double dynamicObsCost(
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
                           const int &cur_car_id);


    std::vector<Eigen::MatrixXd> debug_P;
    std::vector<Eigen::VectorXd> debug_T;
    std::vector<double> debug_cost;

    void positiveSmoothedL1(const double &x, double &f, double &df);
    void positiveSmoothedL3(const double &x, double &f, double &df);

  public:
    typedef unique_ptr<PolyTrajOptimizer> Ptr;

  };

} // namespace plan_manage
#endif