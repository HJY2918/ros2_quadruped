#ifndef LOCAL_PLANNER_HPP
#define LOCAL_PLANNER_HPP

#include <local_planner/local_footstep_planner.hpp>
#include <rclcpp/rclcpp.hpp>
#include <quad_msgs/msg/inputs.hpp>    // 引入用户输入消息
#include <nmpc_controller/nmpc_controller.hpp>

#include <mpc_controllers/balance_controller.hpp>
#include <mpc_controllers/balance_controller_qp.hpp>
#include <mpc_controllers/convexmpc.hpp>
#include <mpc_controllers/RFMPCCtrl.hpp>
// #include <mpc_controllers/cmpc.hpp>
#include <mpc_controllers/manifoldMPC.hpp>
#include <mpc_controllers/manifoldMPC_osqp.hpp>

//! Local Body Planner library
/*!
   Wrapper around Quadrupedal MPC that interfaces with our ROS2 architecture
*/
class LocalPlanner {
public:
    /**
     * @brief Constructor for LocalPlanner
     * @return Constructed object of type LocalPlanner
     */
    LocalPlanner(rclcpp::Node::SharedPtr nh);


    /**
     * @brief Primary work function in class, called in node file for this
     * component
     */
    void spin();
   
private:
    rclcpp::Clock clock = rclcpp::Clock(RCL_ROS_TIME); 
    rclcpp::Node::SharedPtr node;

    
    // void timer_callback();
    

    // rclcpp::TimerBase::SharedPtr timer_;  // 定时器对象

    /**
     * @brief Initialize the local body planner: NMPCController
     */
    void initLocalBodyPlanner();

    /**
     * @brief Initialize the local footstep planner
     */
    void initLocalFootstepPlanner();

    /**
     * @brief Callback function to handle new plans
     * @param[in] msg Robot state trajectory message
     */
    void robotPlanCallback(const quad_msgs::msg::RobotPlan::SharedPtr msg);

    /**
     * @brief Callback function to handle new state estimates
     * @param[in] State estimate message contining position and velocity for each
     * joint and robot body
     */
    void robotStateCallback(std::shared_ptr<const quad_msgs::msg::RobotState> msg);

    /**
     * @brief Callback function to handle new desired twist data when using twist
     * input
     * @param[in] msg the message contining twist data
     */
    void cmdVelCallback(const quad_msgs::msg::Inputs::SharedPtr msg);

    /**
     * @brief Function to compute reference trajectory from twist command or
     * global plan
     */
    void getReference();

    /**
    * @brief Unwrap the yaw signal in the reference body plan
    *  避免偏航角 -pi 至 pi 处的不连续性
    */
    void unwrapYawReference();

    /**
     * @brief Function to compute the local plan
     * @return Boolean if local plan was found successfully
     */
    bool computeLocalPlan();

    /**
     * @brief Function to publish the local plan
     */
    void publishLocalPlan();
    // --------------------------------订阅-------------------------------------
    rclcpp::Subscription<grid_map_msgs::msg::GridMap>::SharedPtr terrain_map_sub_;

    /// ROS2 subscriber for incoming body plans
    rclcpp::Subscription<quad_msgs::msg::RobotPlan>::SharedPtr body_plan_sub_;
    /// Most recent robot plan
    quad_msgs::msg::RobotPlan::SharedPtr body_plan_msg_;
    // std::shared_ptr<const quad_msgs::msg::RobotPlan> 表示 指向常量对象的智能指针,
    // 指向常量对象意味着您不能通过该智能指针修改它所指向的对象的内容，但是您可以修改指针本身
    // const quad_msgs::msg::RobotPlan::SharedPtr 是一个指向 quad_msgs::msg::RobotPlan 的 常量智能指针

    /// ROS2 subscriber for incoming robot state
    rclcpp::Subscription<quad_msgs::msg::RobotState>::SharedPtr robot_state_sub_;
    /// Most recent robot state
    std::shared_ptr<const quad_msgs::msg::RobotState> robot_state_msg_;
    

    /// ROS2 publisher for twist input messages
    rclcpp::Subscription<quad_msgs::msg::Inputs>::SharedPtr control_input_sub_ = nullptr;          // 订阅用户控制输入
    // ------------------控制输入相关-----------------------
    // Twist input
    Eigen::VectorXd cmd_vel_;
    /// Commanded velocity filter constant
    double cmd_vel_filter_const_;
    /// Scale for twist cmd_vel
    double cmd_vel_scale_;     
    /// Time of the most recent cmd_vel data
    rclcpp::Time last_cmd_vel_msg_time_;      
     /// Threshold for waiting for twist cmd_vel data
    double last_cmd_vel_msg_time_max_;
    /// Boolean for using twist input instead of a global body plan
    bool use_twist_input_;
    bool impact_experiment_;
    /// Control mode
    LocalPlannerMode control_mode_;
    /// Velocity threshold to enter stand mode
    double stand_vel_threshold_;
    /// Commanded velocity threshold to enter stand mode
    double stand_cmd_vel_threshold_;
    /// Position error threshold (from foot centroid) to enter stand mode
    double stand_pos_error_threshold_;
    // -------------------------------------------------
                                               
    // ----------------------------------------------------------------------------
    // --------------------------------发布----------------------------------------
    // ROS2 publisher for local body plan
    rclcpp::Publisher<quad_msgs::msg::RobotPlan>::SharedPtr local_plan_pub_;

    // ROS2 publisher for continuous foot plan
    rclcpp::Publisher<quad_msgs::msg::MultiFootPlanContinuous>::SharedPtr foot_plan_continuous_pub_;

    // ROS2 publisher for discrete foot plan
    rclcpp::Publisher<quad_msgs::msg::MultiFootPlanDiscrete>::SharedPtr foot_plan_discrete_pub_;

    // ROS2 publisher for reference state
    rclcpp::Publisher<quad_msgs::msg::RobotState>::SharedPtr reference_pub_;
    // -----------------------------------------------------------------------------

    
    // /// Struct for terrain map data
    // FastTerrainMap terrain_;

    /// GridMap for terrain map data
    grid_map::GridMap terrain_grid_;
    
    /// Update rate for sending and receiving data;
    double update_rate_;

    // TODO: 添加NMPC控制器
    // /// Local Body Planner object
    std::shared_ptr<NMPCController> local_body_planner_nmpc_;
    std::shared_ptr<MPCBase> local_body_planner_nonlinear_;

    int controller_choose_;

    /// Local Footstep Planner object
    std::shared_ptr<LocalFootstepPlanner> local_footstep_planner_;

    /// QuadKD class
    std::shared_ptr<quad_utils::QUADKD> quadKD_;

    /// Past foothold locations
    quad_msgs::msg::MultiFootState past_footholds_msg_;

    /// Timestamp of the state estimate
    rclcpp::Time current_state_timestamp_;

    /// Initial timestamp for contact cycling
    rclcpp::Time initial_timestamp_;

    /// Current state (ground truth or estimate)
    Eigen::VectorXd current_state_;

    // Current positions of each foot
    Eigen::VectorXd current_foot_positions_world_;

    // Current velocities of each foot
    Eigen::VectorXd current_foot_velocities_world_;

    // Current positions of each foot
    Eigen::VectorXd current_foot_positions_body_;

    /// Current index in the global plan
    int current_plan_index_;

    /// local planner timestep (seconds)
    double dt_;

    /// Computation time in computeLocalPlan
    double compute_time_;

    /// Average computation time in computeLocalPlan
    double mean_compute_time_;

    /// Exponential filter smoothing constant (higher updates slower)
    const double filter_smoothing_constant_ = 0.5;

    /// Standard MPC horizon length
    int N_;


    /// Current MPC horizon length
    int N_current_;

    /// Number of states
    const int Nx_ = 12;

    /// Number of controls
    const int Nu_ = 13;

    /// Number of legs
    const int num_feet_ = 4;

    /// Number of joints per leg
    const int num_joints_per_leg_ = 3;

    /// Matrix of body states (N x Nx: rows 对应于 窗口horizon 上的各个状态)
    Eigen::MatrixXd body_plan_;

    /// Matrix of body states (N x Nx: rows 对应于 窗口horizon 上的各个状态)
    Eigen::MatrixXd ref_body_plan_;

    /// Vector of ground height along reference trajectory
    Eigen::VectorXd ref_ground_height_;

    /// Vector of primitive along reference trajectory
    Eigen::VectorXi ref_primitive_plan_;

    /// Matrix of grfs (N x Nu: rows correspond to individual arrays of GRFs in
    /// the horizon)
    Eigen::MatrixXd grf_plan_;

    /// Contact schedule
    std::vector<std::vector<bool>> contact_schedule_;

    /// Matrix of continuous foot positions in world frame
    Eigen::MatrixXd foot_positions_world_;

    /// Matrix of continuous foot velocities in world frame
    Eigen::MatrixXd foot_velocities_world_;

    /// Matrix of continuous foot accelerations in world frame
    Eigen::MatrixXd foot_accelerations_world_;

    /// Matrix of continuous foot positions in body frame
    Eigen::MatrixXd foot_positions_body_;

    /// Matrix of foot contact locations (number of contacts x num_legs_)
    Eigen::MatrixXd foot_plan_discrete_;

    /// Nominal robot height
    double z_des_;

    /// Foot initialization flag when using twist input without a global body plan
    bool first_plan_;

    /// Vector for stand pose (x, y, pitch, yaw)
    VecM<double,4> stand_pose_;

    /// Time duration to the next plan index
    double first_element_duration_;

    /// Difference in plan index from last solve
    int plan_index_diff_;

    /// Toe radius
    double toe_radius_;




    
};


#endif  // LOCAL_PLANNER_HPP