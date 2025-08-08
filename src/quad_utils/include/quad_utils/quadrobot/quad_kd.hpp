#ifndef QUAD_KD_HPP
#define QUAD_KD_HPP

#include <math.h>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <std_msgs/msg/string.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/contact-jacobian.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <quad_utils/mathtools/math_types.hpp>
#include <quad_utils/mathtools/math_utils.hpp>
#include <quad_utils/mathtools/matrix_utils.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <chrono> // 计算时间
#include <quad_utils/functiontimer/function_timer.hpp>

#include <pinocchio/fwd.hpp>
#include "pinocchio/algorithm/rnea-derivatives.hpp"
#include "pinocchio/algorithm/aba.hpp"
#include "pinocchio/algorithm/rnea.hpp"
#include "pinocchio/algorithm/crba.hpp"
#include "pinocchio/algorithm/centroidal.hpp"
#include "pinocchio/algorithm/centroidal-derivatives.hpp"
#include "pinocchio/algorithm/compute-all-terms.hpp"

#include "ament_index_cpp/get_package_share_directory.hpp"
#include <filesystem>
// 由于pinocchio没有直接用于逆运动学求解的库，因此使用kdl库
#include <kdl/chain.hpp>
#include <kdl/chainiksolverpos_lma.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainiksolverpos_lma.hpp>
#include <kdl/chainjnttojacsolver.hpp>


// 参考https://github.com/ROAM-Lab-ND/CAFE-MPC/blob/main/MHPC/MHPC-Trajopt/WBM.cpp

namespace quad_utils
{
    // const size_t xs = 36;
    // const size_t us = 12;
    // const size_t ys = 12;
    // const size_t nu = 12; // number of actuated joints
    // const size_t nq = 18; // number of generalized joints (+6浮动基自由度)
    // const size_t nv = 18; // number of generalized velocity
    
    // Whole-Body state: pos, quat(x,y,z,w), qJ, vel, omega, qdJ
    const size_t np = 6;
    const size_t xs = 37;
    const size_t us = 12;
    const size_t ys = 12;
    const size_t nu = 12; // number of actuated joints
    const size_t nq = 19; // number of generalized joints (+7浮动基自由度)
    const size_t nv = 18; // number of generalized velocity

    
class QUADKD  
{
public:
    typedef VecM<double, xs> StateType;
    typedef VecM<double, us> ContrlType;
    typedef VecM<double, ys> OutputType;

    typedef MatMN<double, xs, xs> StateMapType;
    typedef MatMN<double, xs, us> ContrlMapType;
    typedef MatMN<double, ys, xs> OutputMapType;
    typedef MatMN<double, ys, us> DirectMapType;

    typedef VecM<int, 4> CtactStatusType;

    double mass_ = 0;
    MatMN<double, nv, nu> SelectionMat;  // selection matrix

public:
    QUADKD()
    {

        // Get the URDF and SRDF file paths.
        const auto package_share_path = ament_index_cpp::get_package_share_directory("go2_description");
        const auto urdf_path = std::filesystem::path(package_share_path) / "urdf" / "robot.urdf";
        // if (std::filesystem::exists(urdf_path)) {
        //     RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "URDF file path: %s", urdf_path.c_str());
        // } else {
        //     RCLCPP_WARN(rclcpp::get_logger("rclcpp"), "URDF file not found: %s", package_share_path.c_str());
        // }
        
        const std::string base_name = "base";
        const std::vector<std::string> feet_names = {"FL_foot", "FR_foot", "RL_foot", "RR_foot"};

        // Initialize the model and data
        pinocchio::JointModelFreeFlyer root_joint; // 浮动基
        // pinocchio::urdf::buildModelFromXML(robot_description, root_joint, pin_model);
        pinocchio::urdf::buildModel(urdf_path, root_joint, pin_model);
        pin_data = pinocchio::Data(pin_model);
        BG_alpha = 10;

        // 注意：pinocchio的广义坐标顺序是：FL,FR,RL,RR
        // 而读取的关节顺序是：FR, FL, RR, RL, 已调整了robot_control.yaml文件中的关节顺序，使其和pinocchio一直
        // 所以需要将关节顺序转换为pinocchio的顺序

        bodyFrameId = pin_model.getFrameId(base_name);
        fl_idx = pin_model.getFrameId(feet_names[0]);
        fr_idx = pin_model.getFrameId(feet_names[1]);
        rl_idx = pin_model.getFrameId(feet_names[2]);
        rr_idx = pin_model.getFrameId(feet_names[3]);

        // hip太偏里面了
        fl_hip_idx = pin_model.getFrameId("FL_hip_joint");
        fr_hip_idx = pin_model.getFrameId("FR_hip_joint");
        rl_hip_idx = pin_model.getFrameId("RL_hip_joint");
        rr_hip_idx = pin_model.getFrameId("RR_hip_joint");

        fl_thigh_idx = pin_model.getFrameId("FL_thigh_joint");
        fr_thigh_idx = pin_model.getFrameId("FR_thigh_joint");
        rl_thigh_idx = pin_model.getFrameId("RL_thigh_joint");
        rr_thigh_idx = pin_model.getFrameId("RR_thigh_joint");

        // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "FL_hip_idx: %d", fl_hip_idx);
        // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "FR_hip_idx: %d", fr_hip_idx);
        // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "RL_hip_idx: %d", rl_hip_idx);
        // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "RR_hip_idx: %d", rr_hip_idx);
        

        // 创建四足机器人的KDL腿链，用于逆运动学计算
        // KDL::Tree robot_tree;
        // kdl_parser::treeFromFile(urdf_path, robot_tree);
        // robot_tree.getChain(base_name, feet_names[0], fl_chain_);
        // robot_tree.getChain(base_name, feet_names[1], fr_chain_);
        // robot_tree.getChain(base_name, feet_names[2], rl_chain_);
        // robot_tree.getChain(base_name, feet_names[3], rr_chain_);
        // ik_pose_solvers_.resize(4);
        // ik_pose_solvers_[0] = std::make_shared<KDL::ChainIkSolverPos_LMA>(fr_chain_);
        // ik_pose_solvers_[1] = std::make_shared<KDL::ChainIkSolverPos_LMA>(fl_chain_);
        // ik_pose_solvers_[2] = std::make_shared<KDL::ChainIkSolverPos_LMA>(rr_chain_);
        // ik_pose_solvers_[3] = std::make_shared<KDL::ChainIkSolverPos_LMA>(rl_chain_);

        contactFootFrameIds = {fl_idx, fr_idx, rl_idx, rr_idx};
        hipFrameIds = {fl_hip_idx, fr_hip_idx, rl_hip_idx, rr_hip_idx};
        thighFrameIds = {fl_thigh_idx, fr_thigh_idx, rl_thigh_idx, rr_thigh_idx};

        //准备默认的广义坐标 q
        //    自由基是7维 [x,y,z, qx,qy,qz,qw]，关节数量是 model.nq - 7
        Eigen::VectorXd q = Eigen::VectorXd::Zero(pin_model.nq);
        q[6] = 1.0; // 四元数单位姿态
        // 前向运动学
        pinocchio::forwardKinematics(pin_model, pin_data, q);
        pinocchio::updateFramePlacements(pin_model, pin_data);
        legbase_offsets_.resize(4);
        for (int i = 0; i < 4; ++i) {
            legbase_offsets_[i] = pin_data.oMf[thighFrameIds[i]].translation();  // 获取该关节的位置
        }


        // SelectionMat.setZero();            
        // SelectionMat.diagonal(-(nv - nu)).setOnes();

        // SelectionMat.setZero();            
        // SelectionMat.diagonal(-(nv - nu)).setOnes();

        contactFrameIds_cur.clear();
        N_contacts = 0;

        // 遍历模型中的每个连杆，计算总质量
        for (int i = 0; i < pin_model.njoints; ++i) {
            // 获取每个关节的连杆（Segment）的惯性信息
            const pinocchio::Inertia& inertia = pin_model.inertias[i];
            // 累加质量
            mass_ += inertia.mass();
        }

        // printModelInfo();
        // dv_dq_EE = std::vector<MatMN<double, 3, nv>>(4, MatMN<double, 3, nv>::Zero());
        // da_dq_EE = std::vector<MatMN<double, 3, nv>>(4, MatMN<double, 3, nv>::Zero());
        // da_dv_EE = std::vector<MatMN<double, 3, nv>>(4, MatMN<double, 3, nv>::Zero());
        // dJTF_dq_EE = std::vector<MatMN<double, nv, nv>>(4, MatMN<double, nv, nv>::Zero()); 
    }
    ~QUADKD() = default;

    // /** 
    // *   @brief: discrete-time dynamics
    // */
    // void dynamics(StateType &xnext, OutputType &y,
    //                   StateType &x, ContrlType &u, float t,
    //                   CtactStatusType &contact, const double &dt);

    // /**
    //     @brief: continuous-time dynamics
    // */
    // void dynamics_continuousTime(StateType &xdot, OutputType &y,
    //                 StateType &x, ContrlType &u, CtactStatusType &contact);                      
    


    // void dynamics_partial(StateMapType &A, ContrlMapType &B, OutputMapType &C, DirectMapType &D,
    //                         StateType &x, ContrlType &u, float t,
    //                         CtactStatusType &contact, const double &dt); // To Be Implemented

    // void dynamics_partial_continuousTime(StateMapType &Ac, ContrlMapType &Bc, OutputMapType &C, DirectMapType &D,
    //                         StateType &x, ContrlType &u,
    //                         CtactStatusType &contact);      

    // DVec<double> evalute_centroidal_momemtum(const StateType &x);

    // DVec<double> evalute_centroidal_momemtum_timederivative(const StateType &x, const ContrlType& u, const CtactStatusType &contact);                                                    

    // void impact(DVec<double> &xnext, DVec<double> &y, const DVec<double> &x,
    //             const CtactStatusType &contact_cur,
    //             const CtactStatusType &contact_next);

    // void impact(DVec<double> &xnext, const DVec<double> &x,
    //             const CtactStatusType &contact_cur,
    //             const CtactStatusType &contact_next);                     

    // void impact_partial(DMat<double> &df_dx, DMat<double> &dy_dx,
    //                     const DVec<double>& x,
    //                     const CtactStatusType &contact_cur,
    //                     const CtactStatusType &contact_next);   

    // void impact_partial(DMat<double>& df_dx,
    //                     const DVec<double>& x,
    //                     const CtactStatusType& contact_cur,
    //                     const CtactStatusType& contact_next);                                  
    

    /** 
    * @brief: Get foot Jacobian only for contact foot
    * @param[out] J_EE: (update) Jacobian for contact foot
    * @param[in] x: (input) state vector
    * @param[in] contact: (input) contact status vector
    */
    void get_contactFootJacobians(DMat<double>& J_EE, 
                                    const StateType& x, 
                                    const CtactStatusType& contact);
    
    /** 
    * @brief: Get all end-effector Jacobians
    * @param[out] jacobian: (update) Jacobian for all foot(位置雅可比)
    * @param[in] q_data: (input) state vector
    */
    void get_footJacobiansBodyAngVel(MatMN<double, 12, nv> &jacobian,
                            const VecM<double, nq>& q_data);     
                            
    //  /** 
    // * @brief: Get all end-effector Jacobians
    // * @param[out] jacobian: (update) Jacobian for all foot(位置雅可比)
    // * @param[in] q_data: (input) state vector
    // */
    // void get_footJacobiansWorldAngVel(MatMN<double, 12, nv> jacobian,
    //                         const VecM<double, nq>& q_data); 
    

    /** 
        @brief: Get foot heights only for contact foot
        @param[out] EE_heights  : (update) heights for all foot
        @param[in] x: (input) state vector
        @param[in] contact: (input) contact status vector
    */
    void get_contactFootHeights(DVec<double>& EE_heights, 
                                const StateType& x,
                                const CtactStatusType& contact);
    
    /**
     * @brief: Get XY positions for all foot
     * @param[out] EE_XY: (update) XY positions for all foot
     * @param[in] x: (input) state vector
     */
    void get_footXYPositions(VecM<double, 8>& EE_XY,
                                const StateType& x);                                   
    
    /** 
    * @brief: Get all foot positions in world frame
    * @param[out] EE_pos: (update) positions for all foot
    * @param[in] x: (input) state vector 
    */
    void get_footPositions(VecM<double, 3> EE_pos[4], 
                            const StateType& x);
    
    /** 
    * @brief: Get all foot velocities in world frame
    * @param[out] EE_vel: (update) velocities for all foot
    * @param[in] x: (input) state vector
    */
    void get_footVelocities(VecM<double, 3> EE_vel[4], 
                            const StateType& x);
    
    
    /** 
    * @brief: Get all foot positions in body frame
    * @param[out] EE_pos: (update) positions for all foot 
    * @param[in] x: (input) state vector
    */
    void get_foot2BPositions(VecM<double, 3> EE_pos[4],
                            const StateType &x);
    
    /** 
    * @brief: Get all foot velocities in body frame
    * @param[out] EE_vel: (update) velocities for all foot
    * @param[in] x: (input) state vector
    */
    void get_foot2BVelocities(VecM<double, 3> EE_vel[4],
                            const StateType &x);

     /**
     * @brief Compute inverse kinematics for a specified leg
     * @param[in] leg_index Quad leg (0 = FR, 1 = FL, 2 = RR, 3 = RL)
     * @param[in] body_pose 
     * @param[in] body_rpy
     * @param[in] foot_pos_world Position of the specified foot in world frame
     * @param[out] joint_state Joint states for the specified leg (abad, hip,
     * knee)
     */
    bool worldToFootIK_WorldFrame(int leg_index,
                                  const Eigen::Vector3d &body_pos,
                                  const Eigen::Vector3d &body_rpy,
                                  const Vec3<double> &foot_pos_world,
                                  Vec3<double> &joint_state);



    /**
     *  @brief: Compute inverse kinematics for a specified leg in the leg base frame
     *  @param[in] leg_index Quad leg (0 = FL, 1 = FR, 2 = RL, 3 = RR)
     *  @param[in] foot_pos_legbase Position of the specified foot in leg base frame
     *  @param[out] joint_state Joint states for the specified leg (hip, thigh, calf)
    */
    bool legbaseToFootIK_LegbaseFrame(int leg_index,
                                     const Vec3<double> &foot_pos_legbase,
                                     Vec3<double> &joint_state);
    

    /**
     * @brief Get the position of the nominal hip location in the world frame
     * @param[in] leg_index Quad leg (0 = FL, 1 = FR, 2 = RL, 3 = RR)
     * @param[in] body_pos Position of center of body frame
     * @param[in] body_rpy Orientation of body frame in roll, pitch, yaw
     * @param[out] nominal_hip_pos_world Location of nominal hip in world frame
     */
    void worldToNominalHipFKWorldFrame(
        int leg_index, const Eigen::Vector3d &body_pos,
        const Eigen::Vector3d &body_rpy,
        Eigen::Vector3d &nominal_hip_pos_world);


    
    // /**
    //  * @brief Compute Jacobian for generalized coordinates 计算了关节空间到身体角速度空间的雅可比矩阵
    //  * @param[in] x robot states
    //  * @param[out] jacobian Jacobian for generalized coordinates
    //  */
    // void getJacobianGenCoord(const StateType &x,
    //                          DMat<double> &jacobian);

    // /**
    //  * @brief Compute Jacobian for angular velocity in body frame
    //  * @param[in]  x robot states
    //  * @param[out] jacobian Jacobian for angular velocity in body frame
    //  */
    // void getJacobianBodyAngVel(const StateType &x,
    //                            DMat<double> &jacobian);

    // /**
    //  * @brief Compute Jacobian for angular velocity in world frame
    //  * @param[in]  x robot states
    //  * @param[out] jacobian Jacobian for angular velocity in world frame
    //  */
    // void getJacobianWorldAngVel(const StateType &x,
    //                             DMat<double> &jacobian);
    

    /**
     * @brief Compute inverse dynamics for swing leg
     * @param[in] x
     * @param[in] foot_acc Foot absolute acceleration in world frame
     * @param[in] grf Ground reaction force
     * @param[in] contact_mode Contact mode of the legs
     * @param[out] tau Joint torques
     */
    void computeInverseDynamics(const StateType &x,
                                const Eigen::VectorXd &foot_acc,
                                const Eigen::VectorXd &grf,
                                const std::vector<int> &contact_mode,
                                Eigen::VectorXd &tau);

    // void computeTorque(const StateType &x, const Eigen::VectorXd &grf, Eigen::VectorXd &tau);

    /**
     * @brief Convert centroidal model states (foot coordinates and grfs) to full body (joints and torques)
     * @param[in] x Robot states
     * @param[in] foot_positions Foot positions in the world frame
     * @param[in] foot_velocities Foot velocities in the world frame
     * @param[in] grfs Ground reaction forces
     * @param[out] joint_positions Joint positions
     * @param[out] joint_velocities Joint velocities
     * @param[out] tau Joint torques
     * @return boolean for exactness of kinematics 
    */
    bool convertCentroidalToFullBody(const StateType &x,
                                     const DVec<double> &foot_positions,
                                     const DVec<double> &foot_velocities,
                                     const DVec<double> &grfs,
                                     DVec<double> &joint_positions,
                                     DVec<double> &joint_velocities,
                                     DVec<double> &torques);

    // void cal_contactFootJointTorque(VecM<double, 12> &torque_out, 
    //                             const StateType &x, 
    //                             const CtactStatusType &contact);
                                                            

    void printModelInfo();
private:
    /**
     * @brief: Update contact frame ids and foot ids based on the current contact status
     * @param contact: (input) Current contact status vector
     * @param contactFrameIds_cur: (update) Current contact frame ids
     * @param contactFootIds_cur: (update) Current contact foot ids 0 - FL, 1 - FR, 2 - HL, 3 - HR
     * @param N_contacts: (update) Number of current contacts
     */
    void updateContactFrameIds(const CtactStatusType &contact);

// private:
    // void KKTContactDynamics();                            

    // void KKTContactDynamicsDerivatives();

    // void KKTImpact();

    // void KKTImpactDerivatives();

    // void computeContactForceDerivatives(VecM<double,nq>&q_, VecM<double,12>&GRF_);

    // void computeFootAccDerivatives();

    // void computeFootVelDerivatives(VecM<double,nq>&q_, VecM<double,nv>&v_);

    // void get_footVelDerivatives(MatMN<double, 3, nv> J_EE[4],
    //                         const StateType& x);   

private:
    VecM<double, 12> torque;     // joint torque (output)

    // VecM<double, nq> q;              // generalized joint
    // VecM<double, nv> v;              // generalized veloctiy        
    // VecM<double, nv> v_post_imp;     // post-impact generalized velocity
    // VecM<double, nv> tau;            // actuated joint torque (assume fully actuated)
    // VecM<double, nv> qdd;            // generalized acceleration
    // VecM<double, 12> GRF;            // GRF for all foot (output)
    // VecM<double, 12> impulse;        // Impulse for all foot (output of touchdown)

    // DVec<double> GRF_activeEE;        // GRF for active foot
    // DVec<double> impulse_acticeEE;    // Contact impulse (3D) of all active contacts

    // MatMN<double, nv, nv> dqdd_dtau;     // Assume fully actuated
    // MatMN<double, nv, nq> dqdd_dq;
    // MatMN<double, nv, nv> dqdd_dv;
    // MatMN<double, nv, nv> dvpost_dq;
    // MatMN<double, nv, nv> dvpost_dv;

    // DMat<double> dGRF_dtau;          // Assume fully actuated
    // DMat<double> dGRF_dq;            // Dynamics size depending on foot contacts
    // DMat<double> dGRF_dv;
    // DMat<double> dImp_dq;
    // DMat<double> dImp_dv;

    // DMat<double> K;          // KKT matrix (dynamic size because contact size may vary)
    // DMat<double> Kinv;       // KKT matrix inverse (same as above)


    // DMat<double> J_activeEE;             // 3D contact Jacobian for all active contact feet
    MatMN<double, 6, nv> J_6D;           // spatial contact Jacobian for one foot        

    // VecM<double, 6> vc_6D;               // spatial velocity of one contact
    // VecM<double, 6> ac_6D;               // spatial acceleration of one contact
    // VecM<double, 3> vv_c;                // linear component of v_c
    // VecM<double, 3> vw_c;                // angular componnet of v_c
    // DVec<double> gamma_activeEE;         // 3D drift (Jd*qd) terms of active contact points

    std::vector<size_t> contactFrameIds_cur;    // contact frame ids for current contacts
    std::vector<size_t> contactFootIds_cur;     // [FL, FR],     [0, 1]
                                                    // [HL, HR] ->   [2, 3]
    size_t N_contacts;

    // Frame indices for all foot
    pinocchio::FrameIndex fr_idx;
    pinocchio::FrameIndex fl_idx;
    pinocchio::FrameIndex rr_idx;
    pinocchio::FrameIndex rl_idx;

    // Frame indices for all hip
    pinocchio::FrameIndex fr_hip_idx;
    pinocchio::FrameIndex fl_hip_idx;
    pinocchio::FrameIndex rr_hip_idx;
    pinocchio::FrameIndex rl_hip_idx;

    // Frame indices for all thigh
    pinocchio::FrameIndex fr_thigh_idx;
    pinocchio::FrameIndex fl_thigh_idx;
    pinocchio::FrameIndex rr_thigh_idx;
    pinocchio::FrameIndex rl_thigh_idx;
    
    // KDL chains for all foot ，用于逆运动学计算
    // KDL::Chain fr_chain_;
    // KDL::Chain fl_chain_;
    // KDL::Chain rr_chain_;
    // KDL::Chain rl_chain_;
    // std::vector<std::shared_ptr<KDL::ChainIkSolverPos_LMA> > ik_pose_solvers_;

    std::vector<size_t> contactFootFrameIds; //Fl, Fr, Rl, Rr (obtained from loaded urdf model)
    std::vector<size_t> hipFrameIds; //Fl, Fr, Rl, Rr (obtained from loaded urdf model)
    std::vector<size_t> thighFrameIds;
    size_t bodyFrameId; // base frame id (obtained from loaded urdf model)

    /// Vector of legbase offsets
    std::vector<Eigen::Vector3d> legbase_offsets_;

    // Bamguart stablization
    double BG_alpha;
private:
    // pinocchio model and data
    pinocchio::Model pin_model;
    pinocchio::Data pin_data;

    // // Kinematics derivatives (for all foot)
    // std::vector<MatMN<double,3,nv>> dv_dq_EE;
    // std::vector<MatMN<double,3,nv>> da_dq_EE;
    // std::vector<MatMN<double,3,nv>> da_dv_EE;
    // DMat<double> dv_dq_activeEE;
    // DMat<double> da_dq_activeEE;
    // DMat<double> da_dv_activeEE;

    // // Partial of J'F in world frame (for all foot)
    // std::vector<MatMN<double, nv, nv>>  dJTF_dq_EE;       
    // MatMN<double, nv, nv> dJTF_dq; 

    // // Tempory variables
    // StateMapType Ac_;
    

};



} // namespace quad_utils


#endif // QUAD_KD_HPP