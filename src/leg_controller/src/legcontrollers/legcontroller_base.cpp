#include "leg_controller/legcontrollers/legcontroller_base.hpp"

LegControllerBase::LegControllerBase(rclcpp_lifecycle::LifecycleNode::SharedPtr node_, std::shared_ptr<quad_utils::QUADKD>& robotmodel):
  quadKD_(robotmodel)
{
    override_state_machine_ = false; // true;
    
    // 加载参数
    quad_utils::loadLifecycleParam(node_, "stance_kp", stance_kp_);
    quad_utils::loadLifecycleParam(node_, "stance_kd", stance_kd_);
    quad_utils::loadLifecycleParam(node_, "swing_kp", swing_kp_);
    quad_utils::loadLifecycleParam(node_, "swing_kd", swing_kd_);
    quad_utils::loadLifecycleParam(node_, "swing_kp_cart", swing_kp_cart_);
    quad_utils::loadLifecycleParam(node_, "swing_kd_cart", swing_kd_cart_);
}

void LegControllerBase::updateLocalPlanMsg(std::shared_ptr<const quad_msgs::msg::RobotPlan> msg,
                                       const rclcpp::Time &t_msg) {
  last_local_plan_msg_ = msg;
  last_local_plan_time_ = t_msg;
}

// void LegControllerBase::init(double kp, double kd) {
//   std::vector<double> kp_vec = {kp, kp, kp};
//   std::vector<double> kd_vec = {kd, kd, kd};
//   stance_kp_ = kp_vec;
//   stance_kd_ = kd_vec;
//   swing_kp_ = kp_vec;
//   swing_kd_ = kd_vec;
// }

// void LegControllerBase::init(const std::vector<double> &kp,
//                          const std::vector<double> &kd) {
//   stance_kp_ = kp;
//   stance_kd_ = kd;
//   swing_kp_ = kp;
//   swing_kd_ = kd;
// }

// void LegControllerBase::init(const std::vector<double> &stance_kp,
//                          const std::vector<double> &stance_kd,
//                          const std::vector<double> &swing_kp,
//                          const std::vector<double> &swing_kd,
//                          const std::vector<double> &swing_kp_cart,
//                          const std::vector<double> &swing_kd_cart) {
//   stance_kp_ = stance_kp;
//   stance_kd_ = stance_kd;
//   swing_kp_ = swing_kp;
//   swing_kd_ = swing_kd;
//   swing_kp_cart_ = swing_kp_cart;
//   swing_kd_cart_ = swing_kd_cart;
// }