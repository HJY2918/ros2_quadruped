#include <iostream>

#include <quad_utils/quadrobot/quad_kd.hpp>

namespace quad_utils
{

// template <typename T>
// void QUADKD<double>::dynamics(
//     StateType &xnext, OutputType &y,
//     StateType &x, ContrlType &u, float t,
//     CtactStatusType &contact, const double &dt)
// {
//     (void)(t);
//     dynamics_continuousTime(xnext, y, x, u, contact);

//     // Update next state with Forward Euler
//     xnext.head<nq>() = q + v * dt;
//     xnext.tail<nv>() = v + qdd * dt;    

// }

// void QUADKD<double>::dynamics_continuousTime(
//     StateType &xdot, OutputType &y,
//     StateType &x, ContrlType &u, CtactStatusType &contact)
// {
//     // Update state variables
//     q = x.head<nq>();
//     v = x.tail<nv>();
//     tau = SelectionMat * u;

//     // Update contacts
//     updateContactFrameIds(contact);

//     // Run KKT dynamics
//     KKTContactDynamics();

//     // Update xdot
//     xdot.head<nq>() = v;
//     xdot.tail<nv>() = qdd;

//     // Update contact force
//     y = GRF;

// }


// void QUADKD<double>::dynamics_partial(
//     StateMapType &A, ContrlMapType &B, OutputMapType &C, DirectMapType &D,
//     StateType &x, ContrlType &u, float t,
//     CtactStatusType &contact, const double &dt)
// {
//     (void)(t);
//     dynamics_partial_continuousTime(A, B, C, D, x, u, contact);

//     // Update A matrix with Forward Euler
//     A = Ac_ * dt + StateMapType::Identity();    
//     B *= dt;
// }


// void QUADKD<double>::dynamics_partial_continuousTime(
//     StateMapType &Ac, ContrlMapType &Bc, OutputMapType &C, DirectMapType &D,
//     StateType &x, ContrlType &u,
//     CtactStatusType &contact)
// {
//     // Update q, v
//     q << x.head<nq>(); // x,y,z, yaw, pitch roll, joint angles
//     v << x.tail<nv>();
//     tau = SelectionMat * u;

//     // Update contacts
//     updateContactFrameIds(contact);

//     // Compute partials
//     KKTContactDynamicsDerivatives();

//     Ac.setZero();
//     Ac.topRightCorner<nq, nv>() = MatMN<double, nv, nv>::Identity();
//     Ac.bottomLeftCorner<nv, nq>() = dqdd_dq;
//     Ac.bottomRightCorner<nv, nv>() = dqdd_dv;

//     Bc.setZero();
//     Bc.bottomRows<nv>() = dqdd_dtau * SelectionMat;

//     C.setZero();
//     D.setZero();
//     const auto dGRF_du = dGRF_dtau * SelectionMat;
//     for (size_t i = 0; i < N_contacts; i++)
//     {
//         C.block<3, nv>(3 * contactFootIds_cur[i], 0) = dGRF_dq.block(3 * i, 0, 3, nv);
//         C.block<3, nv>(3 * contactFootIds_cur[i], nv) = dGRF_dv.block(3 * i, 0, 3, nv);
//         D.block<3, nu>(3 * contactFootIds_cur[i], 0) = dGRF_du.block(3 * i, 0, 3, nu);
//     }

// }



// DVec<double> QUADKD<double>::evalute_centroidal_momemtum(const StateType &x)
// {
//     q << x.head<nq>(); // x,y,z, yaw, pitch roll, joint angles
//     v << x.tail<nv>();

//     pinocchio::computeCentroidalMomentum(pin_model, pin_data, q, v);

//     return pin_data.hg.angular();

// }

// template <typename double>
// DVec<double> QUADKD<double>::evalute_centroidal_momemtum_timederivative(const StateType &x, const ContrlType& u, const CtactStatusType &contact)
// {
//     q << x.head<nq>(); // x,y,z, yaw, pitch roll, joint angles
//     v << x.tail<nv>();
//     tau = SelectionMat * u;

//     updateContactFrameIds(contact);
//     KKTContactDynamics();
//     pinocchio::computeCentroidalMomentumTimeVariation(pin_model, pin_data, q, v, qdd);

//     return pin_data.dhg.angular();
// }

// template <typename double>
// void QUADKD<double>::impact(DVec<double> &xnext, DVec<double> &y, const DVec<double> &x,
//                        const CtactStatusType &contact_cur,
//                        const CtactStatusType &contact_next)
// {
//     impact(xnext, x, contact_cur, contact_next);

//     // Update impulse
//     y = impulse;
// }

// template <typename double>
// void QUADKD<double>::impact(DVec<double> &xnext, const DVec<double> &x,
//                        const CtactStatusType &contact_cur,
//                        const CtactStatusType &contact_next)
// {
//     // Update q, v
//     q << x.head<nq>(); // x,y,z, yaw, pitch roll, joint angles
//     v << x.tail<nv>();

//     CtactStatusType impact_status;
//     impact_status.setZero();
//     for (size_t foot = 0; foot < 4; ++foot)
//     {
//         if (contact_cur[foot] == 0 && contact_next[foot] == 1)
//         {
//             impact_status[foot] = 1;
//         }
//     }

//     // Update contacts
//     updateContactFrameIds(impact_status);

//     // Run KKT impact dynamics
//     KKTImpact();

//     // Update post-impact state
//     xnext.setZero(xs);
//     xnext.head(18) = q;
//     xnext.tail(18) = v_post_imp;
// }


// template <typename double>
// void QUADKD<double>::impact_partial(DMat<double> &df_dx, DMat<double> &dy_dx,
//                                const DVec<double>& x,
//                                const CtactStatusType &contact_cur,
//                                const CtactStatusType &contact_next)
// {
//    impact_partial(dP_dx, x, contact_cur, contact_next);

//     dy_dx.setZero(ys, xs);
//     for (size_t i = 0; i < N_contacts; i++)
//     {
//         dy_dx.block<3, nq>(3 * contactFootIds_cur[i], 0) = dImp_dq.block(i, 0, 3, nq);
//         dy_dx.block<3, nv>(3 * contactFootIds_cur[i], nq) = dImp_dv.block(i, 0, 3, nv);
//     }
// }


// template <typename double>

// void QUADKD<double>::impact_partial(DMat<double>& df_dx,
//                                const DVec<double>& x,
//                                const CtactStatusType& contact_cur,
//                                const CtactStatusType& contact_next)
// {
//     // Update q, v
//     q << x.head<nq>(); // x,y,z, yaw, pitch roll, joint angles
//     v << x.tail<nv>(); // vx, vy, vz, yaw rate, pitch rate, roll rate, joint vel

//     CtactStatusType impact_status;
//     impact_status.setZero();
//     for (size_t foot = 0; foot < 4; ++foot)
//     {
//         if (contact_cur[foot] == 0 && contact_next[foot] == 1)
//         {
//             impact_status[foot] = 1;
//         }
//     }

//     // Update contacts
//     updateContactFrameIds(impact_status);

//     // Run KKT Impact derivatives
//     KKTImpactDerivatives();

//     dP_dx.setZero(xs, xs);
//     dP_dx.topLeftCorner(nq, nq) = MatMN<double, nq, nq>::Identity();
//     dP_dx.bottomLeftCorner(nv, nq) = dvpost_dq;
//     dP_dx.bottomRightCorner(nv, nv) = dvpost_dv;
// }

void QUADKD::updateContactFrameIds(const CtactStatusType &contact)
{
    contactFrameIds_cur.clear();
    contactFootIds_cur.clear();
    for (size_t foot(0); foot < 4; ++foot)
    {
        if (contact[foot] > 0)
        {
            contactFrameIds_cur.push_back(contactFootFrameIds[foot]);
            contactFootIds_cur.push_back(foot);
        }
    }
    N_contacts = contactFrameIds_cur.size();
}

void QUADKD::get_contactFootHeights(
    DVec<double> &EE_heights,
    const StateType &x,
    const CtactStatusType &contact)
{
    if (contact.sum() > 0)
    {
        updateContactFrameIds(contact);
        EE_heights.setZero(N_contacts);
        pinocchio::forwardKinematics(pin_model, pin_data, x.head<nq>());
        for (size_t i = 0; i < N_contacts; i++)
        {
            pinocchio::updateFramePlacement(pin_model, pin_data, contactFrameIds_cur[i]);
            EE_heights[i] = pin_data.oMf[contactFrameIds_cur[i]].translation()[2];
        }
    }
}

void QUADKD::get_footXYPositions(
    VecM<double, 8> &EE_XY,
    const StateType &x)
{
    EE_XY.setZero();
    pinocchio::forwardKinematics(pin_model, pin_data, x.head<nq>());
    for (size_t i = 0; i < 4; i++)
    {
        pinocchio::updateFramePlacement(pin_model, pin_data, contactFootFrameIds[i]);
        EE_XY.segment<2>(2 * i) = pin_data.oMf[contactFootFrameIds[i]].translation().head<2>();
    }
}

void QUADKD::get_footPositions(
    VecM<double, 3> EE_pos[4],
    const StateType &x)
{
    pinocchio::forwardKinematics(pin_model, pin_data, x.head<nq>());
    for (size_t i = 0; i < 4; i++)
    {
        pinocchio::updateFramePlacement(pin_model, pin_data, contactFootFrameIds[i]);
        EE_pos[i] = pin_data.oMf[contactFootFrameIds[i]].translation();
    }
}


void QUADKD::get_foot2BPositions(VecM<double, 3> EE_pos[4],
    const StateType &x)
{
    // 直接从 x 中取出数据并赋值给临时变量
    VecM<double, nq> q_temp = x.head<nq>();  // 取出头部前 nq 个元素，并赋给非 const 临时变量
    VecM<double, nv> v_temp = x.tail<nv>();  // 取出尾部前 nv 个元素，并赋给非 const 临时变量
    // 身体的位姿/速度和角速度设为0
    q_temp.head<7>().setZero();
    q_temp[6] = 1.0; // 四元数的w 
    v_temp.head<6>().setZero();
    pinocchio::forwardKinematics(pin_model, pin_data, q_temp, v_temp);
    for (size_t i = 0; i < 4; i++)
    {
        pinocchio::updateFramePlacement(pin_model, pin_data, contactFootFrameIds[i]);
        EE_pos[i] = pin_data.oMf[contactFootFrameIds[i]].translation();
        // pinocchio::updateFramePlacement(pin_model, pin_data, contactFootFrameIds[i]);
        //  // 获取身体坐标系到世界坐标系的变换矩阵 0T1
        // Eigen::Affine3d body_in_world = pin_data.oMf[bodyFrameId];
        // // 获取足端相对于世界坐标系的变换矩阵 0T2 = 0T1 * 1T2
        // Eigen::Affine3d foot_in_world = pin_data.oMf[contactFootFrameIds[i]];
        // // 计算足端相对于身体坐标系的变换 1T2 = 0T1_inv * 0T2   
        // Eigen::Affine3d foot_in_body = body_in_world.inverse() * foot_in_world;
        // // 获取相对于身体坐标系的足端位置
        // EE_pos[i] = foot_in_body.translation().head<3>();
    }
}

void QUADKD::get_footVelocities(
    VecM<double,3> EE_vel[4], 
    const StateType &x)
{
    const auto& q_temp = x.head<nq>();
    const auto& v_temp = x.tail<nv>();
    pinocchio::forwardKinematics(pin_model, pin_data, q_temp, v_temp);
    for (size_t i = 0; i < 4; i++)
    {
        pinocchio::updateFramePlacement(pin_model, pin_data, contactFootFrameIds[i]);        

        EE_vel[i] = pinocchio::getFrameVelocity(pin_model, pin_data, contactFootFrameIds[i], pinocchio::LOCAL_WORLD_ALIGNED).toVector().head(3);        
    }
}

void QUADKD::get_foot2BVelocities(
    VecM<double,3> EE_vel[4],
    const StateType &x)
{
    // 直接从 x 中取出数据并赋值给临时变量
    VecM<double, nq> q_temp = x.head<nq>();  // 取出头部前 nq 个元素，并赋给非 const 临时变量
    VecM<double, nv> v_temp = x.tail<nv>();  // 取出尾部前 nv 个元素，并赋给非 const 临时变量
    // 身体的位姿/速度和角速度设为0
    q_temp.head<7>().setZero();  
    q_temp[6] = 1.0; // 四元数的w 
    v_temp.head<6>().setZero();
    
    pinocchio::forwardKinematics(pin_model, pin_data, q_temp, v_temp);
    for (size_t i = 0; i < 4; i++)
    {
        pinocchio::updateFramePlacement(pin_model, pin_data, contactFootFrameIds[i]);        
        // EE_vel[i] = pinocchio::getFrameVelocity(pin_model, pin_data, contactFootFrameIds[i], pinocchio::LOCAL_WORLD_ALIGNED).toVector().head(3);  
        EE_vel[i] = pinocchio::getFrameVelocity(pin_model, pin_data, contactFootFrameIds[i], pinocchio::LOCAL).toVector().head(3);
    }
}




void QUADKD::get_contactFootJacobians(
    DMat<double> &J_EE, 
    const StateType &x, 
    const CtactStatusType &contact
)
{
    if (contact.sum() > 0)
    {
        updateContactFrameIds(contact);
        pinocchio::computeJointJacobians(pin_model, pin_data, x.head<nq>());
        J_EE.setZero(3 * N_contacts, nv);
        for (size_t i(0); i < N_contacts; ++i)
        {
            // Get spatial Jacobian
            J_6D.setZero();
            pinocchio::getFrameJacobian(pin_model, pin_data, contactFrameIds_cur[i], pinocchio::LOCAL_WORLD_ALIGNED, J_6D);

            // The top three rows of spatial Jacian corresponds to translation
            J_EE.block(3 * i, 0, 3, pin_model.nv) = J_6D.topRows(3);
        }
    }
}

void QUADKD::get_footJacobiansBodyAngVel(MatMN<double, 12, nv> jacobian,
    const VecM<double, nq>& q_data)
{
    pinocchio::computeJointJacobians(pin_model, pin_data, q_data);
    jacobian.setZero();

    for (size_t i(0); i < 4; ++i)
    {
        pinocchio::updateFramePlacement(pin_model, pin_data, contactFootFrameIds[i]);

        // Get spatial Jacobian
        J_6D.setZero();
        pinocchio::getFrameJacobian(pin_model, pin_data, contactFootFrameIds[i], pinocchio::LOCAL, J_6D);

        // The top three rows of spatial Jacian corresponds to translation
        jacobian.block(3 * i, 0, 3, 18) = J_6D.topRows(3); 
    }
}

void QUADKD::get_footJacobiansWorldAngVel(MatMN<double, 12, nv> jacobian,
    const VecM<double, nq>& q_data)
{
    pinocchio::computeJointJacobians(pin_model, pin_data, q_data);
    jacobian.setZero();

    for (size_t i(0); i < 4; ++i)
    {
        pinocchio::updateFramePlacement(pin_model, pin_data, contactFootFrameIds[i]);

        // Get spatial Jacobian
        J_6D.setZero();
        pinocchio::getFrameJacobian(pin_model, pin_data, contactFootFrameIds[i], pinocchio::LOCAL_WORLD_ALIGNED, J_6D);

        // The top three rows of spatial Jacian corresponds to translation
        jacobian.block(3 * i, 0, 3, 18) = J_6D.topRows(3); 
    }
}



// template <typename double>
// void QUADKD<double>::KKTContactDynamics()
// {
//     GRF.setZero();
//     J_activeEE.setZero(3 * N_contacts, nv);
//     if (N_contacts > 0)
//     {
//         // Run forward kinematics, and compute the drift term Jdot * qdot
//         pinocchio::forwardKinematics(pin_model, pin_data, q, v, VecM<double, nv>::Zero());

//         // Compute contact Jacobian for each contact point
//         pinocchio::computeJointJacobians(pin_model, pin_data);        
//         for (size_t i(0); i < N_contacts; ++i)
//         {
//             // Update contact foot placement
//             pinocchio::updateFramePlacement(pin_model, pin_data, contactFrameIds_cur[i]);

//             // Get spatial Jacobian
//             J_6D.setZero();
//             pinocchio::getFrameJacobian(pin_model, pin_data, contactFrameIds_cur[i], pinocchio::LOCAL_WORLD_ALIGNED, J_6D);

//             // The top three rows of spatial Jacian corresponds to translation
//             J_activeEE.block(3 * i, 0, 3, pin_model.nv) = J_6D.topRows(3);
//         }
        
//         gamma_activeEE.setZero(3 * N_contacts);
//         for (size_t i(0); i < N_contacts; ++i)
//         {
//             // Get spatial acceleration of contact frame            

//             // Linear component of spatial acceleration
//             gamma_activeEE.segment(3 * i, 3) = pinocchio::getFrameAcceleration(pin_model, pin_data, contactFrameIds_cur[i], pinocchio::LOCAL_WORLD_ALIGNED).linear();

//             // Convert to conventional acceleration
//             vc_6D = pinocchio::getFrameVelocity(pin_model, pin_data, contactFrameIds_cur[i], pinocchio::LOCAL_WORLD_ALIGNED).toVector();
//             vv_c = vc_6D.head(3);
//             vw_c = vc_6D.tail(3);
//             gamma_activeEE.segment(3 * i, 3) += vw_c.cross(vv_c);

//             // Bamguart stabilization                        
//             gamma_activeEE.segment(3 * i, 3) += 2 * BG_alpha*vv_c;            
//         }
//         pinocchio::crba(pin_model, pin_data, q);
//         pinocchio::nonLinearEffects(pin_model, pin_data, q, v);        
//         qdd = pinocchio::forwardDynamics(pin_model, pin_data, tau, J_activeEE, gamma_activeEE, 1e-12);

//         // Map contact force
//         for (size_t i = 0; i < N_contacts; i++)
//         {
//             GRF.segment<3>(3 * contactFootIds_cur[i]) = pin_data.lambda_c.segment(3 * i, 3);
//         }
//     }
//     else
//     {
//         pinocchio::aba(pin_model, pin_data, q, v, tau);
//         qdd = pin_data.ddq;
//     }
// }

// template <typename double>
// void QUADKD<double>::KKTImpact()
// {
//     // Run forward kinematics
//     pinocchio::forwardKinematics(pin_model, pin_data, q);

//     // Compute contact Jacobian for each contact point
//     pinocchio::computeJointJacobians(pin_model, pin_data);
//     impulse.setZero();
//     J_activeEE.setZero(3 * N_contacts, nv);
//     for (size_t i(0); i < N_contacts; ++i)
//     {   
//         // Update contact foot placement
//         pinocchio::updateFramePlacement(pin_model, pin_data, contactFrameIds_cur[i]);

//         // Get spatial Jacobian
//         J_6D.setZero();
//         pinocchio::getFrameJacobian(pin_model, pin_data, contactFrameIds_cur[i], pinocchio::LOCAL_WORLD_ALIGNED, J_6D);

//         // The top three rows of spatial Jacian corresponds to translation
//         J_activeEE.block(3 * i, 0, 3, pin_model.nv) = J_6D.topRows(3);
//     }
//     pinocchio::impulseDynamics(pin_model, pin_data, q, v, J_activeEE);

//     v_post_imp = pin_data.dq_after;

//     for (size_t i = 0; i < N_contacts; i++)
//     {
//         impulse.segment<3>(3 * contactFootIds_cur[i]) = pin_data.impulse_c.segment<3>(i);
//     }    
// }

// template <typename double>
// void QUADKD<double>::KKTContactDynamicsDerivatives()
// {
//     // Improvement needed here to avoid re-calling the contact dynamics
//     // This function will compute the Jacobians meeded for KKT inverse, qdd needed for RENA
//     KKTContactDynamics();

//     // Compute the inverse of the KKT matrix
//     Kinv.setZero(nv + 3 * N_contacts, nv + 3 * N_contacts);
//     pinocchio::computeKKTContactDynamicMatrixInverse(pin_model, pin_data, q, J_activeEE, Kinv);

//     // Partial w.r.t fully actuated joint torque, need to right-multiply the selection matrix later
//     dqdd_dtau = Kinv.topRows(nv).leftCols(nv);
//     dGRF_dtau = -Kinv.bottomRows(3 * N_contacts).leftCols(nv);

//     // Derivatives of inverse dynamics (assuming no contacts)
//     pinocchio::computeRNEADerivatives(pin_model, pin_data, q, v, qdd);
//     auto dtau_dv = pin_data.dtau_dv;
//     auto dtau_dq = pin_data.dtau_dq;

//     // Account for contacts in inverse dynamics
//     computeContactForceDerivatives(q, GRF);
//     dtau_dq -= dJTF_dq;

//     /* KKT dynamics partial w.r.t. q and v */
//     // Compute the partials of foot accerleration
//     computeFootAccDerivatives();

//     // Bamguart stabilization
//     computeFootVelDerivatives(q, v);
//     da_dq_activeEE += 2 * BG_alpha * dv_dq_activeEE;    
//     da_dv_activeEE += 2 * BG_alpha * J_activeEE;

//     // Compute dqdd_dq, dGRF_dq
//     dqdd_dq = -Kinv.topRows(nv).leftCols(nv) * dtau_dq;
//     dqdd_dq -= Kinv.topRows(nv).rightCols(3 * N_contacts) * da_dq_activeEE;

//     dGRF_dq = Kinv.bottomRows(3 * N_contacts).leftCols(nv) * dtau_dq;
//     dGRF_dq += Kinv.bottomRows(3 * N_contacts).rightCols(3 * N_contacts) * da_dq_activeEE;

//     // Compute dqdd_dv, dGRF_dv
//     dqdd_dv = -Kinv.topRows(nv).leftCols(nv) * dtau_dv;
//     dqdd_dv -= Kinv.topRows(nv).rightCols(3 * N_contacts) * da_dv_activeEE;

//     dGRF_dv = Kinv.bottomRows(3 * N_contacts).leftCols(nv) * dtau_dv;
//     dGRF_dv += Kinv.bottomRows(3 * N_contacts).rightCols(3 * N_contacts) * da_dv_activeEE;    

// }

// template <typename double>
// void QUADKD<double>::KKTImpactDerivatives()
// {
//     // Compute contact Jacobians needed for KKT matrix, and v_pose, and impulse needed for RNEA
//     KKTImpact(); // Improvement needed here to avoid re-computing the impulse

//     // Derivatives of ID, assuming no external forces, and zero velocith
//     pinocchio::computeRNEADerivatives(pin_model, pin_data, q, VecM<double, 18>::Zero(), v_post_imp - v);
//     auto dtau_dq = pin_data.dtau_dq;

//     MatMN<double, nv, nv> dgrav_dq;
//     dgrav_dq.setZero();
//     // Generalized gravity is not active in impulse dynamics, so we would like to take this out
//     pinocchio::computeGeneralizedGravityDerivatives(pin_model, pin_data, q, dgrav_dq);

//     // Correct dtau_dq. Removing the gravity effect
//     dtau_dq -= dgrav_dq;

//     // Account for contacts in inverse dynamics
//     computeContactForceDerivatives(q, impulse);
//     dtau_dq -= dJTF_dq;

//     // Get the KKT Matix inverse
//     Kinv.setZero(nv + 3 * N_contacts, nv + 3 * N_contacts);
//     pinocchio::getKKTContactDynamicMatrixInverse(pin_model, pin_data, J_activeEE, Kinv);

//     computeFootVelDerivatives(q, v_post_imp);

//     dvpost_dq = -Kinv.topLeftCorner(nv, nv) * dtau_dq;
//     dvpost_dq -= Kinv.topRightCorner(nv, 3 * N_contacts) * dv_dq_activeEE;
//     pin_data.M.transpose().triangularView<Eigen::Upper>() = pin_data.M.triangularView<Eigen::Upper>();
//     dvpost_dv = Kinv.topLeftCorner(nv, nv) * pin_data.M;

//     dImp_dq = Kinv.bottomLeftCorner(3 * N_contacts, nv) * dtau_dq;
//     dImp_dq += Kinv.bottomRightCorner(3 * N_contacts, 3 * N_contacts) * dv_dq_activeEE;
//     dImp_dv = Kinv.bottomRightCorner(3 * N_contacts, 3 * N_contacts) * J_activeEE; // Different from what croccodyl has
// }

// template <typename double>
// void QUADKD<double>::updateContactFrameIds(const CtactStatusType &contacts)
// {
//     contactFrameIds_cur.clear();
//     contactFootIds_cur.clear();
//     for (size_t foot(0); foot < 4; ++foot)
//     {
//         if (contacts[foot] > 0)
//         {
//             contactFrameIds_cur.push_back(WBM::contactFootFrameIds[foot]);
//             contactFootIds_cur.push_back(foot);
//         }
//     }
//     N_contacts = contactFrameIds_cur.size();
// }

// /*
//     @brief: Compute the Partial of foot velocity w.r.t. q for all foot
// */
// template <typename double>
// void QUADKD<double>::computeFootVelDerivatives(VecM<double,nq>&q_, VecM<double,nv>&v_)
// {

//     std::vector<double *> arg = {q_.data(), v_.data()};

//     std::vector<double *> res = {dv_dq_EE[0].data(),
//                             dv_dq_EE[1].data(),
//                             dv_dq_EE[2].data(),
//                             dv_dq_EE[3].data()};

//     casadi_interface(arg, res, dv_dq_EE[0].size(), footVelPartialDq,
//                      footVelPartialDq_sparsity_out,
//                      footVelPartialDq_work);

//     // Map to active contacts
//     dv_dq_activeEE.setZero(3 * N_contacts, nv);
//     for (size_t i = 0; i < N_contacts; i++)
//     {
//         dv_dq_activeEE.block(3 * i, 0, 3, nv) = dv_dq_EE[contactFootIds_cur[i]];
//     }
// }

// /*
//     @brief: Compute the Partial of foot velocity w.r.t. q for all foot
// */
// template <typename double>
// void QUADKD<double>::get_footVelDerivatives(MatMN<double, 3, nv> J_EE[4], const StateType& x)
// {
//     VecM<double, nq> q_temp= x.head<nq>();
//     VecM<double, nv> v_temp= x.tail<nv>();

//     std::vector<double *> arg = {q_temp.data(), v_temp.data()};

//     for (int i = 0; i < 4; i++)
//     {
//         J_EE[i].setZero();
//     }
    
//     std::vector<double *> res = {J_EE[0].data(),
//                             J_EE[1].data(),
//                             J_EE[2].data(),
//                             J_EE[3].data()};

//     casadi_interface(arg, res, J_EE[0].size(), footVelPartialDq,
//                      footVelPartialDq_sparsity_out,
//                      footVelPartialDq_work);    
// }

// /*
//     @brief: Compute the Partial of foot acceleration w.r.t. q for all foot
// */
// template <typename double>
// void QUADKD<double>::computeFootAccDerivatives()
// {

//     std::vector<double *> arg = {q.data(), v.data(), qdd.data()};

//     std::vector<double *> res = {da_dq_EE[0].data(),
//                             da_dq_EE[1].data(),
//                             da_dq_EE[2].data(),
//                             da_dq_EE[3].data()};

//     casadi_interface(arg, res, da_dq_EE[0].size(), footAccPartialDq,
//                      footAccPartialDq_sparsity_out,
//                      footAccPartialDq_work);

//     res.clear();

//     for (auto &da_dv : da_dv_EE)
//     {
//         res.push_back(da_dv.data());
//     }

//     casadi_interface(arg, res, da_dv_EE[0].size(), footAccPartialDv,
//                      footAccPartialDv_sparsity_out,
//                      footAccPartialDv_work);

//     // Map to active contacts
//     da_dq_activeEE.setZero(3 * N_contacts, nv);
//     da_dv_activeEE.setZero(3 * N_contacts, nv);
//     for (size_t i = 0; i < N_contacts; i++)
//     {
//         da_dq_activeEE.block(3 * i, 0, 3, nv) = da_dq_EE[contactFootIds_cur[i]];
//         da_dv_activeEE.block(3 * i, 0, 3, nv) = da_dv_EE[contactFootIds_cur[i]];
//     }
// }

// /*
//     @Brief: Compute Partial of JTF w.r.t. q for all foot
// */
// template <typename double>
// void QUADKD<double>::computeContactForceDerivatives(VecM<double,nq>&q_, VecM<double,12>&GRF_)
// {
//     std::vector<double *> arg = {q_.data(), GRF_.data()};

//     std::vector<double *> res = {dJTF_dq_EE[0].data(),
//                             dJTF_dq_EE[1].data(),
//                             dJTF_dq_EE[2].data(),
//                             dJTF_dq_EE[3].data()};

//     casadi_interface(arg, res, dJTF_dq_EE[0].size(), footForcePartialDq,
//                      footForcePartialDq_sparsity_out,
//                      footForcePartialDq_work);

//     // Use only the active contacts
//     dJTF_dq.setZero();
//     for (size_t i = 0; i < N_contacts; i++)
//     {
//         dJTF_dq += dJTF_dq_EE[contactFootIds_cur[i]];
//     }
// }


void QUADKD::printModelInfo()
{
    // Print model information
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "--------------- Model Information -----------------");
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Robot name: %s", pin_model.name.c_str());
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Number of joints: %d", pin_model.njoints);
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Number of bodies: %d", pin_model.nbodies);
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Number of position variables nq: %d", pin_model.nq);
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Number of velocity variables nv: %d", pin_model.nv);

    // 打印关节信息
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "--------------- Joint Information -----------------");
    for (int j = 0; j < pin_model.njoints; ++j) {
        RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Joint %d name: %s", j, pin_model.names[j].c_str());
    }

    // 打印帧信息
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "--------------- Frame Information -----------------");
    for (const auto& frame : pin_model.frames) {
        RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Frame id: %ld Frame name: %s", pin_model.getFrameId(frame.name), frame.name.c_str());
    }

    // 打印接触信息
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "--------------- Current Contact Information -----------------");
    // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Number of contacts: %d", N_contacts);
    for (const auto& f : contactFootFrameIds) {
        RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "contactFrameId = %ld frameName: %s", f, pin_model.frames[f].name.c_str());
    }
}



bool QUADKD::worldToFootIK_WorldFrame(int leg_index,
                                  const Eigen::Vector3d &body_pos,
                                  const Eigen::Vector3d &body_rpy,
                                  const Vec3<double> &foot_pos_world,
                                  Vec3<double> &joint_state)
{
    tf2::Quaternion quat_tf;
    geometry_msgs::msg::Quaternion quat_msg;
    quat_tf.setRPY(body_rpy[0], body_rpy[1], body_rpy[2]);
    Eigen::VectorXd q(nq);  // 例如，包含机器人所有关节的位置
    q.setZero();
    q(0) = body_pos[0];  // 位置 x
    q(1) = body_pos[1];  // 位置 y
    q(2) = body_pos[2];  // 位置 z
    q(3) = quat_tf.x();  // 四元数 x
    q(4) = quat_tf.y();  // 四元数 y
    q(5) = quat_tf.z();  // 四元数 z
    q(6) = quat_tf.w();  // 四元数 w

    // 使用 Pinocchio 进行前向运动学计算，获取机器人的当前状态
    pinocchio::forwardKinematics(pin_model, pin_data, q);
    pinocchio::updateFramePlacements(pin_model, pin_data);  // <--- 必须的！
    
    // 计算脚的位置在腿基坐标系中的位置
    Vec3<double> foot_pos_legbase;

    // 通过前向运动学计算，获取每个关节（hip）的姿态， 即每条腿的基座legbase
    pinocchio::SE3 legbase_to_world = pin_data.oMf[hipFrameIds[leg_index]];  // 获取该腿在世界坐标系中的位姿

    // 将脚的目标位置（在世界坐标系中）转换为腿基坐标系中的位置
    pinocchio::SE3 foot_target;
    foot_target.translation() = foot_pos_world;
    foot_target.rotation() = I3;
    foot_pos_legbase = (legbase_to_world.inverse() * foot_target).translation();
    // 调用 legbaseToFootIK_LegbaseFrame 来计算关节状态
    //输出leg_index, legbase_to_world.translation(), foot_pos_legbase 
    // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "leg_index: %d, legbase_to_world: %f %f %f, foot_pos_legbase: %f %f %f", leg_index, legbase_to_world.translation()[0], legbase_to_world.translation()[1], legbase_to_world.translation()[2], foot_pos_legbase[0], foot_pos_legbase[1], foot_pos_legbase[2]);
    
    return legbaseToFootIK_LegbaseFrame(leg_index, foot_pos_legbase, joint_state);

    // const auto& q_temp = x.head<nq>();
    // const auto& v_temp = x.tail<nv>();
    // pinocchio::forwardKinematics(pin_model, pin_data, q_temp, v_temp);

    // // set the foot target in world frame
    // pinocchio::SE3 foot_target;
    // foot_target.translation() = foot_pos_world;
    // foot_target.rotation() = I3;

    // bool success = pinocchio::inver
    // contactFootFrameIds[leg_index]

}

bool QUADKD::legbaseToFootIK_LegbaseFrame(int leg_index,
                                       const Vec3<double> &foot_pos_legbase,
                                       Vec3<double> &joint_state)
{
    // int base_index = 7 + 3 * leg_index; // 腿leg_index的index

    // KDL::Frame frame_leg;
    // frame_leg.p = KDL::Vector(foot_pos_legbase[0], foot_pos_legbase[1], foot_pos_legbase[2]);
    // frame_leg.M = KDL::Rotation::Identity();

    // // 当前腿的关节角度作为初始猜测
    // KDL::JntArray q_init(3);
    // q_init(0) = x[base_index];  
    // q_init(1) = x[base_index + 1];
    // q_init(2) = x[base_index + 2];
    // KDL::JntArray q(3);
    // int result = ik_pose_solvers_[leg_index]->CartToJnt(q_init, frame_leg, q);
    // if (result >= 0) {
    //     joint_state[0] = q(0);
    //     joint_state[1] = q(1);
    //     joint_state[2] = q(2);
    //     return true;  // IK求解成功
    // }
    // return false;  // IK求解失败
    float _sideSign;
    // leg_index 的顺序是0 - FL,1- FR,2- RL,3-RR
    if (leg_index == 1 || leg_index == 3)
        _sideSign = -1; // 右侧腿
    else if (leg_index == 0 || leg_index == 2)
        _sideSign = 1; // 左侧腿
    else{
        RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Invalid leg index: %d", leg_index);
        return false; // 无效的腿索引
    }

    float q1, q2, q3; // Hip, Thigh, Calf
    float b2y, b3z, b4z, a, b, c;
    // Go2 腿连杆长度数据
    const float _abadLinkLength = 0.0955;
    const float _hipLinkLength = 0.213;
    const float _kneeLinkLength = 0.213;


    b2y = _abadLinkLength * _sideSign;
    b3z = -_hipLinkLength;
    b4z = -_kneeLinkLength;
    a = _abadLinkLength;
    c = sqrt(pow(foot_pos_legbase[0], 2) + pow(foot_pos_legbase[1], 2) + pow(foot_pos_legbase[2], 2)); // whole length
    b = sqrt(pow(c, 2) - pow(a, 2)); // distance between shoulder and footpoint

    float L = sqrt(pow(foot_pos_legbase[1],2)+pow(foot_pos_legbase[2],2)-pow(b2y,2));
    q1 = atan2(foot_pos_legbase[2]*b2y+foot_pos_legbase[1]*L, foot_pos_legbase[1]*b2y-foot_pos_legbase[2]*L);

    float temp;
    temp = (pow(b3z, 2) + pow(b4z, 2) - pow(b, 2))/(2*fabs(b3z*b4z));
    if(temp>1) temp = 1;
    if(temp<-1) temp = -1;
    q3 = acos(temp);
    q3 = -(M_PI - q3); //0~180

    float a1, a2, m1, m2;
    a1 = foot_pos_legbase[1]*sin(q1) - foot_pos_legbase[2]*cos(q1);
    a2 = foot_pos_legbase[0];
    m1 = b4z*sin(q3);
    m2 = b3z + b4z*cos(q3);
    q2 = atan2(m1*a1+m2*a2, m1*a2-m2*a1);

    joint_state[0] = q1;
    joint_state[1] = q2;
    joint_state[2] = q3;

    // 输出leg_index，foot_pos_legbase，joint_state
    // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "leg_index: %d, joint_state: [%f, %f, %f]", leg_index, joint_state[0], joint_state[1], joint_state[2]);
    return true;  // IK求解成功

}


void QUADKD::worldToNominalHipFKWorldFrame(
    int leg_index, const Eigen::Vector3d &body_pos,
    const Eigen::Vector3d &body_rpy,
    Eigen::Vector3d &nominal_hip_pos_world){
    // Compute transforms
   // Transform from RPY to quat msg
    tf2::Quaternion quat_tf;
    geometry_msgs::msg::Quaternion quat_msg;
    quat_tf.setRPY(body_rpy[0], body_rpy[1], body_rpy[2]);
    Eigen::VectorXd q(nq);  // 例如，包含机器人所有关节的位置
    q.setZero();
    q(0) = body_pos[0];  // 位置 x
    q(1) = body_pos[1];  // 位置 y
    q(2) = body_pos[2];  // 位置 z
    q(3) = quat_tf.x();  // 四元数 x
    q(4) = quat_tf.y();  // 四元数 y
    q(5) = quat_tf.z();  // 四元数 z
    q(6) = quat_tf.w();  // 四元数 w

    // 使用 Pinocchio 进行前向运动学计算，获取机器人的当前状态
    pinocchio::forwardKinematics(pin_model, pin_data, q);
    pinocchio::updateFramePlacements(pin_model, pin_data);  // <--- 必须的！

    // Compute transform from body to legbase
    nominal_hip_pos_world = pin_data.oMf[thighFrameIds[leg_index]].translation();  // 获取该关节的位置

}

//  void QUADKD::getJacobianGenCoord(const StateType &x,
//                              DMat<double> &jacobian)
// {
//     // pinocchio uses Jacobian w.r.t. floating base angular velocity in body frame,
//     // which is multiplied by Jacobian to map it to Euler angle change rate here
//     // 使用 Pinocchio 计算机器人关节的雅可比矩阵
//     // 使用 Pinocchio 计算机器人关节的雅可比矩阵
//     pinocchio::computeJointJacobians(pin_model, pin_data, x.head<nq>());
    
//     // 获取机器人状态中的位置和速度
//     Vec3<double> body_pos = x.head<3>();  // 提取机器人的位置
//     Vec3<double> body_rpy = x.segment<3>(3);  // 提取机器人的姿态（roll, pitch, yaw）

//     // 对于每个脚，计算其雅可比矩阵
//     for (size_t i = 0; i < 4; ++i) {
//         // 获取每个脚的雅可比矩阵
//         pinocchio::updateFramePlacement(pin_model, pin_data, contactFootFrameIds[i]);

//         // 获取空间雅可比矩阵（6D：3个平移自由度 + 3个旋转自由度）
//         J_6D.setZero();  // 空间雅可比矩阵
//         pinocchio::getFrameJacobian(pin_model, pin_data, contactFootFrameIds[i], pinocchio::LOCAL_WORLD_ALIGNED, J_6D);

//         // 提取雅可比矩阵的前三行，表示与脚部的平移相关的部分
//         Eigen::MatrixXd J_translation = J_6D.topRows(3);

//         // 计算浮动基角速度转换矩阵
//         Eigen::MatrixXd transform_jac(3, 3);
//         transform_jac << 1, 0, -sin(body_rpy[2]),
//                          0, cos(body_rpy[0]), cos(body_rpy[2]) * sin(body_rpy[0]),
//                          0, -sin(body_rpy[0]), cos(body_rpy[0]) * cos(body_rpy[2]);

//         // 更新雅可比矩阵：乘以旋转矩阵，转换为欧拉角的变化率
//         jacobian.block(3 * i, 15, 3, 3) = J_translation * transform_jac;
//     }
// }


// void QUADKD::getJacobianBodyAngVel(const StateType &x,
//                                DMat<double> &jacobian)
// {
//     jacobian.setZero(); // 12 x 18 matrix
//     MatMN<double, 3, nq> J_EE[4];
//     get_footJacobians(J_EE, x);
//     for (int i = 0; i < 4; i++) {
//         jacobian.block(3 * i, 0, 3, 18) = J_EE[i];
//     }  
// }
// void QUADKD::getJacobianWorldAngVel(const StateType &x,
//                                 DMat<double> &jacobian)
// {
    
// }

void QUADKD::computeInverseDynamics(const StateType &x,
                                const Eigen::VectorXd &foot_acc,
                                const Eigen::VectorXd &grf,
                                const std::vector<int> &contact_mode,
                                Eigen::VectorXd &tau)
{
    // 直接从 x 中取出数据并赋值给临时变量
    VecM<double, nq> q_temp = x.head<nq>();  // 取出头部前 nq 个元素，并赋给非 const 临时变量
    VecM<double, nv> v_temp = x.tail<nv>();  // 取出尾部前 nv 个元素，并赋给非 const 临时变量

    // Compute jacobians
    DMat<double> jacobian(nu, nv); // nu = 12 rows for 4 feet, nv = 18 columns for full state
    get_footJacobiansBodyAngVel(jacobian, q_temp);
    
    // Compute the equivalent force in generalized coordinates
    Eigen::VectorXd tau_stance = -jacobian.transpose() * grf; // 18 x 1 vector
    // Eigen::VectorXd tau_stance = -jacobian.block(0, np, 12, 12).transpose() * grf;

    // Compute 运动方程
    pinocchio::crba(pin_model, pin_data, q_temp);  // 计算惯性矩阵M(q),pin_data.M(上三角惯性矩阵)
    pin_data.M.transpose().triangularView<Eigen::Upper>() = pin_data.M.triangularView<Eigen::Upper>(); // 将上三角矩阵转化为对角矩阵，完整的pin_date.M
    pinocchio::nonLinearEffects(pin_model, pin_data, q_temp, v_temp);  // 计算非线性效应,pin_model.nle(科里奥利和重力项)

    // 计算 J_dot * q_dot
    // Run forward kinematics, and compute the drift term Jdot * qdot
    pinocchio::forwardKinematics(pin_model, pin_data, q_temp, v_temp, VecM<double, nv>::Zero());
    pinocchio::updateFramePlacements(pin_model, pin_data);  // <--- 必须的！
    VecM<double, 12> foot_acc_J_dot; 
    for (size_t i = 0; i < 4; i++) {
        // Linear component of spatial acceleration
        foot_acc_J_dot.segment(3 * i, 3) =
            pinocchio::getFrameAcceleration(pin_model, pin_data, contactFootFrameIds[i], pinocchio::LOCAL_WORLD_ALIGNED).linear(); // 获取每个脚的加速度
    }

    // Compute constraint Jacobian A and A_dot*q_dot
    int constraints_num =
        3 * std::count(contact_mode.begin(), contact_mode.end(), true);
    Eigen::MatrixXd A(constraints_num, nv);
    Eigen::VectorXd A_dotq_dot(constraints_num);
    int constraints_count = 0;
    for (size_t i = 0; i < 4; i++) {
        if (contact_mode.at(i)) {
            A.block(3 * constraints_count, 0, 3, nv) =
                jacobian.block(3 * i, 0, 3, nv);
            A_dotq_dot.segment(3 * constraints_count, 3) =
                foot_acc_J_dot.segment(3 * i, 3);
            constraints_count++;
        }
    }

    // Compute J_dot*q_dot
    Eigen::VectorXd foot_acc_q_ddot = foot_acc - foot_acc_J_dot;

    // Compuate damped jacobian inverser
    Eigen::MatrixXd jacobian_inv =
        math_utils::sdlsInv(jacobian.block(0, np, 12, 12));

    // In the EOM, we know M, N, tau_grf, and a = J_b*q_ddot_b + J_l*q_ddot_l,
    // we need to solve q_ddot_b and tau_swing
    Eigen::MatrixXd blk_mat =
        Eigen::MatrixXd::Zero(nv + constraints_num, nv + constraints_num);
    blk_mat.block(0, 0, np, np) =
        -pin_data.M.block(0, 0, np, np) +
        pin_data.M.block(0, np, np, 12) * jacobian_inv * jacobian.block(0, 0, 12, np);
    blk_mat.block(np, 0, 12, np) =
        -pin_data.M.block(np, 0, 12, np) +
        pin_data.M.block(np, np, 12, 12) * jacobian_inv * jacobian.block(0, 0, 12, np);
    // Fill the diagonal blocks for the stance legs
    for (size_t i = 0; i < 4; i++) {
        if (!contact_mode.at(i)) {
            blk_mat.block(3 * i + np, 3 * i + np, 3, 3).diagonal().fill(1);
        }
    }

    blk_mat.block(0, nv, nv, constraints_num) = -A.transpose();
    blk_mat.block(nv, 0, constraints_num, np) =
        -A.leftCols(np) +
        A.rightCols(12) * jacobian_inv * jacobian.block(0, 0, 12, np);
    
    // Perform inverse dynamics
    Eigen::VectorXd tau_swing(12), blk_sol(nv + constraints_num),
        blk_vec(nv + constraints_num);
    blk_vec.segment(0, np) << pin_data.nle.segment(0, np) + pin_data.M.block(0, np, np, 12) *
                                                   jacobian_inv *
                                                   foot_acc_q_ddot;
    blk_vec.segment(np, 12) << pin_data.nle.segment(np, 12) +
                                  pin_data.M.block(np, np, 12, 12) * jacobian_inv *
                                      foot_acc_q_ddot -
                                  tau_stance.segment(np, 12);
    blk_vec.segment(nv, constraints_num)
        << A_dotq_dot + A.rightCols(12) * jacobian_inv * foot_acc_q_ddot;
    blk_sol = blk_mat.bdcSvd(Eigen::ComputeThinU | Eigen::ComputeThinV)
                  .solve(blk_vec);
    tau_swing = blk_sol.segment(np, 12);

    // Convert the order back
    for (size_t i = 0; i < 4; i++) {
        if (contact_mode.at(i)) {
            tau.segment(3 * i, 3) =
                tau_stance.segment(np + 3 * i, 3);
            // tau.segment(3 * i, 3) =
            //     tau_stance.segment(3 * i, 3);
        } else {
            tau.segment(3 * i, 3) =
                tau_swing.segment(3 * i, 3);
        }
    }

    // Check inf or nan
    if (!(tau.array() == tau.array()).all() ||
        !((tau - tau).array() == (tau - tau).array()).all()) {
        tau.setZero();
    }
    
}

void QUADKD::computeTorque(const StateType &x, const Eigen::VectorXd &grf, Eigen::VectorXd &tau)
{
    std::vector<std::shared_ptr<KDL::ChainJntToJacSolver>> jac_solvers_;
    std::vector<KDL::Chain> chains_ = {fl_chain_, fr_chain_, rl_chain_, rr_chain_};
    for (int i = 0; i < 4; i++) {
        jac_solvers_.push_back(std::make_shared<KDL::ChainJntToJacSolver>(chains_[i]));
    }
    

    for (int i = 0; i < 4; i++) {
        // Compute the Jacobian
        KDL::Jacobian jacobian(chains_[i].getNrOfJoints());
        KDL::JntArray joint_positions(chains_[i].getNrOfJoints());
        for (int j = 0; j < chains_[i].getNrOfJoints(); j++) {
            joint_positions(j) = x(7+ 3 * i + j);
        }
        jac_solvers_[i]->JntToJac(joint_positions, jacobian);
        // Compute the torque
        Vec3<double> grfi = grf.segment<3>(3 * i);
        tau.segment<3>(3 * i) = - jacobian.data.topRows(3).transpose() * grfi;
    }

}


bool QUADKD::convertCentroidalToFullBody(const StateType &x,
                                         const DVec<double> &foot_positions,
                                         const DVec<double> &foot_velocities,
                                         const DVec<double> &grfs,
                                         DVec<double> &joint_positions,
                                         DVec<double> &joint_velocities,
                                         DVec<double> &torques) 
{
    // Assume the conversion is exact unless a check below fails
    bool is_exact = true;
    VecM<double, nq> q_temp = x.head<nq>();
    VecM<double, nv> v_temp = x.tail<nv>();
    // // Extract kinematic quantities (position and orientation from body_state)
    Vec3<double> body_pos = x.head<3>();
    Vec4<double> body_quat = x.segment<4>(3);
    Mat3<double> Rot = math::quadToRotMat(body_quat);
    Vec3<double> body_rpy = math::rotMatToRPY(Rot);

    // Vec3<double> body_rpy = x.segment<3>(3);
    auto t_start = std::chrono::steady_clock::now();
    // Perform IK for each leg
    for (int i = 0; i < 4; i++) {
        Vec3<double> leg_joint_state;
        Vec3<double> foot_pos_world = foot_positions.segment<3>(3 * i);

        // Perform inverse kinematics for each foot
        is_exact = is_exact && worldToFootIK_WorldFrame(i, body_pos, body_rpy, foot_pos_world, leg_joint_state);

        // Store the joint positions
        joint_positions.segment<3>(3 * i) = leg_joint_state;

    }

    auto t_ik = std::chrono::steady_clock::now();

    // Compute joint velocities using Jacobian
    DMat<double> jacobian(nu, nv); // nu = 12 rows for 4 feet, nq = 19 columns for full state
    get_footJacobiansBodyAngVel(jacobian, q_temp);
    
    auto t_jacob = std::chrono::steady_clock::now();

    joint_velocities = jacobian.rightCols(nu).colPivHouseholderQr().solve(
            foot_velocities - jacobian.leftCols(np) * v_temp.head(np));
    
    auto t_ik_vel = std::chrono::steady_clock::now();

    torques = -jacobian.rightCols(nu).transpose() * grfs;

    auto t_id = std::chrono::steady_clock::now();

    std::chrono::duration<double> t_diff_ik =
        std::chrono::duration_cast<std::chrono::duration<double>>(t_ik -
                                                                  t_start);
    std::chrono::duration<double> t_diff_jacob =
        std::chrono::duration_cast<std::chrono::duration<double>>(t_jacob -
                                                                  t_ik);
    std::chrono::duration<double> t_diff_ik_vel =
        std::chrono::duration_cast<std::chrono::duration<double>>(t_ik_vel -
                                                                  t_jacob);
    std::chrono::duration<double> t_diff_id =
        std::chrono::duration_cast<std::chrono::duration<double>>(t_id -
                                                                  t_ik_vel);

    return is_exact;
}


} // namespace quad_utils