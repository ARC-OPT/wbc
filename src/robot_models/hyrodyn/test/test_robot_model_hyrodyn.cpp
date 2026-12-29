#define BOOST_TEST_DYN_LINK
#define BOOST_TEST_MAIN
#include "../RobotModelHyrodyn.hpp"
#include "../../pinocchio/RobotModelPinocchio.hpp"
#include <boost/test/unit_test.hpp>
#include "../../test/test_robot_model.hpp"

using namespace std;
using namespace wbc;

BOOST_AUTO_TEST_CASE(configure_and_update){

    /**
     * Verify that the robot model fails to configure with invalid configurations
     */

    RobotModelConfig config;
    RobotModelPtr robot_model = std::make_shared<RobotModelHyrodyn>();

    vector<string> joint_names = {"kuka_lbr_l_joint_1",
                                  "kuka_lbr_l_joint_2",
                                  "kuka_lbr_l_joint_3",
                                  "kuka_lbr_l_joint_4",
                                  "kuka_lbr_l_joint_5",
                                  "kuka_lbr_l_joint_6",
                                  "kuka_lbr_l_joint_7"};
    std::vector<std::string> floating_base_names = {"floating_base_trans_x", "floating_base_trans_y", "floating_base_trans_z",
                                                    "floating_base_rot_x", "floating_base_rot_y", "floating_base_rot_z"};
    // Valid config
    config = RobotModelConfig("../../../../../models/kuka/urdf/kuka_iiwa.urdf");
    config.submechanism_file = "../../../../../models/kuka/hyrodyn/kuka_iiwa.yml";
    BOOST_CHECK(robot_model->configure(config) == true);

    for(size_t i = 0; i < robot_model->na(); i++){
        BOOST_CHECK(joint_names[i] == robot_model->jointNames()[i]);
        BOOST_CHECK(joint_names[i] == robot_model->actuatedJointNames()[i]);
        BOOST_CHECK(joint_names[i] == robot_model->independentJointNames()[i]);
        BOOST_CHECK(i == robot_model->jointIndex(joint_names[i]));
    }

    types::JointState joint_state = makeRandomJointState(joint_names.size());
    BOOST_CHECK_NO_THROW(robot_model->update(joint_state.position,
                                             joint_state.velocity,
                                             joint_state.acceleration));
    types::JointState joint_state_out = robot_model->jointState();
    for(size_t n = 0; n < robot_model->na(); n++){
        BOOST_CHECK(joint_state_out.position[n] == joint_state.position[n]);
        BOOST_CHECK(joint_state_out.velocity[n] == joint_state.velocity[n]);
        BOOST_CHECK(joint_state_out.acceleration[n] == joint_state.acceleration[n]);
    }

    // Valid config with floating base
    config = RobotModelConfig("../../../../../models/kuka/urdf/kuka_iiwa.urdf");
    config.submechanism_file = "../../../../../models/kuka/hyrodyn/kuka_iiwa_floating_base.yml";
    config.floating_base = true;
    BOOST_CHECK(robot_model->configure(config) == true);

    types::RigidBodyState floating_base_state = makeRandomFloatingBaseState();
    BOOST_CHECK_NO_THROW(robot_model->update(joint_state.position,
                                             joint_state.velocity,
                                             joint_state.acceleration,
                                             floating_base_state.pose,
                                             floating_base_state.twist,
                                             floating_base_state.acceleration));

    types::RigidBodyState floating_base_state_out = robot_model->floatingBaseState();
    joint_state_out = robot_model->jointState();
    for(size_t n = 0; n < robot_model->na(); n++){
        BOOST_CHECK(joint_state_out.position[n] == joint_state.position[n]);
        BOOST_CHECK(joint_state_out.velocity[n] == joint_state.velocity[n]);
        BOOST_CHECK(joint_state_out.acceleration[n] == joint_state.acceleration[n]);
    }
    for(int i = 0; i < 3; i++){
        BOOST_CHECK(floating_base_state.pose.position[i] == floating_base_state_out.pose.position[i]);
        BOOST_CHECK(floating_base_state.pose.orientation.coeffs()[i] == floating_base_state_out.pose.orientation.coeffs()[i]);
        BOOST_CHECK(floating_base_state.twist.linear[i] == floating_base_state_out.twist.linear[i]);
        BOOST_CHECK(floating_base_state.twist.angular[i] == floating_base_state_out.twist.angular[i]);
        BOOST_CHECK(floating_base_state.acceleration.linear[i] == floating_base_state_out.acceleration.linear[i]);
        BOOST_CHECK(floating_base_state.acceleration.angular[i] == floating_base_state_out.acceleration.angular[i]);
    }
}


BOOST_AUTO_TEST_CASE(fk){
    string urdf_file = "../../../../../models/kuka/urdf/kuka_iiwa.urdf";
    string tip_frame = "kuka_lbr_l_tcp";

    RobotModelPtr robot_model = make_shared<RobotModelHyrodyn>();
    RobotModelConfig cfg(urdf_file);
    cfg.floating_base = false;
    cfg.submechanism_file = "../../../../../models/kuka/hyrodyn/kuka_iiwa.yml";
    BOOST_CHECK(robot_model->configure(cfg));

    testFK(robot_model, tip_frame, false);
}


BOOST_AUTO_TEST_CASE(space_jacobian){
    string urdf_file = "../../../../../models/kuka/urdf/kuka_iiwa.urdf";
    string tip_frame = "kuka_lbr_l_tcp";

    RobotModelPtr robot_model = make_shared<RobotModelHyrodyn>();
    RobotModelConfig cfg(urdf_file);
    cfg.floating_base = true;
    cfg.submechanism_file = "../../../../../models/kuka/hyrodyn/kuka_iiwa_floating_base.yml";
    BOOST_CHECK(robot_model->configure(cfg));

    testSpaceJacobian(robot_model, tip_frame, false);
}

BOOST_AUTO_TEST_CASE(body_jacobian){
    string urdf_file = "../../../../../models/kuka/urdf/kuka_iiwa.urdf";
    string tip_frame = "kuka_lbr_l_tcp";

    RobotModelPtr robot_model = make_shared<RobotModelHyrodyn>();
    RobotModelConfig cfg(urdf_file);
    cfg.floating_base = true;
    cfg.submechanism_file = "../../../../../models/kuka/hyrodyn/kuka_iiwa_floating_base.yml";
    BOOST_CHECK(robot_model->configure(cfg));

    testBodyJacobian(robot_model, tip_frame, false);
}

BOOST_AUTO_TEST_CASE(com_jacobian){
    string urdf_file = "../../../../../models/kuka/urdf/kuka_iiwa.urdf";
    string tip_frame = "kuka_lbr_l_tcp";

    RobotModelPtr robot_model = make_shared<RobotModelHyrodyn>();
    RobotModelConfig cfg(urdf_file);
    cfg.floating_base = false;
    cfg.submechanism_file = "../../../../../models/kuka/hyrodyn/kuka_iiwa.yml";
    BOOST_CHECK(robot_model->configure(cfg));

    testCoMJacobian(robot_model, false);
}

BOOST_AUTO_TEST_CASE(inverse_dynamics){
    string urdf_file = "../../../../../models/kuka/urdf/kuka_iiwa.urdf";
    string tip_frame = "kuka_lbr_l_tcp";

    RobotModelPtr robot_model = make_shared<RobotModelHyrodyn>();
    RobotModelConfig cfg(urdf_file);
    cfg.floating_base = false;
    cfg.submechanism_file = "../../../../../models/kuka/hyrodyn/kuka_iiwa.yml";
    BOOST_CHECK(robot_model->configure(cfg));

    testInverseDynamics(robot_model, false);

}


BOOST_AUTO_TEST_CASE(compare_serial_vs_hybrid_model){

    /**
     * Check if the differential inverse kinematics solution of a serial robot and the equivalent a series-parallel hybrid robot model (fixed base) match
     * Use Pinocchio for the serial model.
     */

    string tip  = "LLAnklePitch_Link";

    srand(0);

    RobotModelPtr robot_model_hybrid = std::make_shared<RobotModelHyrodyn>();
    RobotModelConfig config_hybrid("../../../../../models/rh5/urdf/rh5_single_leg_hybrid.urdf");
    config_hybrid.submechanism_file = "../../../../../models/rh5/hyrodyn/rh5_single_leg_hybrid.yml";
    BOOST_CHECK(robot_model_hybrid->configure(config_hybrid) == true);


    RobotModelPtr robot_model_serial = std::make_shared<RobotModelPinocchio>();
    RobotModelConfig config_serial("../../../../../models/rh5/urdf/rh5_single_leg_hybrid.urdf");
    BOOST_CHECK(robot_model_serial->configure(config_serial) == true);

    // Generate random joint position, velocity and acceleration in actuation space and update the hybrid model with it
    types::JointState joint_state;
    joint_state.resize(robot_model_hybrid->na());
    types::JointLimits limits = robot_model_hybrid->jointLimits();
    for(uint i = 0; i < robot_model_hybrid->na(); i++){
        double lower = limits.min.position[i];
        double upper = limits.max.position[i];
        joint_state.position[i] = lower + (upper - lower)* rand()/RAND_MAX;
        joint_state.velocity[i] = (double)rand()/RAND_MAX;
        joint_state.acceleration[i] = (double)rand()/RAND_MAX;
    }
    robot_model_hybrid->update(joint_state.position,
                               joint_state.velocity,
                               joint_state.acceleration);

    // Update the serial model with the full state. Reorder the spanning tree state from HyRoDyn's joint order to the joint order of the serial model
    hyrodyn::RobotModel_HyRoDyn* hybrid_handle = std::dynamic_pointer_cast<RobotModelHyrodyn>(robot_model_hybrid)->hyrodynHandle();   
    const vector<string>& st_names = hybrid_handle->jointnames_spanningtree;
    const vector<string> serial_names = robot_model_serial->jointNames();
    Eigen::VectorXd Q(serial_names.size()), QDot(serial_names.size()), QDDot(serial_names.size());
    for(uint i = 0; i < serial_names.size(); i++){
        uint idx = std::find(st_names.begin(), st_names.end(), serial_names[i]) - st_names.begin();
        BOOST_REQUIRE_MESSAGE(idx < st_names.size(), "Joint " + serial_names[i] + " not found in spanning tree");
        Q[i] = hybrid_handle->Q[idx]; QDot[i] = hybrid_handle->QDot[idx]; QDDot[i] = hybrid_handle->QDDot[idx];
    }
    robot_model_serial->update(Q, QDot, QDDot);

    // FK solutions
    
    types::Pose pose_hybrid = robot_model_hybrid->pose(tip);
    types::Twist twist_hybrid = robot_model_hybrid->twist(tip);
    types::SpatialAcceleration acc_hybrid = robot_model_hybrid->acceleration(tip);

    types::Pose pose_serial = robot_model_serial->pose(tip);
    types::Twist twist_serial = robot_model_serial->twist(tip);
    types::SpatialAcceleration acc_serial = robot_model_serial->acceleration(tip);

    for(uint i = 0; i < 3; i++){
        BOOST_CHECK(fabs(pose_hybrid.position[i] - pose_serial.position[i]) < 1e-3);
        BOOST_CHECK(fabs(pose_hybrid.orientation.coeffs()[i] - pose_serial.orientation.coeffs()[i]) < 1e-3);
        BOOST_CHECK(fabs(twist_hybrid.linear[i] - twist_serial.linear[i]) < 1e-3);
        BOOST_CHECK(fabs(twist_hybrid.angular[i] - twist_serial.angular[i]) < 1e-3);
        BOOST_CHECK(fabs(acc_hybrid.linear[i] - acc_serial.linear[i]) < 1e-3);
        BOOST_CHECK(fabs(acc_hybrid.angular[i] - acc_serial.angular[i]) < 1e-3);
    }

    // Jacobian

    Eigen::VectorXd v_hybrid = robot_model_hybrid->spaceJacobian(tip) * robot_model_hybrid->getQd();
    Eigen::VectorXd v_serial = robot_model_serial->spaceJacobian(tip) * robot_model_serial->getQd();

    for(int i = 0; i < 6; i++)
        BOOST_CHECK(fabs(v_hybrid[i] - v_serial[i]) < 1e-3);

    // Acceleration bias

    Eigen::VectorXd a_hybrid = robot_model_hybrid->spatialAccelerationBias(tip).vector6d() + robot_model_hybrid->spaceJacobian(tip) *  robot_model_hybrid->getQdd();
    Eigen::VectorXd a_serial = robot_model_serial->spatialAccelerationBias(tip).vector6d() + robot_model_serial->spaceJacobian(tip) *  robot_model_serial->getQdd();    
    for(int i = 0; i < 6; i++)
        BOOST_CHECK(fabs(a_hybrid[i] - a_serial[i]) < 1e-3);

    // Inverse dynamics
    Eigen::VectorXd tau_act = robot_model_hybrid->jointSpaceInertiaMatrix() * robot_model_hybrid->getQdd() + robot_model_hybrid->biasForces();
    Eigen::VectorXd tau = robot_model_serial->jointSpaceInertiaMatrix() * robot_model_serial->getQdd() + robot_model_serial->biasForces();

    // Check power
    BOOST_CHECK(fabs(tau.dot(robot_model_serial->getQd()) - tau_act.dot(robot_model_hybrid->getQd())) < 1e-3);

    // Joint torques: Map the spanning tree torques of the serial model to actuation space, tau_u = Gu^-T * P2 * G^T * tau_Q,
    // where G is the loop closure Jacobian
    Eigen::VectorXd tau_st(st_names.size());
    for(uint i = 0; i < serial_names.size(); i++)
        tau_st[std::find(st_names.begin(), st_names.end(), serial_names[i]) - st_names.begin()] = tau[i];
    // Compute G column-wise from QDot = G*yd, since HyRoDyn does not expose it
    Eigen::VectorXd yd_tmp = hybrid_handle->yd;
    Eigen::MatrixXd G(st_names.size(), yd_tmp.size());
    for(uint i = 0; i < yd_tmp.size(); i++){
        hybrid_handle->yd.setZero();
        hybrid_handle->yd[i] = 1;
        hybrid_handle->calculate_system_state();
        G.col(i) = hybrid_handle->QDot;
    }
    hybrid_handle->yd = yd_tmp;
    hybrid_handle->calculate_system_state();
    hybrid_handle->Tau_independentjointspace_input = G.transpose() * tau_st;
    hybrid_handle->calculate_simplified_inverse_dynamics();
    
    for(uint i = 0; i < robot_model_hybrid->na(); i++)
        BOOST_CHECK(fabs(tau_act[i] - hybrid_handle->Tau_actuated[i]) < 1e-3 * std::max(1.0, fabs(tau_act[i])));

    // COM
    types::RigidBodyState com_hybrid = robot_model_hybrid->centerOfMass();
    types::RigidBodyState com_serial = robot_model_serial->centerOfMass();

    for(uint i = 0; i < 3; i++){
        BOOST_CHECK(fabs(com_hybrid.pose.position[i] - com_serial.pose.position[i]) < 1e-3);
        BOOST_CHECK(fabs(com_hybrid.pose.orientation.coeffs()[i] - com_serial.pose.orientation.coeffs()[i]) < 1e-3);
        BOOST_CHECK(fabs(com_hybrid.twist.linear[i] - com_serial.twist.linear[i]) < 1e-3);
        BOOST_CHECK(fabs(com_hybrid.twist.angular[i] - com_serial.twist.angular[i]) < 1e-3);
        BOOST_CHECK(fabs(com_hybrid.acceleration.linear[i] - com_serial.acceleration.linear[i]) < 1e-3);
        BOOST_CHECK(fabs(com_hybrid.acceleration.angular[i] - com_serial.acceleration.angular[i]) < 1e-3);
    }
}



BOOST_AUTO_TEST_CASE(compare_serial_vs_hybrid_model_floating_base){

    /**
     * Check if the differential inverse kinematics solution of a serial robot and the equivalent a series-parallel hybrid robot model (fixed base) match
     * Use Pinocchio for the serial model.
     */

    string tip  = "LLAnklePitch_Link";

    srand(0);

    RobotModelPtr robot_model_hybrid = std::make_shared<RobotModelHyrodyn>();
    RobotModelConfig config_hybrid("../../../../../models/rh5/urdf/rh5_hybrid.urdf");
    config_hybrid.submechanism_file = "../../../../../models/rh5/hyrodyn/rh5_hybrid_floating_base.yml";
    config_hybrid.floating_base = true;
    BOOST_CHECK(robot_model_hybrid->configure(config_hybrid) == true);

    RobotModelPtr robot_model_serial = std::make_shared<RobotModelPinocchio>();
    RobotModelConfig config_serial("../../../../../models/rh5/urdf/rh5_hybrid.urdf");
    config_serial.floating_base = true;
    BOOST_CHECK(robot_model_serial->configure(config_serial) == true);

    // Generate random floating base state, joint position, velocity and acceleration in actuation space and update the hybrid model with it
    types::RigidBodyState floating_base_state;
    floating_base_state.pose.position = Eigen::Vector3d((double)rand()/RAND_MAX, (double)rand()/RAND_MAX, (double)rand()/RAND_MAX);
    floating_base_state.pose.orientation = Eigen::AngleAxisd((double)rand()/RAND_MAX, Eigen::Vector3d::UnitX())
                                         * Eigen::AngleAxisd((double)rand()/RAND_MAX, Eigen::Vector3d::UnitY())
                                         * Eigen::AngleAxisd((double)rand()/RAND_MAX, Eigen::Vector3d::UnitZ());
    floating_base_state.twist.linear  = Eigen::Vector3d((double)rand()/RAND_MAX, (double)rand()/RAND_MAX, (double)rand()/RAND_MAX);
    floating_base_state.acceleration.linear  = Eigen::Vector3d((double)rand()/RAND_MAX, (double)rand()/RAND_MAX, (double)rand()/RAND_MAX);
    floating_base_state.twist.angular = Eigen::Vector3d((double)rand()/RAND_MAX, (double)rand()/RAND_MAX, (double)rand()/RAND_MAX);
    floating_base_state.acceleration.angular = Eigen::Vector3d((double)rand()/RAND_MAX, (double)rand()/RAND_MAX, (double)rand()/RAND_MAX);

    types::JointState joint_state;
    joint_state.resize(robot_model_hybrid->na());
    types::JointLimits limits = robot_model_hybrid->jointLimits();
    for(uint i = 0; i < robot_model_hybrid->na(); i++){
        double lower = limits.min.position[i];
        double upper = limits.max.position[i];
        joint_state.position[i] = lower + (upper - lower)* rand()/RAND_MAX;
        joint_state.velocity[i] = (double)rand()/RAND_MAX;
        joint_state.acceleration[i] = (double)rand()/RAND_MAX;
    }
    
    robot_model_hybrid->update(joint_state.position,
                               joint_state.velocity,
                               joint_state.acceleration,
                               floating_base_state.pose,
                               floating_base_state.twist,
                               floating_base_state.acceleration);

    // Update the serial model with the full state. Reorder the spanning tree state from HyRoDyn's joint order to the joint order of the serial model
    hyrodyn::RobotModel_HyRoDyn* hybrid_handle = std::dynamic_pointer_cast<RobotModelHyrodyn>(robot_model_hybrid)->hyrodynHandle();   
    const vector<string>& st_names = hybrid_handle->jointnames_spanningtree;
    const vector<string> serial_names = robot_model_serial->jointNames();
    Eigen::VectorXd Q(serial_names.size()), QDot(serial_names.size()), QDDot(serial_names.size());
    for(uint i = 0; i < serial_names.size(); i++){
        uint idx = std::find(st_names.begin(), st_names.end(), serial_names[i]) - st_names.begin();
        BOOST_REQUIRE_MESSAGE(idx < st_names.size(), "Joint " + serial_names[i] + " not found in spanning tree");
        Q[i] = hybrid_handle->Q[idx]; QDot[i] = hybrid_handle->QDot[idx]; QDDot[i] = hybrid_handle->QDDot[idx];
    }
    robot_model_serial->update(Q, QDot, QDDot, 
                               floating_base_state.pose,
                               floating_base_state.twist,
                               floating_base_state.acceleration);

    // FK solutions
    
    types::Pose pose_hybrid = robot_model_hybrid->pose(tip);
    types::Twist twist_hybrid = robot_model_hybrid->twist(tip);
    types::SpatialAcceleration acc_hybrid = robot_model_hybrid->acceleration(tip);

    types::Pose pose_serial = robot_model_serial->pose(tip);
    types::Twist twist_serial = robot_model_serial->twist(tip);
    types::SpatialAcceleration acc_serial = robot_model_serial->acceleration(tip);

    for(uint i = 0; i < 3; i++){
        BOOST_CHECK(fabs(pose_hybrid.position[i] - pose_serial.position[i]) < 1e-3);
        BOOST_CHECK(fabs(pose_hybrid.orientation.coeffs()[i] - pose_serial.orientation.coeffs()[i]) < 1e-3);
        BOOST_CHECK(fabs(twist_hybrid.linear[i] - twist_serial.linear[i]) < 1e-3);
        BOOST_CHECK(fabs(twist_hybrid.angular[i] - twist_serial.angular[i]) < 1e-3);
        BOOST_CHECK(fabs(acc_hybrid.linear[i] - acc_serial.linear[i]) < 1e-3);
        BOOST_CHECK(fabs(acc_hybrid.angular[i] - acc_serial.angular[i]) < 1e-3);
    }

    // Jacobian

    Eigen::VectorXd v_hybrid = robot_model_hybrid->spaceJacobian(tip) * robot_model_hybrid->getQd();
    Eigen::VectorXd v_serial = robot_model_serial->spaceJacobian(tip) * robot_model_serial->getQd();

    for(int i = 0; i < 6; i++)
        BOOST_CHECK(fabs(v_hybrid[i] - v_serial[i]) < 1e-3);

    // Acceleration bias

    Eigen::VectorXd a_hybrid = robot_model_hybrid->spatialAccelerationBias(tip).vector6d() + robot_model_hybrid->spaceJacobian(tip) *  robot_model_hybrid->getQdd();
    Eigen::VectorXd a_serial = robot_model_serial->spatialAccelerationBias(tip).vector6d() + robot_model_serial->spaceJacobian(tip) *  robot_model_serial->getQdd();    
    for(int i = 0; i < 6; i++)
        BOOST_CHECK(fabs(a_hybrid[i] - a_serial[i]) < 1e-3);

    // Inverse dynamics
    Eigen::VectorXd tau_act = robot_model_hybrid->jointSpaceInertiaMatrix() * robot_model_hybrid->getQdd() + robot_model_hybrid->biasForces();
    Eigen::VectorXd tau = robot_model_serial->jointSpaceInertiaMatrix() * robot_model_serial->getQdd() + robot_model_serial->biasForces();

    // Check power. The floating base coordinates differ between the models, but the power tau*qd is invariant
    double power_serial = tau.dot(robot_model_serial->getQd());
    double power_hybrid = tau_act.dot(robot_model_hybrid->getQd());
    BOOST_CHECK(fabs(power_serial - power_hybrid) < 1e-4 * std::max(1.0, fabs(power_serial)));

    // Joint torques: Map the spanning tree torques of the serial model to actuation space, tau_u = Gu^-T * P2 * G^T * tau_Q,
    // where G is the loop closure Jacobian. Both tau and tau_act contain the 6 floating base entries first. The floating base
    // rows of the spanning tree torques are left zero: they only affect the floating base rows of G^T * tau_Q, which are not
    // mapped to the actuators
    const uint nfb = 6;
    Eigen::VectorXd tau_st = Eigen::VectorXd::Zero(st_names.size());
    for(uint i = 0; i < serial_names.size(); i++)
        tau_st[std::find(st_names.begin(), st_names.end(), serial_names[i]) - st_names.begin()] = tau[nfb + i];
    // Compute G column-wise from QDot = G*yd, since HyRoDyn does not expose it
    Eigen::VectorXd yd_tmp = hybrid_handle->yd;
    Eigen::MatrixXd G(st_names.size(), yd_tmp.size());
    for(uint i = 0; i < yd_tmp.size(); i++){
        hybrid_handle->yd.setZero();
        hybrid_handle->yd[i] = 1;
        hybrid_handle->calculate_system_state();
        G.col(i) = hybrid_handle->QDot;
    }
    hybrid_handle->yd = yd_tmp;
    hybrid_handle->calculate_system_state();
    hybrid_handle->Tau_independentjointspace_input = G.transpose() * tau_st;
    hybrid_handle->calculate_simplified_inverse_dynamics();

    for(uint i = 0; i < robot_model_hybrid->na(); i++)
        BOOST_CHECK(fabs(tau_act[nfb + i] - hybrid_handle->Tau_actuated[i]) < 1e-3 * std::max(1.0, fabs(tau_act[nfb + i])));

    // COM
    types::RigidBodyState com_hybrid = robot_model_hybrid->centerOfMass();
    types::RigidBodyState com_serial = robot_model_serial->centerOfMass();

    for(uint i = 0; i < 3; i++){
        BOOST_CHECK(fabs(com_hybrid.pose.position[i] - com_serial.pose.position[i]) < 1e-3);
        BOOST_CHECK(fabs(com_hybrid.pose.orientation.coeffs()[i] - com_serial.pose.orientation.coeffs()[i]) < 1e-3);
        BOOST_CHECK(fabs(com_hybrid.twist.linear[i] - com_serial.twist.linear[i]) < 1e-3);
        BOOST_CHECK(fabs(com_hybrid.twist.angular[i] - com_serial.twist.angular[i]) < 1e-3);
        BOOST_CHECK(fabs(com_hybrid.acceleration.linear[i] - com_serial.acceleration.linear[i]) < 1e-3);
        BOOST_CHECK(fabs(com_hybrid.acceleration.angular[i] - com_serial.acceleration.angular[i]) < 1e-3);
    }

}
