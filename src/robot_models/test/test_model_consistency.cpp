#define BOOST_TEST_DYN_LINK
#define BOOST_TEST_MAIN
#include <boost/test/unit_test.hpp>
#include "robot_models/hyrodyn/RobotModelHyrodyn.hpp"
#include "robot_models/rbdl/RobotModelRBDL.hpp"
#include "robot_models/pinocchio/RobotModelPinocchio.hpp"
#include "test_robot_model.hpp"

using namespace wbc;
using namespace std;

void compareRbs(types::RigidBodyState rbs_a, types::RigidBodyState rbs_b, double default_accuracy = 1e-3){
    for(int i = 0; i < 3; i++) BOOST_CHECK(fabs(rbs_a.pose.position(i) - rbs_b.pose.position(i)) < default_accuracy);
        if((rbs_b.pose.orientation.w() < 0 && rbs_a.pose.orientation.w() > 0) ||
           (rbs_b.pose.orientation.w() > 0 && rbs_a.pose.orientation.w() < 0))
            rbs_a.pose.orientation = Eigen::Quaterniond(-rbs_a.pose.orientation.w(),-rbs_a.pose.orientation.x(),-rbs_a.pose.orientation.y(),-rbs_a.pose.orientation.z());
    for(int i = 0; i < 4; i++) BOOST_CHECK(fabs(rbs_a.pose.orientation.coeffs()(i) - rbs_b.pose.orientation.coeffs()(i)) < default_accuracy);
    
    for(int i = 0; i < 3; i++) BOOST_CHECK(fabs(rbs_a.twist.linear(i) - rbs_b.twist.linear(i)) < default_accuracy);
    for(int i = 0; i < 3; i++) BOOST_CHECK(fabs(rbs_a.twist.angular(i) - rbs_b.twist.angular(i)) < default_accuracy);
    
    for(int i = 0; i < 3; i++) BOOST_CHECK(fabs(rbs_a.acceleration.linear(i) - rbs_b.acceleration.linear(i)) < default_accuracy);
    for(int i = 0; i < 3; i++) BOOST_CHECK(fabs(rbs_a.acceleration.angular(i) - rbs_b.acceleration.angular(i)) < default_accuracy);
    
}

uint jointIdx(vector<string> joint_names, string joint_name){
    uint idx = std::find(joint_names.begin(), joint_names.end(), joint_name) - joint_names.begin();
    if(idx >= joint_names.size())
        throw std::invalid_argument("Invalid joint name");
    return idx;
}

void compareJacobian(Eigen::MatrixXd mat_a, Eigen::MatrixXd mat_b, vector<string> joint_names_a, vector<string> joint_names_b, bool floating_base, double default_accuracy = 1e-3){
    assert(mat_a.rows() == mat_b.rows());
    assert(mat_a.cols() == mat_b.cols());
    BOOST_REQUIRE(mat_a.rows() == mat_b.rows() && mat_a.cols() == mat_b.cols());
    // jointNames() does not contain the floating base joints. Floating base is modeled differently in each model. Thus, the first 6 columns of Jacobian never match
    uint nfb = mat_b.cols() - joint_names_b.size();
    BOOST_REQUIRE(nfb == (floating_base ? 6 : 0));
    for(int i = 0; i < mat_a.rows(); i++){
        for(int j = nfb; j < mat_a.cols(); j++){
            uint idx_col = nfb + jointIdx(joint_names_a, joint_names_b[j-nfb]);
            BOOST_CHECK(fabs(mat_a(i,idx_col) - mat_b(i,j)) < default_accuracy);
        }
    }
}

void compareMassInertiaMat(Eigen::MatrixXd mat_a, Eigen::MatrixXd mat_b, vector<string> joint_names_a, vector<string> joint_names_b, double default_accuracy = 1e-3){
    assert(mat_a.rows() == mat_b.rows());
    assert(mat_a.cols() == mat_b.cols());
    BOOST_REQUIRE(mat_a.rows() == mat_b.rows() && mat_a.cols() == mat_b.cols());
    // jointNames() does not contain the floating base joints. Since the floating base is modeled differently in each model,
    // only the joint part of the matrix is compared
    uint nfb = mat_b.cols() - joint_names_b.size();
    for(int i = nfb; i < mat_a.rows(); i++){
        uint idx_row = nfb + jointIdx(joint_names_a, joint_names_b[i-nfb]);
        for(int j = nfb; j < mat_a.cols(); j++){
            uint idx_col = nfb + jointIdx(joint_names_a, joint_names_b[j-nfb]);
            BOOST_CHECK(fabs(mat_a(idx_row,idx_col) - mat_b(i,j)) < default_accuracy);
        }
    }
}

void compareVect(Eigen::VectorXd vect_a, Eigen::VectorXd vect_b, vector<string> joint_names_a, vector<string> joint_names_b, double default_accuracy = 1e-3){
    assert(vect_a.size() == vect_b.size());
    BOOST_REQUIRE(vect_a.size() == vect_b.size());
    // jointNames() does not contain the floating base joints. Since the floating base is modeled differently in each model,
    // only the joint part of the vector is compared
    uint nfb = vect_b.size() - joint_names_b.size();
    for(int i = nfb; i < vect_a.size(); i++){
        uint idx = nfb + jointIdx(joint_names_a, joint_names_b[i-nfb]);
        BOOST_CHECK(fabs(vect_a(idx) - vect_b(i)) < default_accuracy);
    }
}

void compareRobotModels(RobotModelConfig cfg, string tip_frame, bool verbose = false){

    RobotModelPinocchio robot_model_pinocchio;
    BOOST_CHECK(robot_model_pinocchio.configure(cfg));

    RobotModelRBDL robot_model_rbdl;
    BOOST_CHECK(robot_model_rbdl.configure(cfg));

    RobotModelHyrodyn robot_model_hyrodyn;
    BOOST_CHECK(robot_model_hyrodyn.configure(cfg));

    if(verbose){
        cout << "---------------- Joint order ----------------" << endl;
        cout<< " .......... RobotModelPinocchio .........." << endl;
        for(auto n : robot_model_pinocchio.jointNames()) cout<<n<<" "; cout<<endl;
        cout<< " .......... RobotModelRBDL .........." << endl;
        for(auto n : robot_model_rbdl.jointNames()) cout<<n<<" "; cout<<endl;
        cout<< " .......... RobotModelHyrodyn .........." << endl;
        for(auto n : robot_model_hyrodyn.jointNames()) cout<<n<<" "; cout<<endl;
    }

    types::JointState joint_state = makeRandomJointState(robot_model_pinocchio.jointNames().size());
    types::RigidBodyState floating_base_state = makeRandomFloatingBaseState();

    BOOST_CHECK_NO_THROW(robot_model_pinocchio.update(joint_state.position,
                                                      joint_state.velocity,
                                                      joint_state.acceleration,
                                                      floating_base_state.pose,
                                                      floating_base_state.twist,
                                                      floating_base_state.acceleration));
    BOOST_CHECK_NO_THROW(robot_model_rbdl.update(joint_state.position,
                                                      joint_state.velocity,
                                                      joint_state.acceleration,
                                                      floating_base_state.pose,
                                                      floating_base_state.twist,
                                                      floating_base_state.acceleration));
    BOOST_CHECK_NO_THROW(robot_model_hyrodyn.update(joint_state.position,
                                                      joint_state.velocity,
                                                      joint_state.acceleration,
                                                      floating_base_state.pose,
                                                      floating_base_state.twist,
                                                      floating_base_state.acceleration));

    // FK

    types::RigidBodyState rbs_pinocchio, rbs_rbdl, rbs_hyrodyn;
    rbs_pinocchio.pose = robot_model_pinocchio.pose(tip_frame);
    rbs_pinocchio.twist = robot_model_pinocchio.twist(tip_frame);
    rbs_pinocchio.acceleration = robot_model_pinocchio.acceleration(tip_frame);
    rbs_rbdl.pose = robot_model_rbdl.pose(tip_frame);
    rbs_rbdl.twist = robot_model_rbdl.twist(tip_frame);
    rbs_rbdl.acceleration = robot_model_rbdl.acceleration(tip_frame);
    rbs_hyrodyn.pose = robot_model_hyrodyn.pose(tip_frame);
    rbs_hyrodyn.twist = robot_model_hyrodyn.twist(tip_frame);
    rbs_hyrodyn.acceleration = robot_model_hyrodyn.acceleration(tip_frame);

    // FK should be fully identical in all models
    compareRbs(rbs_pinocchio, rbs_rbdl);
    compareRbs(rbs_pinocchio, rbs_hyrodyn);

    if(verbose){
        cout << "---------------- Forward Kinematics ----------------" << endl << endl;
        cout<< " .......... RobotModelPinocchio .........." << endl;
        printRbs(rbs_pinocchio);
        cout<< " .......... RobotModelRBDL .........." << endl;
        printRbs(rbs_rbdl);
        cout<< " .......... RobotModelHyrodyn .........." << endl;
        printRbs(rbs_hyrodyn);
    }

    // Space Jacobian

    Eigen::MatrixXd Js_pinocchio = robot_model_pinocchio.spaceJacobian(tip_frame);
    Eigen::MatrixXd Js_rbdl = robot_model_rbdl.spaceJacobian(tip_frame);
    Eigen::MatrixXd Js_hyrodyn = robot_model_hyrodyn.spaceJacobian(tip_frame);

    // The Jacobians are only identical for fixed base robots; for floating base, the first 6 columns will differ
    compareJacobian(Js_pinocchio,Js_rbdl,robot_model_pinocchio.jointNames(), robot_model_rbdl.jointNames(), cfg.floating_base);
    compareJacobian(Js_pinocchio,Js_hyrodyn,robot_model_pinocchio.jointNames(), robot_model_hyrodyn.jointNames(), cfg.floating_base);

    if(verbose){
        cout << "---------------- Space Jacobian ----------------" << endl << endl;
        cout<< " .......... RobotModelPinocchio .........." << endl;
        cout << Js_pinocchio << endl << endl;
        cout<< " .......... RobotModelRBDL .........." << endl;
        cout << Js_rbdl << endl << endl;
        cout<< " .......... RobotModelHyrodyn .........." << endl;
        cout << Js_hyrodyn << endl << endl;
    }

    // Body Jacobian

    Eigen::MatrixXd Jb_pinocchio = robot_model_pinocchio.bodyJacobian(tip_frame);
    Eigen::MatrixXd Jb_rbdl = robot_model_rbdl.bodyJacobian(tip_frame);
    Eigen::MatrixXd Jb_hyrodyn = robot_model_hyrodyn.bodyJacobian(tip_frame);

    // The Jacobians are only identical for fixed base robots; for floating base, the first 6 columns will differ
    compareJacobian(Jb_pinocchio,Jb_rbdl,robot_model_pinocchio.jointNames(), robot_model_rbdl.jointNames(), cfg.floating_base);
    compareJacobian(Jb_pinocchio,Jb_hyrodyn,robot_model_pinocchio.jointNames(), robot_model_hyrodyn.jointNames(), cfg.floating_base);

    if(verbose){
        cout << "---------------- Body Jacobian ----------------" << endl << endl;
        cout<< " .......... RobotModelPinocchio .........." << endl;
        cout << Jb_pinocchio << endl << endl;
        cout<< " .......... RobotModelRBDL .........." << endl;
        cout << Jb_rbdl << endl << endl;
        cout<< " .......... RobotModelHyrodyn .........." << endl;
        cout << Jb_hyrodyn << endl << endl;
    }

    // CoM Jacobian

    Eigen::MatrixXd Jcom_pinocchio = robot_model_pinocchio.comJacobian();
    Eigen::MatrixXd Jcom_rbdl = robot_model_rbdl.comJacobian();
    Eigen::MatrixXd Jcom_hyrodyn = robot_model_hyrodyn.comJacobian();

    // The Jacobians are only identical for fixed base robots; for floating base, the first 6 columns will differ
    compareJacobian(Jcom_pinocchio,Jcom_rbdl,robot_model_pinocchio.jointNames(), robot_model_rbdl.jointNames(), cfg.floating_base);
    compareJacobian(Jcom_pinocchio,Jcom_hyrodyn,robot_model_pinocchio.jointNames(), robot_model_hyrodyn.jointNames(), cfg.floating_base);

    if(verbose){
        cout << "---------------- CoM Jacobian ----------------" << endl << endl;
        cout<< " .......... RobotModelPinocchio .........." << endl;
        cout << Jcom_pinocchio << endl << endl;
        cout<< " .......... RobotModelRBDL .........." << endl;
        cout << Jcom_rbdl << endl << endl;
        cout<< " .......... RobotModelHyrodyn .........." << endl;
        cout << Jcom_hyrodyn << endl << endl;
    }

    // Center of Mass

    types::RigidBodyState com_pinocchio = robot_model_pinocchio.centerOfMass();
    types::RigidBodyState com_rbdl = robot_model_rbdl.centerOfMass();
    types::RigidBodyState com_hyrodyn = robot_model_hyrodyn.centerOfMass();

    // The COM should be identical in all models
    compareRbs(com_pinocchio,com_rbdl);
    compareRbs(com_pinocchio,com_hyrodyn);

    if(verbose){
        cout << "---------------- CoM ----------------" << endl << endl;
        cout<< " .......... RobotModelPinocchio .........." << endl;
        printRbs(com_pinocchio);
        cout<< " .......... RobotModelRBDL .........." << endl;
        printRbs(com_rbdl);
        cout<< " .......... RobotModelHyrodyn .........." << endl;
        printRbs(com_hyrodyn);
    }

    // Spatial acceleration bias

    types::SpatialAcceleration acc_bias_pinocchio = robot_model_pinocchio.spatialAccelerationBias(tip_frame);
    types::SpatialAcceleration acc_bias_rbdl = robot_model_rbdl.spatialAccelerationBias(tip_frame);
    types::SpatialAcceleration acc_bias_hyrodyn = robot_model_hyrodyn.spatialAccelerationBias(tip_frame);

    // The spatial acceleration bias is not identical for floating base robots, thus if floating == true, we
    // use the full acceleration to check
    if(cfg.floating_base){
        Eigen::VectorXd acc_pinocchio = Js_pinocchio*robot_model_pinocchio.getQdd() + acc_bias_pinocchio.vector6d();
        Eigen::VectorXd acc_rbdl = Js_rbdl*robot_model_rbdl.getQdd() + acc_bias_rbdl.vector6d();
        Eigen::VectorXd acc_hyrodyn = Js_hyrodyn*robot_model_hyrodyn.getQdd() + acc_bias_hyrodyn.vector6d();

        for(int i = 0; i < 6; i++){
            BOOST_CHECK(fabs(acc_pinocchio[i] - acc_rbdl[i]) < 1e-3);
            BOOST_CHECK(fabs(acc_pinocchio[i] - acc_hyrodyn[i]) < 1e-3);
        }
    }
    else{
        for(int i = 0; i < 3; i++){
            BOOST_CHECK(fabs(acc_bias_pinocchio.linear[i] - acc_bias_rbdl.linear[i]) < 1e-3);
            BOOST_CHECK(fabs(acc_bias_pinocchio.linear[i] - acc_bias_hyrodyn.linear[i]) < 1e-3);
            BOOST_CHECK(fabs(acc_bias_pinocchio.angular[i] - acc_bias_rbdl.angular[i]) < 1e-3);
            BOOST_CHECK(fabs(acc_bias_pinocchio.angular[i] - acc_bias_hyrodyn.angular[i]) < 1e-3);
        }
    }

    if(verbose){
        cout << "---------------- Spatial Acceleration Bias ----------------" << endl << endl;
        cout<< " .......... RobotModelPinocchio .........." << endl;
        cout<< acc_bias_pinocchio.linear.transpose() << " " << acc_bias_pinocchio.angular.transpose() << endl << endl;
        cout<< " .......... RobotModelRBDL .........." << endl;
        cout<< acc_bias_rbdl.linear.transpose() << " " << acc_bias_rbdl.angular.transpose() << endl << endl;
        cout<< " .......... RobotModelHyrodyn .........." << endl;
        cout<< acc_bias_hyrodyn.linear.transpose() << " " << acc_bias_hyrodyn.angular.transpose() << endl << endl;
    }

    // Bias Forces

    Eigen::VectorXd C_pinocchio = robot_model_pinocchio.biasForces();
    Eigen::VectorXd C_rbdl = robot_model_rbdl.biasForces();
    Eigen::VectorXd C_hyrodyn = robot_model_hyrodyn.biasForces();

    // Bias forces are generalized forces, so they depend on the floating-base coordinates 
    // Check this only for fixed base robots. 
    if(!cfg.floating_base){
        compareVect(C_pinocchio,C_rbdl,robot_model_pinocchio.jointNames(), robot_model_rbdl.jointNames());
        compareVect(C_pinocchio,C_hyrodyn,robot_model_pinocchio.jointNames(), robot_model_hyrodyn.jointNames());
    }

    if(verbose){
        cout << "---------------- Bias Forces ----------------" << endl << endl;
        cout<< " .......... RobotModelPinocchio .........." << endl;
        cout<< C_pinocchio.transpose() << endl << endl;
        cout<< " .......... RobotModelRBDL .........." << endl;
        cout<< C_rbdl.transpose() << endl << endl;
        cout<< " .......... RobotModelHyrodyn .........." << endl;
        cout<< C_hyrodyn.transpose() << endl << endl;
    }

    // Mass-inertia matrix

    Eigen::MatrixXd Hq_pinocchio = robot_model_pinocchio.jointSpaceInertiaMatrix();
    Eigen::MatrixXd Hq_rbdl = robot_model_rbdl.jointSpaceInertiaMatrix();
    Eigen::MatrixXd Hq_hyrodyn = robot_model_hyrodyn.jointSpaceInertiaMatrix();

    // The mass-inertia matrices are only identical for fixed base robots; for floating base, the first 6 rows and columns will differ
    compareMassInertiaMat(Hq_pinocchio,Hq_rbdl,robot_model_pinocchio.jointNames(), robot_model_rbdl.jointNames());
    compareMassInertiaMat(Hq_pinocchio,Hq_hyrodyn,robot_model_pinocchio.jointNames(), robot_model_hyrodyn.jointNames());

    if(verbose){
        cout << "---------------- Mass-Inertia Matrix ----------------" << endl << endl;
        cout<< " .......... RobotModelPinocchio .........." << endl;
        cout<< Hq_pinocchio << endl << endl;
        cout<< " .......... RobotModelRBDL .........." << endl;
        cout<< Hq_rbdl << endl << endl;
        cout<< " .......... RobotModelHyrodyn .........." << endl;
        cout<< Hq_hyrodyn << endl << endl;
    }

    // Full EoM
    Eigen::VectorXd tau_pinocchio = Hq_pinocchio*robot_model_pinocchio.getQdd() + C_pinocchio;
    Eigen::VectorXd tau_rbdl = Hq_rbdl*robot_model_rbdl.getQdd() + C_rbdl;
    Eigen::VectorXd tau_hyrodyn = Hq_hyrodyn*robot_model_hyrodyn.getQdd() + C_hyrodyn;

    uint nfb = (cfg.floating_base ? 6 : 0);
    for(uint i = nfb; i < tau_pinocchio.size(); i++){
        BOOST_CHECK(fabs(tau_pinocchio[i] - tau_rbdl[i]) < 1e-3);
        BOOST_CHECK(fabs(tau_pinocchio[i] - tau_hyrodyn[i]) < 1e-3);
    }
    
    if(verbose){
        cout << "---------------- Joint Torques ----------------" << endl << endl;
        cout<< " .......... RobotModelPinocchio .........." << endl;
        cout<< tau_pinocchio.transpose() << endl << endl;
        cout<< " .......... RobotModelRBDL .........." << endl;
        cout<< tau_rbdl.transpose() << endl << endl;
        cout<< " .......... RobotModelHyrodyn .........." << endl;
        cout<< tau_hyrodyn.transpose() << endl << endl;
    }

}

BOOST_AUTO_TEST_CASE(fixed_base){

    vector<string> urdf_files = {"../../../../models/rh5/urdf/rh5_single_leg.urdf",
                                 "../../../../models/kuka/urdf/kuka_iiwa.urdf",
                                 "../../../../models/rh5v2/urdf/rh5v2.urdf"};
    vector<string> sub_mec_files = {"../../../../models/rh5/hyrodyn/rh5_single_leg.yml",
                                   "../../../../models/kuka/hyrodyn/kuka_iiwa.yml",
                                   "../../../../models/rh5v2/hyrodyn/rh5v2.yml"};
    vector<string> tip_frames = {"LLAnkle_FT", "kuka_lbr_l_tcp", "ALWristFT_Link"};
    bool verbose = false;

    for(uint i = 0; i < urdf_files.size(); i++){

        if(verbose){
            cout<<"------------------- Robot Model --------------------"<<endl;
            cout<<urdf_files[i]<<endl<<endl;
        }

        RobotModelConfig cfg(urdf_files[i]);
        cfg.submechanism_file = sub_mec_files[i];
        compareRobotModels(cfg, tip_frames[i], verbose);
    }
}

BOOST_AUTO_TEST_CASE(floating_base){

    string urdf_file = "../../../../models/kuka/urdf/kuka_iiwa.urdf";
    string sub_mec_file = "../../../../models/kuka/hyrodyn/kuka_iiwa_floating_base.yml";
    string tip_frame = "kuka_lbr_l_tcp";
    bool verbose = true;

    RobotModelConfig cfg(urdf_file);
    cfg.submechanism_file = sub_mec_file;
    cfg.floating_base = true;

    compareRobotModels(cfg, tip_frame, verbose);
}
