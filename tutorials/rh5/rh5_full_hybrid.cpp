#include <solvers/qpoases/QPOasesSolver.hpp>
#include <robot_models/hyrodyn/RobotModelHyrodyn.hpp>
#include <core/RobotModelConfig.hpp>
#include <scenes/acceleration_reduced_tsid/AccelerationSceneReducedTSID.hpp>
#include <controllers/CartesianPosPDController.hpp>
#include <tasks/SpatialAccelerationTask.hpp>
#include <tasks/JointAccelerationTask.hpp>
#include <tools/JointIntegrator.hpp>
#include <unistd.h>
#include <chrono>

using namespace wbc;
using namespace std;
using namespace qpOASES;
using namespace wbc;

int main(){

    double dt = 0.001;

    // Create robot model
    RobotModelPtr robot_model = std::make_shared<RobotModelHyrodyn>();

    // Configure a serial robot model with floating base and two contact points: {"LLAnkle_FT", "LRAnkle_FT"}.
    // Note that the joint names have to contain {"floating_base_trans_x", "floating_base_trans_y", "floating_base_trans_z",
    // "floating_base_rot_x", "floating_base_rot_y", "floating_base_rot_z"} in addition to the actuated joints.
    // Also a valid initial state (pose/twist/acceleration) of the floating base should be passed
    types::RigidBodyState floating_base_state;
    floating_base_state.pose.position = Eigen::Vector3d(-0.0, 0.0, 0.87);
    floating_base_state.pose.orientation = Eigen::Quaterniond(1,0,0,0);
    floating_base_state.twist.setZero();
    floating_base_state.acceleration.setZero();
    RobotModelConfig config;
    config.file_or_string = "../../../models/rh5/urdf/rh5_hybrid.urdf";
    config.submechanism_file = "../../../models/rh5/hyrodyn/rh5_hybrid_floating_base.yml";
    config.floating_base = true;
    config.contact_points = {types::Contact("LLAnkle_FT",1,0.6,0.1,0.05),types::Contact("LRAnkle_FT",1,0.6,0.1,0.05)};
    if(!robot_model->configure(config))
        return -1;
    
    // Configure solver. We have to use QPOases in this case, as it can deal with hard constraints
    // like rigid feet contact points
    QPSolverPtr solver = std::make_shared<QPOASESSolver>();
    Options options = std::dynamic_pointer_cast<QPOASESSolver>(solver)->getOptions();
    options.enableRegularisation = BT_TRUE;
    options.enableFarBounds = BT_FALSE;
    options.printLevel = PL_NONE;
    options.print();
    std::dynamic_pointer_cast<QPOASESSolver>(solver)->setOptions(options);
    std::dynamic_pointer_cast<QPOASESSolver>(solver)->setMaxNoWSR(1000);

    // Configure Scene, we have to use VelocitySceneQuadraticCost here, since it implements
    // rigid contact constraints for the feet contacts. Create a task for controlling the root link in
    // world coordinates

    uint na = robot_model->na();
    SpatialAccelerationTaskPtr cart_task = make_shared<SpatialAccelerationTask>(TaskConfig("com_position",0,Eigen::VectorXd::Ones(6),1),
                                                                               robot_model,
                                                                               "RH5_Root_Link");
    Eigen::VectorXd weights = Eigen::VectorXd::Ones(na)*0.1;
    weights.segment(20,12).setZero();                                                                               
    JointAccelerationTaskPtr jnt_task = make_shared<JointAccelerationTask>(TaskConfig("jnt_position",0,weights,1),
                                                                               robot_model,
                                                                               robot_model->jointNames());                                                                               
    AccelerationSceneReducedTSID scene(robot_model, solver, dt, 6);
    if(!scene.configure({cart_task, jnt_task}))
        return -1;
    
    // Configure the controller. In this case, we use a Cartesian position controller. The controller implements the following control law:
    //
    //    v_d = kd*v_r + kp(x_r - x).
    //
    // As we don't use feed forward velocity here, we can ignore the factor kd.
    CartesianPosPDController controller;
    Eigen::VectorXd p_gain(6), d_gain(6);
    p_gain.segment(0,3).setConstant(30.0);
    p_gain.segment(3,3).setZero();
    d_gain.segment(0,3).setConstant(10.0);
    d_gain.segment(3,3).setZero();
    controller.setPGain(p_gain);
    controller.setDGain(d_gain);

    // Choose an initial joint state. For velocity-based WBC only the current position of all joint has to be passed.
    // Note that you don't have to pass the floating base pose here.
    uint nj = robot_model->na();
    Eigen::VectorXd q(nj);
    types::JointState joint_state;
    joint_state.resize(nj);
    joint_state.position << 0.0,  0.0,  0.0,
                            0.0,  0.0,  0.0,
                            0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,
                            0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,
                            0.0, 0.0, 0.04, 0.044, 0.022, 0.022,
                            0.0, 0.0, 0.04, 0.044, 0.022, 0.022;
    joint_state.velocity.setZero();
    joint_state.acceleration.setZero();

    // Choose a valid reference pose x_r, which is defined in cart_task.ref_frame and defines the desired pose of
    // the cart_task.ref_tip frame. The pose will be passed as setpoint to the controller.
    types::Pose ref_pose, pose;
    types::SpatialAcceleration ref_acc, ctrl_output;
    types::Twist ref_twist, twist;
    ref_pose.position = Eigen::Vector3d(-0.0,0,0.7);
    ref_pose.orientation = Eigen::Quaterniond(1,0,0,0);
    ref_twist.setZero();
    ref_acc.setZero();
    pose.position.setZero();
    pose.orientation.setIdentity();

    // Run control loop
    double loop_time = dt; // seconds
    types::JointCommand solver_output;
    JointIntegrator joint_integrator;
    while((ref_pose.position - pose.position).norm() > 1e-4){

        auto s = std::chrono::high_resolution_clock::now();

        // Update the robot model. WBC will only work if at least one joint state with valid timestamp has been passed to the robot model.
        // Note that you have to pass the floating base state as well now!
        robot_model->update(joint_state.position,
                            joint_state.velocity,
                            joint_state.acceleration,
                            floating_base_state.pose,
                            floating_base_state.twist,
                            floating_base_state.acceleration);

        // Update controller. The feedback is the pose of the tip link described in ref_frame link
        pose = robot_model->pose(cart_task->tipFrame());
        twist = robot_model->twist(cart_task->tipFrame());
        ctrl_output = controller.update(ref_pose, ref_twist, ref_acc, pose, twist);

        // Update constraints. Pass the control output of the controller to the corresponding constraint.
        // The control output is the gradient of the task function that is to be minimized during execution.
        cart_task->setReference(ctrl_output);

        // Update WBC scene. The output is a (hierarchical) quadratic program (QP), which can be solved by any standard QP solver
        HierarchicalQP hqp = scene.update();

        // Solve the QP. The output is the joint velocity that achieves the task space velocity demanded by the controller, i.e.,
        // this joint velocity will drive the end effector to the reference x_r
        solver_output = scene.solve(hqp);

        // Update joint state by integrating the joint accelerations from the solver output
        joint_integrator.integrate(joint_state, solver_output, loop_time, types::CommandMode::ACCELERATION, RECTANGULAR, true);

        joint_state.position = solver_output.position;
        joint_state.velocity = solver_output.velocity;
        joint_state.acceleration = solver_output.acceleration;

        auto e = std::chrono::high_resolution_clock::now();
        double solve_time = std::chrono::duration_cast<std::chrono::microseconds>(e-s).count();

        // Update floating base pose, use an over-simplistic estimation
        types::Pose pose_1 = robot_model->pose("RH5_Root_Link");
        types::Pose pose_2 = robot_model->pose("LLAnkle_FT");
        types::Pose pose_3;
        Eigen::Affine3d t1,t2,t3;
        t1 = pose_1.orientation;
        t1.pretranslate(pose_1.position);
        t2 = pose_2.orientation;
        t2.pretranslate(pose_2.position);
        t3 = t2.inverse()*t1;
        floating_base_state.pose.position = -t3.translation();
        floating_base_state.pose.position[0]=floating_base_state.pose.position[1]=0;

        // Floating base velocity feedback
        {
            const std::vector<types::Contact>& contacts = robot_model->getContacts();
            Eigen::MatrixXd Jc(6*contacts.size(), robot_model->nj());
            for(size_t i = 0; i < contacts.size(); i++)
                Jc.middleRows(6*i,6) = robot_model->spaceJacobian(contacts[i].frame_id);
            Eigen::VectorXd v_fb = -Jc.leftCols(6).completeOrthogonalDecomposition().solve(Jc.rightCols(nj) * joint_state.velocity);
            // The pose estimate above keeps x/y and the orientation fixed, so only use the vertical velocity
            floating_base_state.twist.setZero();
            floating_base_state.twist.linear[2] = v_fb[2];
        }

        cout<<"setpoint: x: "<<ref_pose.position(0)<<" y: "<<ref_pose.position(1)<<" z: "<<ref_pose.position(2)<<endl;
        cout<<"setpoint: qx: "<<ref_pose.orientation.x()<<" qy: "<<ref_pose.orientation.y()<<" qz: "<<ref_pose.orientation.z()<<" qw: "<<ref_pose.orientation.w()<<endl<<endl;
        cout<<"feedback x: "<<pose.position(0)<<" y: "<<pose.position(1)<<" z: "<<pose.position(2)<<endl;
        cout<<"feedback qx: "<<pose.orientation.x()<<" qy: "<<pose.orientation.y()<<" qz: "<<pose.orientation.z()<<" qw: "<<pose.orientation.w()<<endl<<endl;
        cout<<"Solver output: "; cout<<endl;
        cout<<"Joint Names:   "; for(uint i = 0; i < nj; i++) cout<<robot_model->jointNames()[i]<<" "; cout<<endl;
        cout<<"Position:      "; cout<<solver_output.position.transpose()<<" "; cout<<endl;
        cout<<"Velocity:      "; cout<<solver_output.velocity.transpose()<<" "; cout<<endl;
        cout<<"Acceleration:  "; cout<<solver_output.acceleration.transpose()<<" "; cout<<endl;
        cout<<"Effort:        "; cout<<solver_output.effort.transpose()<<" "; cout<<endl;
        cout<<"Contact Forces: "; cout<<scene.getContactWrenches()[0].force.transpose()<<" "<<scene.getContactWrenches()[0].torque.transpose(); cout<<endl;
        cout<<"Contact Forces: "; cout<<scene.getContactWrenches()[1].force.transpose()<<" "<<scene.getContactWrenches()[1].torque.transpose(); cout<<endl;
        cout<<"solve time:    " << solve_time << " (mu s)" << endl;
        cout<<"---------------------------------------------------------------------------------------------"<<endl<<endl;

        usleep(loop_time * 1e6);
    }

    return 0;
}
