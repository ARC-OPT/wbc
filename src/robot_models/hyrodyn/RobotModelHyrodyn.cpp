#include "RobotModelHyrodyn.hpp"
#include <urdf_parser/urdf_parser.h>
#include "../../tools/URDFTools.hpp"
#include "../../tools/Logger.hpp"
#include <tinyxml2.h>
#include <yaml-cpp/yaml.h>
#include <fstream>
#include <cstdlib>
#include <climits>

namespace wbc{

RobotModelRegistry<RobotModelHyrodyn> RobotModelHyrodyn::reg("hyrodyn");

RobotModelHyrodyn::RobotModelHyrodyn(){
}

RobotModelHyrodyn::~RobotModelHyrodyn(){
}

void RobotModelHyrodyn::clear(){

    RobotModel::clear();

    hyrodyn = hyrodyn::RobotModel_HyRoDyn();
    hyrodyn_forward_model = hyrodyn::RobotModel_HyRoDyn();
}

void RobotModelHyrodyn::addFloatingBaseToURDF(urdf::ModelInterfaceSharedPtr& robot_urdf, const std::string &world_frame_id){

    std::vector<std::string> floating_base_names = {"floating_base_trans_x", "floating_base_trans_y", "floating_base_trans_z",
                                                    "floating_base_rot_x", "floating_base_rot_y", "floating_base_rot_z"};
    auto *doc = urdf::exportURDF(robot_urdf);
    std::string filename = "/tmp/robot_urdf";
    doc->SaveFile(filename.c_str());
    std::ifstream file;
    file.open(filename);
    if(!file){
        std::cout << "Could not open " << filename << std::endl;
        exit(0);
    }
    std::string robot_xml_string( (std::istreambuf_iterator<char>(file) ),(std::istreambuf_iterator<char>()) );
    robot_xml_string.erase(robot_xml_string.find("</robot>"), std::string("</robot>").length());
    std::string floating_base = std::string("  <link name='" + world_frame_id + "'>\n")   +
            "    <inertial>" +
            "      <origin rpy='0 0 0' xyz='0 0 0'/>" +
            "      <mass value='0.001'/>" +
            "      <inertia ixx='0' ixy='0' ixz='0' iyy='0' iyz='0' izz='0'/>" +
            "    </inertial>" +
            "  </link>" +

            "  <link name='link_floating_base_trans_x'>"   +
            "    <inertial>" +
            "      <origin rpy='0 0 0' xyz='0 0 0'/>" +
            "      <mass value='0.001'/>" +
            "      <inertia ixx='0' ixy='0' ixz='0' iyy='0' iyz='0' izz='0'/>" +
            "    </inertial>" +
            "  </link\n>" +

            "  <link name='link_floating_base_trans_y'>"   +
            "    <inertial>" +
            "      <origin rpy='0 0 0' xyz='0 0 0'/>" +
            "      <mass value='0.001'/>" +
            "      <inertia ixx='0' ixy='0' ixz='0' iyy='0' iyz='0' izz='0'/>" +
            "    </inertial>" +
            "  </link\n>" +

            "  <link name='link_floating_base_trans_z'>"   +
            "    <inertial>" +
            "      <origin rpy='0 0 0' xyz='0 0 0'/>" +
            "      <mass value='0.001'/>" +
            "      <inertia ixx='0' ixy='0' ixz='0' iyy='0' iyz='0' izz='0'/>" +
            "    </inertial>" +
            "  </link\n>" +

            "  <link name='link_floating_base_rot_x'>"   +
            "    <inertial>" +
            "      <origin rpy='0 0 0' xyz='0 0 0'/>" +
            "      <mass value='0.001'/>" +
            "      <inertia ixx='0' ixy='0' ixz='0' iyy='0' iyz='0' izz='0'/>" +
            "    </inertial>" +
            "  </link\n>" +

            "  <link name='link_floating_base_rot_y'>"   +
            "    <inertial>" +
            "      <origin rpy='0 0 0' xyz='0 0 0'/>" +
            "      <mass value='0.001'/>" +
            "      <inertia ixx='0' ixy='0' ixz='0' iyy='0' iyz='0' izz='0'/>" +
            "    </inertial>" +
            "  </link\n>" +

           "  <joint name='floating_base_trans_x' type='prismatic'>\n"   +
             "  <parent link='" + world_frame_id + "'/>\n"   +
             "  <child link='link_floating_base_trans_x'/>\n"   +
             "  <origin rpy='0 0 0' xyz='0 0 0'/>\n"   +
             "  <axis xyz='1 0 0'/>\n"   +
             "  <limit effort='1000' lower='-1000' upper='1000' velocity='1000'/>\n"   +
           "  </joint>\n"   +

           "  <joint name='floating_base_trans_y' type='prismatic'>\n"   +
             "  <parent link='link_floating_base_trans_x'/>\n"   +
             "  <child link='link_floating_base_trans_y'/>\n"   +
             "  <origin rpy='0 0 0' xyz='0 0 0'/>\n"   +
             "  <axis xyz='0 1 0'/>\n"   +
             "  <limit effort='1000' lower='-1000' upper='1000' velocity='1000'/>\n"   +
           "  </joint>\n"   +

           "  <joint name='floating_base_trans_z' type='prismatic'>\n"   +
             "  <parent link='link_floating_base_trans_y'/>\n"   +
             "  <child link='link_floating_base_trans_z'/>\n"   +
             "  <origin rpy='0 0 0' xyz='0 0 0'/>\n"   +
             "  <axis xyz='0 0 1'/>\n"   +
             "  <limit effort='1000' lower='-1000' upper='1000' velocity='1000'/>\n"   +
           "  </joint>\n"   +

           "  <joint name='floating_base_rot_x' type='revolute'>\n"   +
             "  <parent link='link_floating_base_trans_z'/>\n"   +
             "  <child link='link_floating_base_rot_x'/>\n"   +
             "  <origin rpy='0 0 0' xyz='0 0 0'/>\n"   +
             "  <axis xyz='1 0 0'/>\n"   +
             "  <limit effort='1000' lower='-1000' upper='1000' velocity='1000'/>\n"   +
           "  </joint>\n"   +

           "  <joint name='floating_base_rot_y' type='revolute'>\n"   +
             "  <parent link='link_floating_base_rot_x'/>\n"   +
             "  <child link='link_floating_base_rot_y'/>\n"   +
             "  <origin rpy='0 0 0' xyz='0 0 0'/>\n"   +
             "  <axis xyz='0 1 0'/>\n"   +
             "  <limit effort='1000' lower='-1000' upper='1000' velocity='1000'/>\n"   +
           "  </joint>\n"   +

           "  <joint name='floating_base_rot_z' type='revolute'>\n"   +
             "  <parent link='link_floating_base_rot_y'/>\n"   +
             "  <child link='" + robot_urdf->getRoot()->name + "'/>\n"   +
             "  <origin rpy='0 0 0' xyz='0 0 0'/>\n"   +
             "  <axis xyz='0 0 1'/>\n"   +
             "  <limit effort='1000' lower='-1000' upper='1000' velocity='1000'/>\n"   +
           "  </joint>\n";
    robot_xml_string += floating_base + "</robot>";
    robot_urdf = urdf::parseURDF(robot_xml_string);
}

bool RobotModelHyrodyn::configure(const RobotModelConfig& cfg){

    clear();

    // 1. Load Robot Model

    robot_model_config = cfg;
    robot_urdf = loadRobotURDF(cfg.file_or_string);
    if(!robot_urdf){
        log(logERROR)<<"Unable to parse urdf model";
        return false;
    }
    base_frame = robot_urdf->getRoot()->name;
    URDFTools::applyJointBlacklist(robot_urdf, cfg.joint_blacklist);

    // URDF and submechanism file for the forward model (actuator state -> independent joint state), which has no floating base
    std::string forward_urdf_file = "/tmp/forward_model.urdf";
    std::string forward_submechanism_file = "/tmp/forward_model_submechanisms.yml";
    {
        tinyxml2::XMLDocument *forward_doc = urdf::exportURDF(robot_urdf);
        forward_doc->SaveFile(forward_urdf_file.c_str());
        delete forward_doc;
        try{
            YAML::Node submechanisms_file = YAML::LoadFile(cfg.submechanism_file);
            YAML::Node forward_submechanisms(YAML::NodeType::Sequence);
            // HyRoDyn resolves file_path entries relative to the directory of the submechanism file. Since the forward model's
            // submechanism file is stored in /tmp, refer to the original directory via "/tmp/../<absolute dir>/"
            size_t sep = cfg.submechanism_file.find_last_of('/');
            std::string dir = sep == std::string::npos ? "." : cfg.submechanism_file.substr(0, sep);
            char* abs_dir = realpath(dir.c_str(), nullptr);
            if(!abs_dir)
                throw std::runtime_error("Unable to resolve directory of submechanism file " + cfg.submechanism_file);
            std::string forward_prefix = std::string("..") + abs_dir + "/";
            free(abs_dir);
            for(const auto& s : submechanisms_file["submechanisms"]){
                if(s["type"] && s["type"].as<std::string>() == "3T+3R") // Remove free flyer joint
                    continue;
                YAML::Node sub = YAML::Clone(s);
                if(sub["file_path"])
                    sub["file_path"] = forward_prefix + sub["file_path"].as<std::string>();
                forward_submechanisms.push_back(sub);
            }
            YAML::Node forward_file;
            forward_file["submechanisms"] = forward_submechanisms;
            for(auto it = submechanisms_file.begin(); it != submechanisms_file.end(); ++it)
                if(it->first.as<std::string>() != "submechanisms")
                    forward_file[it->first] = it->second;
            std::ofstream out(forward_submechanism_file);
            out << forward_file;
        }
        catch(const std::exception& e){
            log(logERROR) << "Failed to read submechanism file " << cfg.submechanism_file << ": " << e.what();
            return false;
        }
    }

    // Add floating base
    has_floating_base = cfg.floating_base;
    world_frame = base_frame;
    if(has_floating_base){
        addFloatingBaseToURDF(robot_urdf);
        world_frame = robot_urdf->getRoot()->name;
    }

    tinyxml2::XMLDocument *doc = urdf::exportURDF(robot_urdf);
    std::string robot_urdf_file = "/tmp/floating_base_model.urdf";
    doc->SaveFile(robot_urdf_file.c_str());
    try{
        hyrodyn.load_robotmodel(robot_urdf_file, cfg.submechanism_file, false);
        hyrodyn_forward_model.load_robotmodel(forward_urdf_file, forward_submechanism_file, false);
    }
    catch(const std::exception& e){
        log(logERROR) << "Failed to load hyrodyn model from URDF " << robot_urdf_file <<
                       " and submechanism file " << cfg.submechanism_file << ": " << e.what();
        return false;
    }

    joint_state.resize(hyrodyn.active_dof);
    joint_names = hyrodyn.jointnames_active;
    actuated_joint_names = hyrodyn.jointnames_active;
    independent_joint_names = hyrodyn.jointnames_independent;

    // Read Joint Limits
    URDFTools::jointLimitsFromURDF(robot_urdf, joint_limits, actuated_joint_names);
        if(!cfg.max_joint_acceleration.empty()){
        if(cfg.max_joint_acceleration.size() != na()){
            log(logERROR)<<"Size of joint acceleration limits in robot model config should be "<<na()<<" but is "<<cfg.max_joint_acceleration.size();
            return false;
        }
        Eigen::VectorXd max_acc = Eigen::Map<Eigen::VectorXd>((double* )cfg.max_joint_acceleration.data(), na());
        joint_limits.max.acceleration = max_acc;
        joint_limits.min.acceleration = -1*max_acc;
    }

    // 2. Create data structures

    contacts = cfg.contact_points;
    selection_matrix.resize(na(),nj());
    selection_matrix.setZero();
    for(uint i = 0; i < actuated_joint_names.size(); i++)
        selection_matrix(i, nfb() + i) = 1.0;
    joint_weights.resize(nj());
    joint_weights.setConstant(1.0);

    q.resize(na() + nfb());
    qd.resize(na() + nfb());
    qdd.resize(na() + nfb());

    log(logDEBUG) << "------------------- WBC RobotModelHyrodyn -----------------";
    log(logDEBUG) << "Robot Name " << robot_urdf->getName();
    log(logDEBUG) << "Floating base robot: " << hyrodyn.floating_base_robot;
    log(logDEBUG) << "Joint Names";
    for(auto n : jointNames())
        log(logDEBUG) << n;
    log(logDEBUG) << "Actuated Joint Names";
    for(auto n : actuatedJointNames())
        log(logDEBUG) << n;
    log(logDEBUG) << "Joint Limits";
    for(uint i = 0; i < na(); i++)
        log(logDEBUG) << actuated_joint_names[i] << ": Max. Pos: " << joint_limits.max.position[i] << ", "
                           << "  Min. Pos: " << joint_limits.min.position[i] << ", "
                           << "  Max. Vel: " << joint_limits.max.velocity[i] << ", "
                           << "  Max. Eff: " << joint_limits.max.effort[i];
    log(logDEBUG) << "------------------------------------------------------------";

    configured = true;

    return true;
}

void RobotModelHyrodyn::update(const Eigen::VectorXd& joint_positions,
                               const Eigen::VectorXd& joint_velocities,
                               const Eigen::VectorXd& joint_accelerations,
                               const types::Pose& fb_pose,
                               const types::Twist& fb_twist,
                               const types::SpatialAcceleration& fb_acc){

    assert(configured);
    assert(joint_positions.size() == na());
    assert(joint_velocities.size() == na());
    assert(joint_accelerations.size() == na());

    resetData();

    hyrodyn_forward_model.u = joint_positions;
    hyrodyn_forward_model.ud = joint_velocities;
    hyrodyn_forward_model.udd = joint_accelerations;
    hyrodyn_forward_model.calculate_forward_system_state();

    if(has_floating_base){
        floating_base_state.pose = fb_pose;
        floating_base_state.twist = fb_twist;
        floating_base_state.acceleration = fb_acc;

        // Transformation from fb body linear acceleration to fb joint linear acceleration:
        // since RBDL treats the floating Eigen as XYZ translation followed by spherical
        // aj is S*qdd(i)
        // j is parent of i
        // a(i) = Xa(j) + aj + cross(v(i), vj)
        // For pinocchio we give directly a(fb), for RBDL we give aj instead (for the first two joints)
        // so we have to remove the cross contribution cross(v(i), vj) from it
        Eigen::Matrix3d fb_rot = floating_base_state.pose.orientation.toRotationMatrix();
        types::Twist fb_twist_tmp = floating_base_state.twist;
        types::SpatialAcceleration fb_acc_tmp = floating_base_state.acceleration;
        // WBC gives the floating base twist/acceleration in local-world-aligned representation, while RBDL's spherical joint expects
        // the angular part in body coordinates
        fb_twist_tmp.angular = fb_rot.transpose() * floating_base_state.twist.angular;
        fb_acc_tmp.angular = fb_rot.transpose() * floating_base_state.acceleration.angular;

        Eigen::VectorXd spherical_j_vel(6);
        spherical_j_vel << fb_twist_tmp.angular, Eigen::Vector3d::Zero();
        Eigen::VectorXd spherical_b_vel(6);
        spherical_b_vel << fb_twist_tmp.angular, fb_rot.transpose() * fb_twist_tmp.linear;

        Eigen::VectorXd fb_spherical_cross = Math::crossm(spherical_b_vel, spherical_j_vel);
        // remove cross contribution from linear acc s(in world coordinates as RBDL want)
        fb_acc_tmp.linear = fb_acc_tmp.linear - fb_rot * fb_spherical_cross.tail<3>();

        hyrodyn.floating_robot_pose.segment(0,3) = q.segment(0,3) = floating_base_state.pose.position;
        hyrodyn.floating_robot_pose[3] = q[3] = floating_base_state.pose.orientation.x();
        hyrodyn.floating_robot_pose[4] = q[4] = floating_base_state.pose.orientation.y();
        hyrodyn.floating_robot_pose[5] = q[5] = floating_base_state.pose.orientation.z();
        hyrodyn.floating_robot_pose[6] = q[6] = floating_base_state.pose.orientation.w();
        hyrodyn.floating_robot_twist.segment(0,3) = qd.segment(3,3) = fb_twist_tmp.angular;
        hyrodyn.floating_robot_twist.segment(3,3) = qd.segment(0,3) = fb_twist_tmp.linear;
        hyrodyn.floating_robot_accn.segment(0,3) = qdd.segment(3,3) = fb_acc_tmp.angular;
        hyrodyn.floating_robot_accn.segment(3,3) = qdd.segment(0,3) = fb_acc_tmp.linear;

        hyrodyn.y_robot   = hyrodyn_forward_model.y;
        hyrodyn.yd_robot  = hyrodyn_forward_model.yd;
        hyrodyn.ydd_robot = hyrodyn_forward_model.ydd;
            
        hyrodyn.update_all_independent_coordinates();

        q.segment(0,7) = hyrodyn.y.segment(0,7);
        qd.segment(0,6) = hyrodyn.yd.segment(0,6);
        qdd.segment(0,6) = hyrodyn.ydd.segment(0,6);
    }
    else{
        hyrodyn.y   = hyrodyn_forward_model.y;
        hyrodyn.yd  = hyrodyn_forward_model.yd;
        hyrodyn.ydd = hyrodyn_forward_model.ydd;
    }

    // Velocity dependent loop closure term in actuation space (udd = Ju*ydd + loop_closure_acc_bias). Computed as udd for ydd = 0
    tmp_ydd = hyrodyn.ydd;
    hyrodyn.ydd.setZero();
    hyrodyn.calculate_system_state();
    loop_closure_acc_bias = hyrodyn.udd;
    hyrodyn.ydd = tmp_ydd;

    // Compute system state
    hyrodyn.calculate_system_state();

    q.tail(na())   = hyrodyn.u;
    qd.tail(na())  = hyrodyn.ud;
    qdd.tail(na()) = hyrodyn.udd;

    joint_state.position     = hyrodyn.u.tail(na());
    joint_state.velocity     = hyrodyn.ud.tail(na());
    joint_state.acceleration = hyrodyn.udd.tail(na());

    updateData();
    updated = true;
}

const types::Pose &RobotModelHyrodyn::pose(const std::string &frame_id){
    assert(updated);
    assert(frame_id != world_frame);

    if(pose_map.count(frame_id) == 0)
        pose_map[frame_id] = Pose();

    if(pose_map[frame_id].needs_recompute){
        hyrodyn.calculate_forward_kinematics(frame_id);    
        pose_map[frame_id].data.position    = hyrodyn.pose.segment(0,3);
        pose_map[frame_id].data.orientation = Eigen::Quaterniond(hyrodyn.pose[6],hyrodyn.pose[3],hyrodyn.pose[4],hyrodyn.pose[5]);
        pose_map[frame_id].needs_recompute = false;
    }
    return pose_map[frame_id].data;
}

const types::Twist &RobotModelHyrodyn::twist(const std::string &frame_id){
    assert(updated);
    assert(frame_id != world_frame);

    if(twist_map.count(frame_id) == 0)
        twist_map[frame_id] = Twist();

    if(twist_map[frame_id].needs_recompute){
        hyrodyn.calculate_forward_kinematics(frame_id);    
        twist_map[frame_id].data.linear  = hyrodyn.twist.segment(3,3);
        twist_map[frame_id].data.angular = hyrodyn.twist.segment(0,3);
        twist_map[frame_id].needs_recompute = false;
    }
    return twist_map[frame_id].data;
}

const types::SpatialAcceleration &RobotModelHyrodyn::acceleration(const std::string &frame_id){
    assert(updated);
    assert(frame_id != world_frame);

    if(acc_map.count(frame_id) == 0)
        acc_map[frame_id] = SpatialAcceleration();

    if(acc_map[frame_id].needs_recompute){
        hyrodyn.calculate_forward_kinematics(frame_id);    
        acc_map[frame_id].data.linear  = hyrodyn.spatial_acceleration.segment(3,3);
        acc_map[frame_id].data.angular = hyrodyn.spatial_acceleration.segment(0,3);
        acc_map[frame_id].needs_recompute = false;
    }
    return acc_map[frame_id].data;
}

const Eigen::MatrixXd &RobotModelHyrodyn::spaceJacobian(const std::string &frame_id){
    assert(updated);
    assert(frame_id != world_frame);

    if(space_jac_map.count(frame_id) == 0)
        space_jac_map[frame_id] = Matrix();

    if(space_jac_map[frame_id].needs_recompute){
        
        space_jac_map[frame_id].data.resize(6,na()+nfb());
        space_jac_map[frame_id].data.setZero();
        if(hyrodyn.floating_base_robot){
            hyrodyn.calculate_space_jacobian_actuation_space_including_floatingbase(frame_id);
            uint n_cols = hyrodyn.Jsufb.cols();
            space_jac_map[frame_id].data.block(0,0,3,n_cols) = hyrodyn.Jsufb.block(3,0,3,n_cols);
            space_jac_map[frame_id].data.block(3,0,3,n_cols) = hyrodyn.Jsufb.block(0,0,3,n_cols);
        }else{
            hyrodyn.calculate_space_jacobian_actuation_space(frame_id);
            uint n_cols = hyrodyn.Jsu.cols();
            space_jac_map[frame_id].data.block(0,0,3,n_cols) = hyrodyn.Jsu.block(3,0,3,n_cols);
            space_jac_map[frame_id].data.block(3,0,3,n_cols) = hyrodyn.Jsu.block(0,0,3,n_cols);
        }
        space_jac_map[frame_id].needs_recompute = false;
    }

    return space_jac_map[frame_id].data;
}

const Eigen::MatrixXd &RobotModelHyrodyn::bodyJacobian(const std::string &frame_id){
    assert(updated);
    assert(frame_id != world_frame);

    if(body_jac_map.count(frame_id) == 0)
        body_jac_map[frame_id] = Matrix();

    if(body_jac_map[frame_id].needs_recompute){
        
        body_jac_map[frame_id].data.resize(6,na()+nfb());
        body_jac_map[frame_id].data.setZero();
        if(hyrodyn.floating_base_robot){
            hyrodyn.calculate_body_jacobian_actuation_space_including_floatingbase(frame_id);
            uint n_cols = hyrodyn.Jsufb.cols();
            body_jac_map[frame_id].data.block(0,0,3,n_cols) = hyrodyn.Jbufb.block(3,0,3,n_cols);
            body_jac_map[frame_id].data.block(3,0,3,n_cols) = hyrodyn.Jbufb.block(0,0,3,n_cols);
        }else{
            hyrodyn.calculate_body_jacobian_actuation_space(frame_id);
            uint n_cols = hyrodyn.Jsu.cols();
            body_jac_map[frame_id].data.block(0,0,3,n_cols) = hyrodyn.Jbu.block(3,0,3,n_cols);
            body_jac_map[frame_id].data.block(3,0,3,n_cols) = hyrodyn.Jbu.block(0,0,3,n_cols);
        }
        body_jac_map[frame_id].needs_recompute = false;
    }

    return body_jac_map[frame_id].data;
}

const Eigen::MatrixXd &RobotModelHyrodyn::comJacobian(){
    assert(updated);

    log(logWARNING) << "RobotModelHyrodyn::comJacobian() only works for serial (independent joint space) models right now.";

    if(com_jac.empty())
        com_jac.push_back(Matrix());

    if(com_jac[0].needs_recompute){

        hyrodyn.calculate_com_jacobian();
        com_jac[0].data.resize(3,na()+nfb());
        com_jac[0].data = hyrodyn.Jcom;
        com_jac[0].needs_recompute = false;
    }

    return com_jac[0].data;
}

const types::SpatialAcceleration &RobotModelHyrodyn::spatialAccelerationBias(const std::string &frame_id){

    assert(updated);
    assert(frame_id != world_frame);

    if(spatial_acc_bias_map.count(frame_id) == 0)
        spatial_acc_bias_map[frame_id] = SpatialAcceleration();

    if(spatial_acc_bias_map[frame_id].needs_recompute){

        hyrodyn.calculate_spatial_acceleration_bias(frame_id);

        spatial_acc_bias_map[frame_id].data.linear = hyrodyn.spatial_acceleration_bias.segment(3,3);
        spatial_acc_bias_map[frame_id].data.angular = hyrodyn.spatial_acceleration_bias.segment(0,3);

        // HyRoDyn computes the bias for ydd = 0. Since the Jacobian is given in actuation space, the bias has to refer to udd = 0:
        // a = J_y*ydd + b_y = J_u*udd + b_y - J_u*loop_closure_acc_bias
        Eigen::VectorXd corr = spaceJacobian(frame_id).rightCols(na()) * loop_closure_acc_bias;
        spatial_acc_bias_map[frame_id].data.linear -= corr.head<3>();
        spatial_acc_bias_map[frame_id].data.angular -= corr.tail<3>();
        spatial_acc_bias_map[frame_id].needs_recompute = false;
    }

    return spatial_acc_bias_map[frame_id].data;
}

const Eigen::MatrixXd &RobotModelHyrodyn::jointSpaceInertiaMatrix(){

    assert(updated);

    if(joint_space_inertia_mat.empty())
        joint_space_inertia_mat.push_back(Matrix());

    if(joint_space_inertia_mat[0].needs_recompute){
        if(hyrodyn.floating_base_robot){
            hyrodyn.calculate_mass_interia_matrix_actuation_space_including_floatingbase();
            joint_space_inertia_mat[0].data = hyrodyn.Hufb;
        }
        else{
            hyrodyn.calculate_mass_interia_matrix_actuation_space();
            joint_space_inertia_mat[0].data = hyrodyn.Hu;
        }
        joint_space_inertia_mat[0].needs_recompute = false;
    }

    return joint_space_inertia_mat[0].data;
}

const Eigen::VectorXd &RobotModelHyrodyn::biasForces(){

    assert(updated);

    if(bias_forces.empty())
        bias_forces.push_back(Vector());

    if(bias_forces[0].needs_recompute){
        tmp_ydd = hyrodyn.ydd;
        hyrodyn.ydd.setZero();
        if(hyrodyn.floating_base_robot){
            hyrodyn.calculate_inverse_dynamics_including_floatingbase();
            bias_forces[0].data = hyrodyn.Tau_actuated_floatingbase;
        }
        else{
            hyrodyn.calculate_inverse_dynamics();
            bias_forces[0].data = hyrodyn.Tau_actuated;
        }
        hyrodyn.ydd = tmp_ydd;
        // HyRoDyn computes the bias forces for ydd = 0. Since the inertia matrix is given in actuation space, the bias forces have
        // to refer to udd = 0: tau = M_u*udd + h(ydd=0) - M_u*loop_closure_acc_bias
        bias_forces[0].data -= jointSpaceInertiaMatrix().rightCols(na()) * loop_closure_acc_bias;
        bias_forces[0].needs_recompute = false;
    }

    return bias_forces[0].data;
}

const types::RigidBodyState& RobotModelHyrodyn::centerOfMass(){

    assert(updated);

    if(com_rbs.empty())
        com_rbs.push_back(RigidBodyState());

    if(com_rbs[0].needs_recompute){

        hyrodyn.calculate_com_properties();

        com_rbs[0].data.pose.position = hyrodyn.com;
        com_rbs[0].data.pose.orientation.setIdentity();
        com_rbs[0].data.twist.linear = hyrodyn.com_vel;
        com_rbs[0].data.twist.angular.setZero();
        com_rbs[0].data.acceleration.linear = hyrodyn.com_acc; // TODO: double check CoM acceleration
        com_rbs[0].data.acceleration.angular.setZero();
        com_rbs[0].needs_recompute = false;
    }

    return com_rbs[0].data;
}

const Eigen::VectorXd& RobotModelHyrodyn::inverseDynamics(const Eigen::VectorXd& qdd_ref, const std::vector<types::Wrench>& f_ext){

    assert(updated);

    if(qdd_ref.size() == 0)
        hyrodyn.udd = qdd;
    else
        hyrodyn.udd = qdd_ref;
    hyrodyn.u = q;
    hyrodyn.ud = qd;

    hyrodyn.calculate_forward_system_state();

    uint nc = robot_model_config.contact_points.size();
    hyrodyn.wrench_interaction.resize(nc);
    hyrodyn.wrench_points.resize(nc);
    hyrodyn.wrench_resolution.resize(nc);
    hyrodyn.f_ext.resize(nc);
    for(uint i = 0; i < nc; i++){
        hyrodyn.wrench_points[i] = robot_model_config.contact_points[i].frame_id;
        hyrodyn.wrench_interaction[i] = true; // Resistive
        hyrodyn.wrench_resolution[i]  = true; // body coordinates
        hyrodyn.f_ext[i].segment(0,3) = f_ext[i].torque;
        hyrodyn.f_ext[i].segment(3,3) = f_ext[i].force;        
    }
    hyrodyn.calculate_inverse_dynamics();
    hyrodyn.calculate_inverse_statics();
    tau = hyrodyn.Tau_actuated + hyrodyn.Tau_actuated_ext;
    return tau;
}

}
