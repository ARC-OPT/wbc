#include "AccelerationSceneReducedTSID.hpp"
#include "core/RobotModel.hpp"
#include "../../tools/Logger.hpp"

#include "../../constraints/RigidbodyDynamicsConstraint.hpp"
#include "../../constraints/ContactsAccelerationConstraint.hpp"
#include "../../constraints/JointLimitsAccelerationConstraint.hpp"
#include "../../constraints/EffortLimitsAccelerationConstraint.hpp"
#include "../../constraints/ContactsFrictionPointConstraint.hpp"
#include "../../constraints/ContactsFrictionSurfaceConstraint.hpp"

namespace wbc {

SceneRegistry<AccelerationSceneReducedTSID> AccelerationSceneReducedTSID::reg("acceleration_reduced_tsid");

AccelerationSceneReducedTSID::AccelerationSceneReducedTSID(RobotModelPtr robot_model, QPSolverPtr solver, const double dt, uint dim_contact, bool use_spatial_acc_bias) :
    Scene(robot_model, solver, dt),
    configured(false),
    dim_contact(dim_contact),
    use_spatial_acc_bias(use_spatial_acc_bias),
    acceleration_penalty(1e-8),
    contact_wrench_penalty(1e-12),
    acceleration_delta_penalty(0),
    wrench_delta_penalty(0),
    friction_cone_slack_penalty(0){

    // whether or not torques are removed  from the qp problem
    // this formulation includes torques !!!
    bool reduced = true; // DO NOT CHANGE

    // for now manually adding constraint to this scene (an option would be to take them during configuration)
    if(robot_model->hasFloatingBase())
        constraints.push_back(std::make_shared<RigidbodyDynamicsConstraint>(reduced,dim_contact));
    constraints.push_back(std::make_shared<ContactsAccelerationConstraint>(reduced, dim_contact, use_spatial_acc_bias));
    constraints.push_back(std::make_shared<JointLimitsAccelerationConstraint>(dt, reduced, dim_contact));
    constraints.push_back(std::make_shared<EffortLimitsAccelerationConstraint>(dim_contact));
    if(dim_contact == 3)
        constraints.push_back(std::make_shared<ContactsFrictionPointConstraint>(reduced));
    else if(dim_contact == 6){
        friction_surface_constraint = std::make_shared<ContactsFrictionSurfaceConstraint>(reduced);
        constraints.push_back(friction_surface_constraint);
    }
    else
        throw std::runtime_error("Invalid contact dimension, has to be either 3 or 6");
}

void AccelerationSceneReducedTSID::setFrictionConeSlackPenalty(const double w){
    if(!friction_surface_constraint){
        log(logERROR)<<"Friction cone slack variables are only available for surface contacts (dim_contact == 6)";
        return;
    }
    friction_cone_slack_penalty = w;
    friction_surface_constraint->setUseSlack(w > 0);
}

bool AccelerationSceneReducedTSID::configure(const std::vector<TaskPtr> &tasks_in){
    if(tasks_in.empty()){
        log(logERROR)<<"Empty WBC Task configuration";
        return false;
    }
    for(const TaskPtr& task : tasks_in){
        if(task->type != spatial_acceleration &&
           task->type != joint_acceleration &&
           task->type != com_acceleration &&
           task->type != contact_force &&
           task->type != contact_wrench ){
            log(logERROR)<<"Invalid task type: "<<task->type;
            return false;
        }
    }

    solver->reset();
    tasks.resize(1);
    tasks = tasks_in;
    hqp.resize(1);
    configured = true;

    return true;
}

const HierarchicalQP& AccelerationSceneReducedTSID::update(){

    assert(configured);

    uint nj = robot_model->nj();
    uint ncp = robot_model->nc();

    //////// Constraints

    bool has_bounds = false;
    size_t total_eqs = 0, total_ineqs = 0;
    for(auto contraint : constraints) {
        contraint->update(robot_model);
        if(contraint->type() == Constraint::equality)
            total_eqs += contraint->size();
        if(contraint->type() == Constraint::inequality)
            total_ineqs += contraint->size();
        if(contraint->type() == Constraint::bounds)
            has_bounds = true;
    }

    // Number of slack variables (one per contact, if the friction cone constraint is softened)
    uint ns = (friction_surface_constraint && friction_surface_constraint->useSlack()) ? ncp : 0;

    // QP Size: (nc x nj+nc*3)
    // Variable order: (qdd,f_ext,slack)
    QuadraticProgram& qp = hqp[0];
    qp.resize(nj+ncp*dim_contact+ns, total_eqs, total_ineqs, has_bounds);
    qp.A.setZero();
    qp.C.setZero();
    qp.lower_x.setConstant(-10000);   // bounds
    qp.upper_x.setConstant(+10000);   // bounds
    qp.lower_y.setZero(); // inequalities
    qp.upper_y.setZero(); // inequalities

    total_eqs = 0, total_ineqs = 0;
    for(uint i = 0; i < constraints.size(); i++) {
        Constraint::Type type = constraints[i]->type();
        size_t c_size = constraints[i]->size();

        // The constraint matrices may have less columns than the qp (e.g. no slack variables), so copy
        // them to the left block of the qp matrices and leave the remaining columns zero
        if(type == Constraint::bounds) {
            qp.lower_x.head(constraints[i]->lb().size()) = constraints[i]->lb(); // NOTE! Good only if a single bound task is admitted
            qp.upper_x.head(constraints[i]->ub().size()) = constraints[i]->ub();
        }
        else if (type == Constraint::equality) {
            qp.A.block(total_eqs, 0, c_size, constraints[i]->A().cols()) = constraints[i]->A();
            qp.b.segment(total_eqs, c_size) = constraints[i]->b();
            total_eqs += c_size;
        }
        else if (type == Constraint::inequality) {
            qp.C.block(total_ineqs, 0, c_size, constraints[i]->A().cols()) = constraints[i]->A();
            qp.lower_y.segment(total_ineqs, c_size) = constraints[i]->lb();
            qp.upper_y.segment(total_ineqs, c_size) = constraints[i]->ub();
            total_ineqs += c_size;
        }
    }

    // Slack variables must be positive: A*f <= s, s >= 0
    if(ns > 0)
        qp.lower_x.tail(ns).setZero();

    ///////// Tasks

    qp.H.setZero();
    qp.g.setZero();
    uint wrench_idx = 0;
    hqp.Wq = Eigen::VectorXd::Map(robot_model->getJointWeights().data(), robot_model->nj());
    for(uint i = 0; i < tasks.size(); i++){
        
        TaskPtr task = tasks[i];
        task->update();

        // If the activation value is zero, also set reference to zero. Activation is usually used to switch between different
        // task phases and we don't want to store the "old" reference value, in case we switch on the task again
        if(task->activation == 0)
           task->y_ref.setZero();

        for(int i = 0; i < task->A.rows(); i++){
            task->Aw.row(i) = task->weights(i) * task->A.row(i) * task->activation;
            task->y_ref(i) = task->y_ref(i) * task->weights(i) * task->activation;
        }

        for(int i = 0; i < task->A.cols(); i++)
            task->Aw.col(i) = hqp.Wq[i] * task->Aw.col(i);

        // Decide on which output variables the tasks are to be mapped: qdd or f_ext
        if(task->type == TaskType::contact_force || task->type == TaskType::contact_wrench){ // f_ext
            qp.H.block(nj+wrench_idx*dim_contact,nj+wrench_idx*dim_contact,dim_contact,dim_contact) += task->Aw.transpose()*task->Aw;
            qp.g.segment(nj+wrench_idx*dim_contact,dim_contact) -= task->Aw.transpose()*task->y_ref;
            wrench_idx++;
        }
        else{ // qdd
            qp.H.block(0,0,nj,nj) += task->Aw.transpose()*task->Aw;
            qp.g.segment(0,nj) -= task->Aw.transpose()*task->y_ref;
        }
    }
    qp.H.block(0,0,nj,nj).diagonal().array() += acceleration_penalty;
    qp.H.block(nj,nj, ncp*dim_contact, ncp*dim_contact).diagonal().array() += contact_wrench_penalty;
    if(ns > 0)
        qp.H.bottomRightCorner(ns,ns).diagonal().array() += friction_cone_slack_penalty;

    // Penalize the difference to the previous solver output: w*||x - x_prev||^2, which smoothes the solution over time.
    // Only applied if a previous solution of matching size exists and the contact configuration has not changed, since
    // the meaning of the wrench variables changes with the contacts
    if((acceleration_delta_penalty > 0 || wrench_delta_penalty > 0) &&
       solver_output.size() == qp.nq && !contactsHaveChanged(contacts, robot_model->getContacts())){
        qp.H.block(0,0,nj,nj).diagonal().array() += acceleration_delta_penalty;
        qp.g.segment(0,nj) -= acceleration_delta_penalty * solver_output.segment(0,nj);
        qp.H.block(nj,nj, ncp*dim_contact, ncp*dim_contact).diagonal().array() += wrench_delta_penalty;
        qp.g.segment(nj,ncp*dim_contact) -= wrench_delta_penalty * solver_output.segment(nj,ncp*dim_contact);
    }
    return hqp;
}

const types::JointCommand& AccelerationSceneReducedTSID::solve(const HierarchicalQP& hqp){

    // solve
    solver_output.resize(hqp[0].nq);
    bool allow_warm_start = !contactsHaveChanged(contacts, robot_model->getContacts());
    contacts = robot_model->getContacts();
    solver->solve(hqp, solver_output, allow_warm_start);

    // Convert solver output: Acceleration and torque
    uint nj = robot_model->nj();
    uint na = robot_model->na();
    uint nc = contacts.size();

    auto qdd_out = Eigen::Map<Eigen::VectorXd>(solver_output.data(), nj);
    auto fext_out = Eigen::Map<Eigen::VectorXd>(solver_output.data()+nj, dim_contact*nc);

    // computing torques from accelerations and forces (using last na equation from dynamic equations of motion)
    Eigen::VectorXd tau_out = robot_model->jointSpaceInertiaMatrix().bottomRows(na) * qdd_out;
    for(uint c = 0; c < nc; c++)
        tau_out += -robot_model->spaceJacobian(contacts[c].frame_id).topRows(dim_contact).transpose().bottomRows(na) * fext_out.segment(c*dim_contact,dim_contact);
    tau_out += robot_model->biasForces().bottomRows(na);

    for(uint i = 0; i < solver_output.size(); i++){
        if(std::isnan(solver_output[i])){
            throw std::runtime_error("Solver output is NaN");
        }
    }
    solver_output_joints.acceleration = qdd_out.tail(na);
    solver_output_joints.effort = tau_out; // tau_out does not include fb dofs.

//    std::cerr << "Acc:   " << qdd_out.transpose() << std::endl;
//    std::cerr << "Tau:   " << tau_out.transpose() << std::endl;
//    std::cerr << "F_ext: " << fext_out.transpose() << std::endl << std::endl;

    // Convert solver output: contact wrenches
    contact_wrenches.resize(nc);
    for(uint i = 0; i < nc; i++){
        contact_wrenches[i].force = fext_out.segment(i*dim_contact, 3);
        if(dim_contact == 6)
            contact_wrenches[i].torque = fext_out.segment(i*dim_contact+3, 3);
        else
            contact_wrenches[i].torque.setZero();
    }

    return solver_output_joints;
}
}
