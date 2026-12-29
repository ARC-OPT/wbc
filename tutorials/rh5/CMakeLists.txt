add_executable(rh5_single_leg rh5_single_leg.cpp)
target_link_libraries(rh5_single_leg
                      wbc-solvers-qpoases
                      wbc-controllers
                      wbc-scenes-velocity_qp
                      wbc-robot_models-pinocchio)

add_executable(rh5_legs_floating_base rh5_legs_floating_base.cpp)
target_link_libraries(rh5_legs_floating_base
                      wbc-solvers-qpoases
                      wbc-scenes-velocity_qp
                      wbc-controllers
                      wbc-robot_models-pinocchio)

add_executable(rh5_full rh5_full.cpp)
target_link_libraries(rh5_full
                      wbc-solvers-qpoases
                      wbc-scenes-acceleration_reduced_tsid
                      wbc-controllers
                      wbc-robot_models-pinocchio)

if(ROBOT_MODEL_HYRODYN)
   add_executable(rh5_single_leg_hybrid rh5_single_leg_hybrid.cpp)
   target_link_libraries(rh5_single_leg_hybrid
                         wbc-solvers-qpoases
                         wbc-scenes-velocity_qp
                         wbc-controllers
                         wbc-robot_models-pinocchio
                         wbc-robot_models-hyrodyn)
   add_executable(rh5_full_hybrid rh5_full_hybrid.cpp)
   target_link_libraries(rh5_full_hybrid
                         wbc-solvers-qpoases
                         wbc-scenes-acceleration_reduced_tsid
                         wbc-controllers
                         wbc-robot_models-hyrodyn) 
endif()                        

