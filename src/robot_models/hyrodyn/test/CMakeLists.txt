add_executable(test_robot_model_hyrodyn test_robot_model_hyrodyn.cpp ../../test/test_robot_model.cpp)
target_link_libraries(test_robot_model_hyrodyn
                      wbc-robot_models-hyrodyn
                      wbc-robot_models-pinocchio
                      Boost::unit_test_framework)

add_test(NAME test_robot_model_hyrodyn COMMAND test_robot_model_hyrodyn)
