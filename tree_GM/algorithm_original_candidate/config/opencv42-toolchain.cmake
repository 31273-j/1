# 仅选择候选目录中的依赖，不修改系统头文件、库或算法源码。
get_filename_component(CANDIDATE_OPENCV42_ROOT "${CMAKE_CURRENT_LIST_DIR}/../dependencies/opencv-4.2" ABSOLUTE)
set(CMAKE_C_COMPILER /usr/bin/cc)
set(CMAKE_CXX_COMPILER /usr/bin/c++)
# 系统 cv_bridge 导出 /usr/include/opencv4（板端为4.5）；优先使用匹配4.2库的头文件。
# 使用编译器参数，避免子包覆盖 CMAKE_CXX_FLAGS 后丢失依赖选择。
set(CMAKE_CXX_COMPILER_ARG1 "-I${CANDIDATE_OPENCV42_ROOT}/usr/include/opencv4")
# 上游先查找 OpenCV 3，再回退到 4；回退查找也必须优先使用候选依赖。
list(PREPEND CMAKE_PREFIX_PATH "${CANDIDATE_OPENCV42_ROOT}/usr")
# catkin 消息生成仍须能找到 ROS Noetic 的 geometry_msgs 等已安装包。
list(APPEND CMAKE_PREFIX_PATH "/opt/ros/noetic")
set(OpenCV_DIR "${CANDIDATE_OPENCV42_ROOT}/usr/lib/aarch64-linux-gnu/cmake/opencv4" CACHE PATH "Candidate OpenCV 4.2" FORCE)
