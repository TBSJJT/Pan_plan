cmake_minimum_required(VERSION 3.8)
project(pan_description)

find_package(ament_cmake REQUIRED)

# 安装后的 Xacro 包含路径依赖模型目录结构。
install(DIRECTORY launch urdf
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
)
install(FILES LICENSE DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  # 自动执行版权、格式和 XML 等 ROS 2 标准检查。
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
