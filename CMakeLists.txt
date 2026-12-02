cmake_minimum_required(VERSION 3.8)
project(open_piper_description)
find_package(ament_cmake REQUIRED)

# Everything required by the conversion tools and model mesh URIs is local.
install(DIRECTORY launch urdf config rviz scripts meshes vendor docs img tests
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
  PATTERN ".pytest_cache" EXCLUDE)
install(FILES README.md GLOSSARY.md LICENSE THIRD_PARTY.md
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  ament_add_pytest_test(open_piper_models tests/test_open_piper.py
    PYTHON_EXECUTABLE "${Python3_EXECUTABLE}"
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
    ENV PYTHONDONTWRITEBYTECODE=1
    TIMEOUT 120)
endif()
ament_package()
