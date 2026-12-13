cmake_minimum_required(VERSION 3.8)
project(custom_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# 같은 인터페이스 정의에서 서버와 클라이언트가 가져올 메시지 및 서비스 타입을 생성한다.
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Num.msg"
  "srv/AddTwoInts.srv"
  "msg/RobotPose.msg"
  "srv/MoveRobot.srv"
)

ament_package()
