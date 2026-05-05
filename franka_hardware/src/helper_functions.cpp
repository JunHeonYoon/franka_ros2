#include <franka_hardware/helper_functions.hpp>
// A dump of functions that are used by both hardware and multi_hardware interfaces.
namespace franka_hardware {
bool all_of_element_has_string(std::vector<std::string> vec, std::string content){
  if(vec.size() == 0){
    return false;
  }
  return std::all_of(
        vec.begin(), vec.end(),
        [&](std::string elem) { return elem.find(content) != std::string::npos; });
  
}
int check_command_mode_type(std::vector<std::string> interfaces){
  if(interfaces.empty()){
    return 0;
  }
  // Detect by interface type (part after '/') to support both old and new naming
  auto get_type = [](const std::string& s) {
    auto pos = s.rfind('/');
    return (pos != std::string::npos) ? s.substr(pos + 1) : s;
  };
  bool all_cartesian = std::all_of(interfaces.begin(), interfaces.end(), [&](const std::string& s) {
    std::string t = get_type(s);
    return t == "cartesian_velocity" || t == "cartesian_pose_command" || t == "elbow_command";
  });
  bool all_joint = std::all_of(interfaces.begin(), interfaces.end(), [&](const std::string& s) {
    std::string t = get_type(s);
    return t == "effort" || t == "position" || t == "velocity";
  });
  if(all_joint)     return 1;
  if(all_cartesian) return 2;
  return -1;
}
}