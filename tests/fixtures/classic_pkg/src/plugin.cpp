// #include <gazebo/gazebo.hh> in a comment must be ignored
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>

namespace classic_pkg
{
class MyThing : public gazebo::ModelPlugin {};
GZ_REGISTER_MODEL_PLUGIN(MyThing)
}  // namespace classic_pkg
