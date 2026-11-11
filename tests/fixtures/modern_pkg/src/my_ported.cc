#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>

namespace my_pkg
{
class MyPorted : public gz::sim::System, public gz::sim::ISystemConfigure {};
}  // namespace my_pkg

GZ_ADD_PLUGIN(
  my_pkg::MyPorted,
  gz::sim::System,
  my_pkg::MyPorted::ISystemConfigure)
