#ifndef ALLEGRO_HAND_CONTROLLER__ALLEGRO_HAND_CONTROLLER_HPP_
#define ALLEGRO_HAND_CONTROLLER__ALLEGRO_HAND_CONTROLLER_HPP_

#include "controller_interface/controller_interface.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace allegro_hand_controller
{
class AllegroHandController : public controller_interface::ControllerInterface
{
public:
  AllegroHandController();

  controller_interface::return_type on_init(const std::string & controller_name) override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::return_type update() override;

private:
  std::vector<hardware_interface::LoanedCommandInterface> command_interfaces_;
  std::vector<hardware_interface::LoanedStateInterface> state_interfaces_;
};

}  // namespace allegro_hand_controller

#endif  // ALLEGRO_HAND_CONTROLLER__ALLEGRO_HAND_CONTROLLER_HPP_
