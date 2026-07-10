#ifndef IKART_HARDWARE_INTERFACE__IKART_SYSTEM_HARDWARE_HPP_
#define IKART_HARDWARE_INTERFACE__IKART_SYSTEM_HARDWARE_HPP_

#include <memory>
#include <string>
#include <vector>
#include <thread>
#include <atomic>
#include <mutex>
#include <chrono>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace ikart_hardware_interface
{

class IKartSystemHardware : public hardware_interface::SystemInterface
{
public:
  IKartSystemHardware();
  virtual ~IKartSystemHardware();

  // ROS 2 hardware_interface Lifecycle methods
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  // Parametri di configurazione del robot iKart
  std::string can_interface_name_;
  int left_wheel_motor_id_;
  int right_wheel_motor_id_;
  double encoder_cpr_;           // Encoder counts per revolution
  double gear_ratio_;            // Rapporto di riduzione delle ruote
  double wheel_diameter_;        // Diametro ruota in metri

  // SocketCAN file descriptor e variabili di controllo
  int can_socket_fd_ = -1;
  std::atomic<bool> can_running_{false};
  std::thread can_receive_thread_;
  std::mutex can_mutex_;

  // Variabili di stato interne (vengono lette/scritte da ros2_control)
  // Indice 0: Sinistra, Indice 1: Destra
  std::vector<double> hw_commands_;
  std::vector<double> hw_positions_;
  std::vector<double> hw_velocities_;

  // Accumulatori interni per la conversione degli encoder
  double last_left_ticks_ = 0.0;
  double last_right_ticks_ = 0.0;
  bool first_left_read_ = true;
  bool first_right_read_ = true;

  // Se il bus CAN non fornisce ACK, il controller CAN può saturare la coda TX.
  // Applichiamo una breve pausa tra tentativi per evitare storm di errori/overrun.
  std::chrono::steady_clock::time_point can_tx_pause_until_{std::chrono::steady_clock::time_point::min()};

  // Funzioni utilitarie per la comunicazione SocketCAN
  bool init_can_socket();
  void close_can_socket();
  void receive_can_frames();
  bool send_can_frame(uint32_t id, uint8_t dlc, const uint8_t * data);

  // Metodi specifici del protocollo iCub CAN di iKart
  void send_speed_command(int motor_id, double speed_rad_sec);
  void request_encoder_data(int motor_id);
  void process_incoming_frame(uint32_t can_id, const uint8_t * data, uint8_t dlc);
  void enable_motor_control(int motor_id, bool enable);
};

}  // namespace ikart_hardware_interface

#endif  // IKART_HARDWARE_INTERFACE__IKART_SYSTEM_HARDWARE_HPP_
