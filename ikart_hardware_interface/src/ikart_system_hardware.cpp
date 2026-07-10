#include "ikart_hardware_interface/ikart_system_hardware.hpp"

#include <sys/socket.h>
#include <sys/ioctl.h>
#include <net/if.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <unistd.h>
#include <fcntl.h>
#include <cstring>
#include <cerrno>
#include <cmath>

#include <chrono>
#include <string>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"

namespace ikart_hardware_interface
{

// Definizioni delle classi di messaggi CAN iCub/iKart
constexpr uint8_t CLASS_CONTROL_MOVE = 0x01;
constexpr uint8_t CLASS_CONTROL_SET  = 0x02;
constexpr uint8_t CLASS_PERIODIC     = 0x03;

// Sotto-comandi per CLASS_CONTROL_SET
constexpr uint8_t CMD_SET_MOTOR_STATE = 0x04;
constexpr uint8_t STATE_IDLE           = 0x00;
constexpr uint8_t STATE_RUN            = 0x01;

// Sotto-comandi per CLASS_CONTROL_MOVE
constexpr uint8_t CMD_SET_SPEED        = 0x10;

IKartSystemHardware::IKartSystemHardware()
{
}

IKartSystemHardware::~IKartSystemHardware()
{
  close_can_socket();
}

hardware_interface::CallbackReturn IKartSystemHardware::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (hardware_interface::SystemInterface::on_init(params) != hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Lettura dei parametri dall'URDF (ros2_control)
  can_interface_name_ = info_.hardware_parameters.count("can_interface") ? 
    info_.hardware_parameters.at("can_interface") : "can0";

  left_wheel_motor_id_ = info_.hardware_parameters.count("left_wheel_motor_id") ? 
    std::stoi(info_.hardware_parameters.at("left_wheel_motor_id")) : 1;

  right_wheel_motor_id_ = info_.hardware_parameters.count("right_wheel_motor_id") ? 
    std::stoi(info_.hardware_parameters.at("right_wheel_motor_id")) : 2;

  encoder_cpr_ = info_.hardware_parameters.count("encoder_cpr") ? 
    std::stod(info_.hardware_parameters.at("encoder_cpr")) : 4096.0;

  gear_ratio_ = info_.hardware_parameters.count("gear_ratio") ? 
    std::stod(info_.hardware_parameters.at("gear_ratio")) : 1.0;

  wheel_diameter_ = info_.hardware_parameters.count("wheel_diameter") ? 
    std::stod(info_.hardware_parameters.at("wheel_diameter")) : 0.2;

  RCLCPP_INFO(rclcpp::get_logger("IKartSystemHardware"),
    "Parametri caricati: Interfaccia CAN: %s, ID Sinistro: %d, ID Destro: %d, Encoder CPR: %.1f, Gear Ratio: %.2f, Diametro Ruote: %.3f m",
    can_interface_name_.c_str(), left_wheel_motor_id_, right_wheel_motor_id_, encoder_cpr_, gear_ratio_, wheel_diameter_);

  // Prepariamo i vettori dei comandi e degli stati
  // [0] = left_wheel, [1] = right_wheel
  hw_commands_.resize(info_.joints.size(), 0.0);
  hw_positions_.resize(info_.joints.size(), 0.0);
  hw_velocities_.resize(info_.joints.size(), 0.0);

  // Validazione dei giunti definiti nell'URDF
  for (const auto & joint : info_.joints)
  {
    if (joint.command_interfaces.size() != 1)
    {
      RCLCPP_FATAL(rclcpp::get_logger("IKartSystemHardware"),
        "Il giunto %s deve avere esattamente 1 interfaccia di comando", joint.name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (joint.command_interfaces[0].name != hardware_interface::HW_IF_VELOCITY)
    {
      RCLCPP_FATAL(rclcpp::get_logger("IKartSystemHardware"),
        "L'interfaccia di comando per il giunto %s deve essere di tipo 'velocity'", joint.name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (joint.state_interfaces.size() != 2)
    {
      RCLCPP_FATAL(rclcpp::get_logger("IKartSystemHardware"),
        "Il giunto %s deve avere esattamente 2 interfacce di stato", joint.name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (joint.state_interfaces[0].name != hardware_interface::HW_IF_POSITION)
    {
      RCLCPP_FATAL(rclcpp::get_logger("IKartSystemHardware"),
        "La prima interfaccia di stato per il giunto %s deve essere di tipo 'position'", joint.name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (joint.state_interfaces[1].name != hardware_interface::HW_IF_VELOCITY)
    {
      RCLCPP_FATAL(rclcpp::get_logger("IKartSystemHardware"),
        "La seconda interfaccia di stato per il giunto %s deve essere di tipo 'velocity'", joint.name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> IKartSystemHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  for (size_t i = 0; i < info_.joints.size(); ++i)
  {
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_positions_[i]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_velocities_[i]));
  }
  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> IKartSystemHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  for (size_t i = 0; i < info_.joints.size(); ++i)
  {
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_commands_[i]));
  }
  return command_interfaces;
}

hardware_interface::CallbackReturn IKartSystemHardware::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(rclcpp::get_logger("IKartSystemHardware"), "Configurazione in corso...");
  
  if (!init_can_socket())
  {
    RCLCPP_ERROR(rclcpp::get_logger("IKartSystemHardware"), "Inizializzazione SocketCAN fallita.");
    return hardware_interface::CallbackReturn::FAILURE;
  }

  RCLCPP_INFO(rclcpp::get_logger("IKartSystemHardware"), "SocketCAN %s inizializzato con successo.", can_interface_name_.c_str());
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn IKartSystemHardware::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(rclcpp::get_logger("IKartSystemHardware"), "Attivazione hardware...");

  // Reset delle variabili di accumulo stato
  first_left_read_ = true;
  first_right_read_ = true;
  hw_commands_[0] = 0.0;
  hw_commands_[1] = 0.0;
  hw_positions_[0] = 0.0;
  hw_positions_[1] = 0.0;
  hw_velocities_[0] = 0.0;
  hw_velocities_[1] = 0.0;

  // Avvia il thread di ricezione SocketCAN
  can_running_ = true;
  can_receive_thread_ = std::thread(&IKartSystemHardware::receive_can_frames, this);

  // Metti i driver dei motori in modalità RUN (funzionamento attivo)
  enable_motor_control(left_wheel_motor_id_, true);
  enable_motor_control(right_wheel_motor_id_, true);

  RCLCPP_INFO(rclcpp::get_logger("IKartSystemHardware"), "Motori iKart abilitati (RUN State).");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn IKartSystemHardware::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(rclcpp::get_logger("IKartSystemHardware"), "Disattivazione hardware...");

  // Mettere a 0 i comandi interni
  hw_commands_[0] = 0.0;
  hw_commands_[1] = 0.0;

  // Invia comando di velocità nulla ai motori per arrestarli
  send_speed_command(left_wheel_motor_id_, 0.0);
  send_speed_command(right_wheel_motor_id_, 0.0);

  // Metti i motori in modalità IDLE (interfaccia di potenza disattivata)
  enable_motor_control(left_wheel_motor_id_, false);
  enable_motor_control(right_wheel_motor_id_, false);

  // Arresta il thread di ricezione CAN
  can_running_ = false;
  if (can_receive_thread_.joinable())
  {
    can_receive_thread_.join();
  }

  RCLCPP_INFO(rclcpp::get_logger("IKartSystemHardware"), "Motori iKart in IDLE.");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type IKartSystemHardware::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  // Le letture degli encoder avvengono asincronamente tramite il thread SocketCAN,
  // che aggiorna hw_positions_ e hw_velocities_ in modo protetto da mutex.
  // Qui possiamo opzionalmente inviare un polling se le schede non sono in modalità broadcast.
  // Nel protocollo iCub, le schede inviano spontaneamente messaggi periodici di broadcast (broadcast rate generico, es. 10ms).
  // Se non sono in broadcast, interroghiamo la scheda.
  
  std::lock_guard<std::mutex> lock(can_mutex_);
  
  // Opzionale: polliamo lo stato delle posizioni se necessario
  // request_encoder_data(left_wheel_motor_id_);
  // request_encoder_data(right_wheel_motor_id_);

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type IKartSystemHardware::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  if (std::chrono::steady_clock::now() < can_tx_pause_until_)
  {
    return hardware_interface::return_type::OK;
  }

  // Applica i comandi di velocità calcolati dal controller ros2_control (es. diff_drive_controller)
  // hw_commands_[0] = velocità giunto sinistro (rad/s)
  // hw_commands_[1] = velocità giunto destro (rad/s)

  send_speed_command(left_wheel_motor_id_, hw_commands_[0]);
  send_speed_command(right_wheel_motor_id_, hw_commands_[1]);

  return hardware_interface::return_type::OK;
}

// -------------------------------------------------------------
// FUNZIONI SOCKETCAN E DI PROTOCOLLO
// -------------------------------------------------------------

bool IKartSystemHardware::init_can_socket()
{
  struct sockaddr_can addr;
  struct ifreq ifr;

  // Apertura del socket RAW CAN
  can_socket_fd_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (can_socket_fd_ < 0)
  {
    RCLCPP_ERROR(rclcpp::get_logger("IKartSystemHardware"), "Errore nella creazione del socket CAN.");
    return false;
  }

  // Risoluzione dell'indice dell'interfaccia di rete (es. can0)
  std::strncpy(ifr.ifr_name, can_interface_name_.c_str(), IFNAMSIZ - 1);
  if (ioctl(can_socket_fd_, SIOCGIFINDEX, &ifr) < 0)
  {
    RCLCPP_ERROR(rclcpp::get_logger("IKartSystemHardware"), "Errore ioctl nell'ottenere l'indice per %s.", can_interface_name_.c_str());
    close(can_socket_fd_);
    can_socket_fd_ = -1;
    return false;
  }

  // Bind del socket all'interfaccia CAN
  std::memset(&addr, 0, sizeof(addr));
  addr.can_family = AF_CAN;
  addr.can_ifindex = ifr.ifr_ifindex;

  if (bind(can_socket_fd_, (struct sockaddr *)&addr, sizeof(addr)) < 0)
  {
    RCLCPP_ERROR(rclcpp::get_logger("IKartSystemHardware"), "Errore bind sul socket CAN.");
    close(can_socket_fd_);
    can_socket_fd_ = -1;
    return false;
  }

  // Configura il socket come non-blocking o con timeout per evitare blocchi infiniti
  struct timeval tv;
  tv.tv_sec = 0;
  tv.tv_usec = 100000; // 100ms timeout
  setsockopt(can_socket_fd_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

  return true;
}

void IKartSystemHardware::close_can_socket()
{
  if (can_socket_fd_ >= 0)
  {
    close(can_socket_fd_);
    can_socket_fd_ = -1;
  }
}

bool IKartSystemHardware::send_can_frame(uint32_t id, uint8_t dlc, const uint8_t * data)
{
  if (can_socket_fd_ < 0)
  {
    RCLCPP_ERROR(rclcpp::get_logger("IKartSystemHardware"),
      "Socket CAN non valido durante invio frame (ID: 0x%X).", id);
    return false;
  }

  struct can_frame frame;
  frame.can_id = id & CAN_EFF_MASK; // Usa l'ID CAN standard o esteso
  frame.can_dlc = dlc;
  std::memcpy(frame.data, data, dlc);

  // Invia sul bus CAN
  ssize_t bytes_sent = ::write(can_socket_fd_, &frame, sizeof(struct can_frame));
  if (bytes_sent != sizeof(struct can_frame))
  {
    int err = errno;

    if (err == ENOBUFS)
    {
      // In assenza di ACK il controller CAN può saturare la coda TX.
      // Evitiamo di inondare il bus/log e lasciamo il tempo al controller di recuperare.
      can_tx_pause_until_ = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
      static rclcpp::Clock steady_clock(RCL_STEADY_TIME);
      RCLCPP_WARN_THROTTLE(
        rclcpp::get_logger("IKartSystemHardware"), steady_clock, 2000,
        "TX CAN saturo (errno=ENOBUFS). Probabile assenza ACK sul bus; sospendo invio per 100ms.");
    }
    else
    {
      RCLCPP_ERROR(rclcpp::get_logger("IKartSystemHardware"),
        "Invia del frame CAN fallito (ID: 0x%X, bytes_sent=%zd, errno=%d: %s).",
        id, bytes_sent, err, std::strerror(err));
    }
    return false;
  }

  can_tx_pause_until_ = std::chrono::steady_clock::time_point::min();
  return true;
}

void IKartSystemHardware::receive_can_frames()
{
  struct can_frame frame;
  RCLCPP_INFO(rclcpp::get_logger("IKartSystemHardware"), "Thread di ricezione CAN avviato.");

  while (can_running_)
  {
    ssize_t nbytes = ::read(can_socket_fd_, &frame, sizeof(struct can_frame));
    if (nbytes < 0)
    {
      // Timeout del socket o interruzione, continua il ciclo
      continue;
    }

    if (nbytes < (ssize_t)sizeof(struct can_frame))
    {
      RCLCPP_WARN(rclcpp::get_logger("IKartSystemHardware"), "Ricevuto un pacchetto CAN incompleto.");
      continue;
    }

    // Filtra ed elabora solo i messaggi adatti alle nostre schede
    process_incoming_frame(frame.can_id, frame.data, frame.can_dlc);
  }

  RCLCPP_INFO(rclcpp::get_logger("IKartSystemHardware"), "Thread di ricezione CAN arrestato.");
}

void IKartSystemHardware::process_incoming_frame(uint32_t can_id, const uint8_t * data, uint8_t dlc)
{
  // Estrai Message Class e Board ID dall'ID CAN standard a 11 bit
  // Protocollo iCub standard: CAN_ID = (msg_class << 8) | board_id
  uint8_t msg_class = (can_id >> 8) & 0x0F;
  uint8_t board_id = can_id & 0xFF;

  // Gestione dei messaggi periodici di broadcast (CLASS_PERIODIC) che inviano i dati degli encoder
  if (msg_class == CLASS_PERIODIC && dlc >= 4)
  {
    std::lock_guard<std::mutex> lock(can_mutex_);

    // Unione per fare il parsing dei frame CAN contenenti valori interi a 32 bit
    int32_t raw_encoder_ticks;
    std::memcpy(&raw_encoder_ticks, data, 4);

    // Mappiamo i dati sulla ruota sinistra o destra a seconda del board_id
    int wheels_idx = -1;
    if (board_id == left_wheel_motor_id_)
    {
      wheels_idx = 0;
      double current_ticks = static_cast<double>(raw_encoder_ticks);
      if (first_left_read_)
      {
        last_left_ticks_ = current_ticks;
        first_left_read_ = false;
      }
      
      // Calcola il delta per l'accumulo di posizione (gestendo possibili wrap-around se presenti)
      double delta_ticks = current_ticks - last_left_ticks_;
      last_left_ticks_ = current_ticks;

      // Converti i ticks in radianti
      // Ticks -> Giri Ruota: delta_ticks / (encoder_cpr * gear_ratio)
      // Giri Ruota -> Radianti: * 2 * M_PI
      double delta_rad = (delta_ticks / (encoder_cpr_ * gear_ratio_)) * 2.0 * M_PI;
      hw_positions_[0] += delta_rad;

      // Velocità in radianti al secondo se trasmessa o stimata
      if (dlc >= 6)
      {
        int16_t raw_speed;
        std::memcpy(&raw_speed, data + 4, 2);
        // Conversione da velocità raw del firmware iCub (es: tick/ms o scale) a rad/s
        hw_velocities_[0] = (static_cast<double>(raw_speed) / (encoder_cpr_ * gear_ratio_)) * 2.0 * M_PI * 1000.0;
      }
    }
    else if (board_id == right_wheel_motor_id_)
    {
      wheels_idx = 1;
      double current_ticks = static_cast<double>(raw_encoder_ticks);
      if (first_right_read_)
      {
        last_right_ticks_ = current_ticks;
        first_right_read_ = false;
      }

      double delta_ticks = current_ticks - last_right_ticks_;
      last_right_ticks_ = current_ticks;

      double delta_rad = (delta_ticks / (encoder_cpr_ * gear_ratio_)) * 2.0 * M_PI;
      // Nota: Potresti dover invertire la direzione della ruota destra a seconda del telaio meccanico
      hw_positions_[1] += delta_rad;

      if (dlc >= 6)
      {
        int16_t raw_speed;
        std::memcpy(&raw_speed, data + 4, 2);
        hw_velocities_[1] = (static_cast<double>(raw_speed) / (encoder_cpr_ * gear_ratio_)) * 2.0 * M_PI * 1000.0;
      }
    }
  }
}

void IKartSystemHardware::enable_motor_control(int motor_id, bool enable)
{
  // Costruisci il comando di abilitazione (CLASS_CONTROL_SET) per mandare in idle/run
  // ID = (CLASS_CONTROL_SET << 8) | motor_id
  uint32_t id = (CLASS_CONTROL_SET << 8) | motor_id;
  uint8_t data[8] = {0};

  data[0] = CMD_SET_MOTOR_STATE;
  data[1] = enable ? STATE_RUN : STATE_IDLE;

  send_can_frame(id, 2, data);
}

void IKartSystemHardware::send_speed_command(int motor_id, double speed_rad_sec)
{
  // Converte rps in velocità per il firmware della scheda iCub:
  // rps -> Giri Ruota al secondo -> ticks d'encoder al secondo.
  // Nel firmware, spesso la velocità desiderata si esprime in ticks per millisecondo o in gradi/secondo.
  // Convertiamo in gradi/secondo (g/s) che è una scala tipica per i blocchi di PID delle schede iCub:
  double speed_deg_sec = speed_rad_sec * (180.0 / M_PI);

  // In alcune versioni, la velocità è scritta come float a 32 bit nel payload
  uint32_t id = (CLASS_CONTROL_MOVE << 8) | motor_id;
  uint8_t data[8] = {0};

  data[0] = CMD_SET_SPEED;
  
  // Scrittura float a 32 bit nel payload CAN (standard IEEE 754)
  float speed_f32 = static_cast<float>(speed_deg_sec);
  std::memcpy(data + 4, &speed_f32, sizeof(float));

  send_can_frame(id, 8, data);
}

void IKartSystemHardware::request_encoder_data(int motor_id)
{
  // Interrogazione manuale tramite frame CAN di servizio (polling)
  // ID: (CLASS_REG_REQUEST) o simile. Nel protocollo iCub, per effettuare polling
  // si invia un frame CAN vuoto con la classe opportuna, per risvegliare la trasmissione immediata.
}

}  // namespace ikart_hardware_interface

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
  ikart_hardware_interface::IKartSystemHardware, hardware_interface::SystemInterface)
