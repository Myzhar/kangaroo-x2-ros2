////////////////////////////////////////////////////////////////////////////////
//  Copyright 2024 Walter Lucetti
//
//  Licensed under the Apache License, Version 2.0 (the "License");
//  you may not use this file except in compliance with the License.
//  You may obtain a copy of the License at
//
//      http://www.apache.org/licenses/LICENSE-2.0
//
//  Unless required by applicable law or agreed to in writing, software
//  distributed under the License is distributed on an "AS IS" BASIS,
//  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
//  See the License for the specific language governing permissions and
//  limitations under the License.
////////////////////////////////////////////////////////////////////////////////

#include "kangaroo_x2_component.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>

using std::placeholders::_1;

namespace kx2
{

const int QOS_QUEUE_SIZE = 10;
const double RAD2DEG = 180. / M_PI;
const int LOG_THROTTLE_MSEC = 1000;
const int64_t RESTART_INTERVAL_NSEC = 1000000000;  // Min interval between channel restarts
const double MAX_CMD_VEL_TIMEOUT_SEC = 3600.0;

namespace
{
int64_t steadyNowNsec()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch())
         .count();
}

// Convert a speed to the integer units used by the Kangaroo, rejecting values
// that cannot be represented (NaN, inf, out of the bit-packed range).
bool toKangarooSpeed(double value, int32_t & out)
{
  if (!std::isfinite(value)) {
    return false;
  }
  const double max_val = static_cast<double>(KANGAROO_BIT_PACKED_MAX_VALUE);
  out = static_cast<int32_t>(std::round(std::clamp(value, -max_val, max_val)));
  return true;
}
}  // namespace

KangarooX2Component::KangarooX2Component(const rclcpp::NodeOptions & options)
: nav2_util::LifecycleNode("kangaroo_x2", "", options), _diagUpdater(this)
{
  RCLCPP_INFO(get_logger(), "***********************************************");
  RCLCPP_INFO(get_logger(), " Kangaroo X2 Motor Control Lifecycle Component ");
  RCLCPP_INFO(get_logger(), "**********************************************");
  RCLCPP_INFO(get_logger(), " * namespace: %s", get_namespace());
  RCLCPP_INFO(get_logger(), " * node name: %s", get_name());
  RCLCPP_INFO(get_logger(), "**********************************************");
  RCLCPP_INFO(
    get_logger(),
    " + State: 'unconfigured [1]'. Use lifecycle commands "
    "to configure [1] or shutdown [5]");

  // ----> Diagnostic
  _diagUpdater.add(
    "Kangaroo X2 Motor Control Diagnostic", this,
    &KangarooX2Component::callback_updateDiagnostic);
  _diagUpdater.setHardwareID("Kangaroo X2 Motor Control");
  // <---- Diagnostic
}

KangarooX2Component::~KangarooX2Component()
{
  // Make sure that the motors are stopped and the thread is joined even if
  // the node is destroyed while active (a joinable std::thread in the
  // destructor would call std::terminate)
  releaseKangarooX2();
}

bool KangarooX2Component::initKangarooX2()
{
  RCLCPP_INFO(get_logger(), "*** Initialize Kangaroo x2 ***");

  // ----> Calculate diff drive coefficients
  if (!kx2::calculateDiffDriveUnits(
      _wheelRad_mm, _trackWidth_mm, _encLines,
      _gearRatio, _d_dist, _d_lines, _t_lines))
  {
    RCLCPP_ERROR(
      get_logger(),
      "Invalid differential drive units. Please check the 'diff_drive' and "
      "'encoder' parameters.");
    return false;
  }

  RCLCPP_INFO(
    get_logger(),
    " * Kangaroo x2 Configuration [Differential drive]: ");
  RCLCPP_INFO_STREAM(
    get_logger(),
    "   - [Drive channel] '" << _kxDriveChannel << "', UNITS : " << _d_dist << " mm = " << _d_lines <<
      " lines");
  RCLCPP_INFO_STREAM(
    get_logger(),
    "   - [Turn channel] '" << _kxTurnChannel << "', UNITS: " << 360 << "° = " << _t_lines <<
      " lines");
  // <---- Calculate diff drive coefficients

  return true;
}

nav2_util::CallbackReturn KangarooX2Component::on_configure(
  const lc::State & prev_state)
{
  RCLCPP_DEBUG_STREAM(
    get_logger(),
    "on_configure: " << prev_state.label() << " ["
                     << static_cast<int>(prev_state.id())
                     << "] -> Inactive");

  // Initialize parameters from yaml file
  try {
    if (!getParameters()) {
      return nav2_util::CallbackReturn::FAILURE;
    }
  } catch (const std::exception & ex) {
    // e.g. a parameter with the wrong type in the YAML file
    RCLCPP_ERROR_STREAM(get_logger(), "Error reading the parameters: " << ex.what());
    return nav2_util::CallbackReturn::FAILURE;
  }

  // Initialize Kangaroo x2
  if (!initKangarooX2()) {
    return nav2_util::CallbackReturn::FAILURE;
  }

  // ----> Initialize Avg Mean
  _avgMainThreadPeriod_sec =
    std::make_unique<tools::WinAvg>(static_cast<size_t>(std::ceil(_controlFreq)));
  // <---- Initialize Avg Mean

  RCLCPP_INFO(
    get_logger(),
    " + State: 'inactive [2]'. Use lifecycle commands to "
    "activate [3], cleanup [2] or shutdown "
    "[6]");
  return nav2_util::CallbackReturn::SUCCESS;
}

KangarooError KangarooX2Component::startChannel(
  KangarooChannel & channel, const char * ch_name,
  int32_t desired_units, int32_t machine_units)
{
  KangarooError err = channel.start();
  if (err != KANGAROO_NO_ERROR) {
    RCLCPP_ERROR_STREAM(
      get_logger(),
      "Error starting the " << ch_name << " channel: " << toString(err));
    return err;
  }
  RCLCPP_INFO_STREAM(
    get_logger(),
    " * Channel '" << channel.name() << "' started");

  // The units must be set after every start of the channel
  err = channel.units(desired_units, machine_units);
  if (err != KANGAROO_NO_ERROR) {
    RCLCPP_ERROR_STREAM(
      get_logger(),
      "Error setting " << ch_name << " units: " << toString(err));
    return err;
  }
  RCLCPP_INFO_STREAM(
    get_logger(),
    " * Channel '" << channel.name() << "' units set");

  return KANGAROO_NO_ERROR;
}

bool KangarooX2Component::activateKangarooX2()
{
  RCLCPP_INFO(get_logger(), "*** Activate Kangaroo x2 ***");

  // ----> Setup Communication
  LibSerial::BaudRate baud;
  switch (_baudrate) {
    case 9600:
      baud = LibSerial::BaudRate::BAUD_9600;
      break;
    case 19200:
      baud = LibSerial::BaudRate::BAUD_19200;
      break;
    case 38400:
      baud = LibSerial::BaudRate::BAUD_38400;
      break;
    case 57600:
      baud = LibSerial::BaudRate::BAUD_57600;
      break;
    case 115200:
      baud = LibSerial::BaudRate::BAUD_115200;
      break;
    default:
      RCLCPP_ERROR_STREAM(
        get_logger(),
        "Baudrate " << _baudrate
                    << " not valid. Please set a correct parameter value.");
      return false;
  }
  if (!_stream.openSerialPort(_serialPort, baud)) {
    RCLCPP_ERROR_STREAM(
      get_logger(),
      "Error opening serial port '" << _serialPort << "'!");
    return false;
  }
  // <---- Setup Communication

  // ----> Setup drive channels: Drive 'D', Turn 'T'
  _kx2Serial = std::make_unique<KangarooSerial>(_stream);
  _kx2ChDrive = std::make_unique<KangarooChannel>(
    *_kx2Serial, _kxDriveChannel,
    static_cast<uint8_t>(_kx2Address));
  _kx2ChTurn = std::make_unique<KangarooChannel>(
    *_kx2Serial, _kxTurnChannel,
    static_cast<uint8_t>(_kx2Address));

  // Without a finite timeout every transaction would retry forever if the
  // controller does not answer (unpowered, wrong address/channel, cable
  // unplugged), blocking the activation and the control thread for good.
  _kx2ChDrive->commandTimeout(_readTimeOut_msec);
  _kx2ChTurn->commandTimeout(_readTimeOut_msec);
  // <---- Setup drive channels: Drive 'D', Turn 'T'

  // ----> Start control channels and set units
  if (startChannel(
      *_kx2ChDrive, "DRIVE", static_cast<int32_t>(_d_dist),
      static_cast<int32_t>(_d_lines)) != KANGAROO_NO_ERROR)
  {
    return false;
  }

  if (startChannel(
      *_kx2ChTurn, "TURN", 360,
      static_cast<int32_t>(_t_lines)) != KANGAROO_NO_ERROR)
  {
    return false;
  }
  // <---- Start control channels and set units

  return true;
}

void KangarooX2Component::releaseKangarooX2()
{
  // Stop the control thread first: it is the only other user of the channels
  stopMainThread();

  // ----> Shutdown motors
  KangarooError d_err = KANGAROO_NO_ERROR;
  if (_kx2ChDrive) {
    d_err = _kx2ChDrive->powerDown();
    // "not started" is the expected state of a powered down channel
    if (d_err != KANGAROO_NO_ERROR && d_err != KANGAROO_NOT_STARTED) {
      RCLCPP_WARN_STREAM(
        get_logger(),
        " Drive channel powerdown error: " << toString(d_err));
    }
  }
  // Same link: if the controller did not answer, do not wait another timeout
  if (_kx2ChTurn && d_err != KANGAROO_TIMED_OUT) {
    KangarooError t_err = _kx2ChTurn->powerDown();
    // "not started" is the expected state of a powered down channel
    if (t_err != KANGAROO_NO_ERROR && t_err != KANGAROO_NOT_STARTED) {
      RCLCPP_WARN_STREAM(
        get_logger(),
        " Turn channel powerdown error: " << toString(t_err));
    }
  }
  // <---- Shutdown motors

  // ----> Close connection
  _kx2ChDrive.reset();
  _kx2ChTurn.reset();
  _kx2Serial.reset();
  _stream.close();
  // <---- Close connection

  resetSetpoints();
  _d_speed = 0.0;
  _t_speed = 0.0;
}

void KangarooX2Component::resetSetpoints()
{
  _d_speedSetpoint = 0;
  _t_speedSetpoint = 0;
  _lastCmdVelTime_nsec = steadyNowNsec();
}

nav2_util::CallbackReturn KangarooX2Component::on_activate(
  const lc::State & prev_state)
{
  RCLCPP_DEBUG_STREAM(
    get_logger(),
    "on_activate: " << prev_state.label() << " ["
                    << static_cast<int>(prev_state.id())
                    << "] -> Active");

  // Never resume the motion commanded before the last deactivation
  resetSetpoints();
  _driveErr = KANGAROO_NO_ERROR;
  _turnErr = KANGAROO_NO_ERROR;
  _cmdVelTimedOut = false;

  // TODO Activate publishers
  //_pub->on_activate();

  // Activate Kangaroo X2
  if (!activateKangarooX2()) {
    // Release what has been partially initialized (serial port, channels):
    // the node stays 'inactive' and the activation can be retried.
    releaseKangarooX2();
    return nav2_util::CallbackReturn::FAILURE;
  }

  // Start main thread
  startMainThread();

  // ----> Create subscribers
  rclcpp::QoS qos(QOS_QUEUE_SIZE);
  auto sub_opt = rclcpp::SubscriptionOptions();
  sub_opt.qos_overriding_options =
    rclcpp::QosOverridingOptions::with_default_policies();

  _cmdVelSub = create_subscription<geometry_msgs::msg::Twist>(
    "cmd_vel", qos,
    std::bind(&KangarooX2Component::cmd_vel_callback, this, _1), sub_opt);
  // <---- Create subscribers

  // create bond connection
  createBond();

  _diagUpdater.force_update();

  RCLCPP_INFO(
    get_logger(),
    " + State: 'active [3]'. Use lifecycle commands to "
    "deactivate [4] or shutdown [7]");
  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn KangarooX2Component::on_deactivate(
  const lc::State & prev_state)
{
  RCLCPP_DEBUG_STREAM(
    get_logger(),
    "on_deactivate: " << prev_state.label() << " ["
                      << static_cast<int>(prev_state.id())
                      << "] -> Inactive");

  // ----> Reset subscribers
  _cmdVelSub.reset();
  // <---- Reset subscribers

  // Dectivate publisher
  //_scanPub->on_deactivate();

  // Stop the thread, power down the motors and close the connection
  releaseKangarooX2();

  // destroy bond connection
  destroyBond();

  _diagUpdater.force_update();

  RCLCPP_INFO(
    get_logger(),
    " + State: 'inactive [2]'. Use lifecycle commands to "
    "activate [3], cleanup [2] or shutdown "
    "[6]");
  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn KangarooX2Component::on_cleanup(
  const lc::State & prev_state)
{
  RCLCPP_DEBUG_STREAM(
    get_logger(),
    "on_cleanup: " << prev_state.label() << " ["
                   << static_cast<int>(prev_state.id())
                   << "] -> Unconfigured");

  // ----> Destroy subscribers
  _cmdVelSub.reset();
  // <---- Destroy subscribers

  releaseKangarooX2();
  _avgMainThreadPeriod_sec.reset();

  _diagUpdater.force_update();

  RCLCPP_INFO(
    get_logger(),
    " + State: 'unconfigured [1]'. Use lifecycle commands "
    "to configure [1] or shutdown [5]");
  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn KangarooX2Component::on_shutdown(
  const lc::State & prev_state)
{
  RCLCPP_DEBUG_STREAM(
    get_logger(),
    "on_shutdown: " << prev_state.label() << " ["
                    << static_cast<int>(prev_state.id())
                    << "] -> Finalized");

  //_scanPub.reset();

  // The 'shutdown' transition can be triggered directly from the 'active'
  // state, without 'deactivate': stop the motors and release the port here too.
  _cmdVelSub.reset();
  releaseKangarooX2();
  destroyBond();

  _diagUpdater.force_update();

  RCLCPP_INFO_STREAM(
    get_logger(),
    " + State: 'finalized [4]'. Press Ctrl+C to kill...");
  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn KangarooX2Component::on_error(
  const lc::State & prev_state)
{
  RCLCPP_DEBUG_STREAM(
    get_logger(),
    "on_error: " << prev_state.label() << " ["
                 << static_cast<int>(prev_state.id())
                 << "] -> Finalized");

  // Errors can be raised while the motors are running: stop them.
  _cmdVelSub.reset();
  releaseKangarooX2();
  destroyBond();

  _diagUpdater.force_update();

  RCLCPP_INFO_STREAM(
    get_logger(),
    " + State: 'finalized [4]'. Press Ctrl+C to kill...");
  return nav2_util::CallbackReturn::FAILURE;
}

void KangarooX2Component::callback_updateDiagnostic(
  diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  // RCLCPP_DEBUG(get_logger(), "callback_updateDiagnostic");

  // ----> Lifecycle state
  auto state = this->get_current_state();

  std::stringstream ss;
  ss << "Lifecycle state: " << state.label() << " ["
     << static_cast<int>(state.id()) << "]";
  if (state.id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::WARN, ss.str());
    return;
  }

  stat.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, ss.str());
  // <---- Lifecycle state

  // ----> Main thread frequency
  if (_avgMainThreadPeriod_sec && _avgMainThreadPeriod_sec->size() > 0) {
    double freq = 1.0 / _avgMainThreadPeriod_sec->getAvg();
    double freq_perc = 100. * freq / _controlFreq;
    if (freq < 0.8 * _controlFreq) {
      stat.summary(
        diagnostic_msgs::msg::DiagnosticStatus::WARN,
        "Control frequency too low. Consider lowering the value of "
        "'general.control_freq'");
    }
    stat.addf(
      "Control thread", "Mean Frequency: %.1f Hz (%.1f%%)", freq,
      freq_perc);
  }
  // <---- Main thread frequency

  // ----> Communication / controller errors
  const auto d_err = static_cast<KangarooError>(_driveErr.load());
  const auto t_err = static_cast<KangarooError>(_turnErr.load());
  stat.add("Drive channel status", toString(d_err));
  stat.add("Turn channel status", toString(t_err));
  if (d_err != KANGAROO_NO_ERROR || t_err != KANGAROO_NO_ERROR) {
    stat.summary(
      diagnostic_msgs::msg::DiagnosticStatus::ERROR,
      "Kangaroo x2 error. Drive: " + toString(d_err) + " - Turn: " + toString(t_err));
  }

  if (_cmdVelTimedOut) {
    stat.add("cmd_vel", "timeout: robot stopped");
  } else {
    stat.add("cmd_vel", "OK");
  }
  // <---- Communication / controller errors

  // ----> Motor control
  // Note: `add` and not `addf`, the text must not be used as a format string
  ss = std::stringstream();
  ss << "Current: " << _d_speed.load()
     << " m/sec - SetPoint: " << (static_cast<double>(_d_speedSetpoint.load()) / 1000.)
     << " m/sec";
  stat.add("Drive speed", ss.str());
  ss = std::stringstream();
  ss << "Current: " << _t_speed.load() << " °/sec - SetPoint: " << _t_speedSetpoint.load()
     << " °/sec";
  stat.add("Turn speed", ss.str());
  // <---- Motor control
}

bool KangarooX2Component::getParameters()
{
  RCLCPP_INFO_STREAM(get_logger(), "****** NODE PARAMETERS ******");

  // DEBUG parameters
  getDebugParams();

  // COMMUNICATION parameters
  getCommParams();

  // MOTOR CONTROL parameters
  getControlParams();

  // ----> Validation
  bool ok = true;
  auto invalid = [this, &ok](const std::string & msg) {
      RCLCPP_ERROR_STREAM(get_logger(), "Invalid parameter: " << msg);
      ok = false;
    };

  if (!(_controlFreq > 0.0) || _controlFreq > 1000.0) {
    invalid("'general.control_freq' must be in (0, 1000] Hz");
  }
  if (!(_cmdVelTimeout_sec >= 0.0) || _cmdVelTimeout_sec > MAX_CMD_VEL_TIMEOUT_SEC) {
    invalid("'general.cmd_vel_timeout_sec' must be in [0, 3600] sec (0 disables the timeout)");
  }
  if (_serialPort.empty()) {
    invalid("'comm.serial_port' cannot be empty");
  }
  if (_readTimeOut_msec <= 0) {
    invalid("'comm.timeout_msec' must be > 0");
  }
  if (_kx2Address < 128 || _kx2Address > 135) {
    invalid("'comm.kx2_address' must be in [128, 135]");
  }
  if (_kxDriveChannel == '\0' || _kxTurnChannel == '\0') {
    invalid("'comm.kx2_drive_channel' and 'comm.kx2_turn_channel' must be a single character");
  }
  if (!(_wheelRad_mm > 0.0)) {
    invalid("'diff_drive.wheel_radius_mm' must be > 0");
  }
  if (!(_trackWidth_mm > 0.0)) {
    invalid("'diff_drive.track_width_mm' must be > 0");
  }
  if (_driveRamp <= 0 || _driveRamp > KANGAROO_BIT_PACKED_MAX_VALUE) {
    invalid("'diff_drive.max_drive_accel' must be > 0");
  }
  if (_turnRamp <= 0 || _turnRamp > KANGAROO_BIT_PACKED_MAX_VALUE) {
    invalid("'diff_drive.max_turn_accel' must be > 0");
  }
  if (_encLines <= 0) {
    invalid("'encoder.lines' must be > 0");
  }
  if (!(_gearRatio > 0.0)) {
    invalid("'encoder.gear_ratio' must be > 0");
  }
  // <---- Validation

  return ok;
}

template<typename T>
void KangarooX2Component::getParam(
  std::string paramName, T defValue, T & outVal,
  const std::string & description,
  bool read_only, std::string log_info)
{
  try {
    add_parameter(
      paramName, rclcpp::ParameterValue(defValue), description, "",
      read_only);
  } catch (const rclcpp::exceptions::ParameterAlreadyDeclaredException & ex) {
    RCLCPP_DEBUG_STREAM(get_logger(), "Exception: " << ex.what());
  }

  if (!get_parameter(paramName, outVal)) {
    RCLCPP_WARN_STREAM(
      get_logger(),
      "The parameter '"
        << paramName
        << "' is not available or is not valid, using the default value: "
        << defValue);
  }

  if (!log_info.empty()) {
    RCLCPP_INFO_STREAM(get_logger(), log_info << outVal);
  }
}

void KangarooX2Component::getParam(
  std::string paramName, int defValue, int & outVal,
  const nav2_util::LifecycleNode::integer_range & range,
  const std::string & description, bool read_only, std::string log_info)
{
  try {
    add_parameter(
      paramName, rclcpp::ParameterValue(defValue), range,
      description, "", read_only);
  } catch (const rclcpp::exceptions::ParameterAlreadyDeclaredException & ex) {
    RCLCPP_DEBUG_STREAM(get_logger(), "Exception: " << ex.what());
  }

  if (!get_parameter(paramName, outVal)) {
    RCLCPP_WARN_STREAM(
      get_logger(),
      "The parameter '"
        << paramName
        << "' is not available or is not valid, using the default value: "
        << defValue);
  }

  if (!log_info.empty()) {
    RCLCPP_INFO_STREAM(get_logger(), log_info << outVal);
  }
}

void KangarooX2Component::getParam(
  std::string paramName, double defValue, double & outVal,
  const nav2_util::LifecycleNode::floating_point_range & range,
  const std::string & description, bool read_only, std::string log_info)
{
  try {
    add_parameter(
      paramName, rclcpp::ParameterValue(defValue), range,
      description, "", read_only);
  } catch (const rclcpp::exceptions::ParameterAlreadyDeclaredException & ex) {
    RCLCPP_DEBUG_STREAM(get_logger(), "Exception: " << ex.what());
  }

  if (!get_parameter(paramName, outVal)) {
    RCLCPP_WARN_STREAM(
      get_logger(),
      "The parameter '"
        << paramName
        << "' is not available or is not valid, using the default value: "
        << defValue);
  }

  if (!log_info.empty()) {
    RCLCPP_INFO_STREAM(get_logger(), log_info << outVal);
  }
}

void KangarooX2Component::getDebugParams()
{
  // ----> Debug mode initialization from parameters
  getParam(
    "general.debug_mode", _debugMode, _debugMode,
    "Enable debug messages");
  if (_debugMode) {
    rcutils_ret_t res = rcutils_logging_set_logger_level(
      get_logger().get_name(), RCUTILS_LOG_SEVERITY_DEBUG);

    if (res != RCUTILS_RET_OK) {
      RCLCPP_INFO(get_logger(), "Error setting DEBUG level for logger");
    } else {
      RCLCPP_INFO(get_logger(), "*** Debug Mode enabled ***");
    }
  } else {
    rcutils_ret_t res = rcutils_logging_set_logger_level(
      get_logger().get_name(), RCUTILS_LOG_SEVERITY_INFO);

    if (res != RCUTILS_RET_OK) {
      RCLCPP_INFO(get_logger(), "Error setting INFO level for logger");
    }
  }

  RCLCPP_DEBUG(
    get_logger(), "[ROS2] Using RMW_IMPLEMENTATION = %s",
    rmw_get_implementation_identifier());
  // <---- Debug mode initialization from parameters

  getParam(
    "general.control_freq", _controlFreq, _controlFreq,
    "Frequency of the control thread [Hz]", true,
    " * Control frequency [Hz]: ");

  getParam(
    "general.cmd_vel_timeout_sec", _cmdVelTimeout_sec, _cmdVelTimeout_sec,
    "The robot is stopped if no 'cmd_vel' message is received for this "
    "time [sec]. 0 disables the timeout.",
    true, " * cmd_vel timeout [sec]: ");
}

void KangarooX2Component::getCommParams()
{
  RCLCPP_INFO(get_logger(), "+++ COMMUNICATION PARAMETERS +++");

  // ----> Communication
  getParam(
    "comm.serial_port", _serialPort, _serialPort,
    "Communication serial port path", true, " * Serial port: ");

  getParam(
    "comm.baudrate", _baudrate, _baudrate,
    "Communication serial port baudrate", true, " * Baudrate: ");

  getParam(
    "comm.timeout_msec", _readTimeOut_msec, _readTimeOut_msec,
    "Timeout of a single command sent to the Kangaroo x2 [msec]", true,
    " * Timeout [msec]: ");

  getParam(
    "comm.kx2_address", _kx2Address, _kx2Address,
    "Kangaroo x2 address. Use 'DEScribe' software to configure", true,
    " * Board address: ");

  std::string par_val(1, _kxDriveChannel);
  getParam(
    "comm.kx2_drive_channel", par_val, par_val,
    "Kangaroo x2 name of the drive channel. Use the 'DEScribe' sw to "
    "configure",
    true, " * Drive channel: ");
  _kxDriveChannel = par_val.size() == 1 ? par_val[0] : '\0';

  par_val = std::string(1, _kxTurnChannel);
  getParam(
    "comm.kx2_turn_channel", par_val, par_val,
    "Kangaroo x2 name of the turn channel. Use the 'DEScribe' sw to "
    "configure",
    true, " * Turn channel: ");
  _kxTurnChannel = par_val.size() == 1 ? par_val[0] : '\0';
  // <---- Communication
}

void KangarooX2Component::getControlParams()
{
  RCLCPP_INFO(get_logger(), "+++ MOTOR CONTROL PARAMETERS +++");

  // ----> Differential Drive
  getParam(
    "diff_drive.wheel_radius_mm", _wheelRad_mm, _wheelRad_mm,
    "Wheel radius in millimeters", true, " * Wheel radius [mm]: ");

  getParam(
    "diff_drive.track_width_mm", _trackWidth_mm, _trackWidth_mm,
    "Distance between the middle of the wheels in millimeters", true,
    " * Track Width [mm]: ");

  // Note: read-only, the value is used only when the node is configured
  getParam(
    "diff_drive.max_drive_accel", _driveRamp, _driveRamp,
    "Maximum drive acceleration [mm/s²]", true,
    " * Max Drive Accel. [mm/s²]: ");

  getParam(
    "diff_drive.max_turn_accel", _turnRamp, _turnRamp,
    "Maximum turn acceleration [°/s²]", true,
    " * Max Turn Accel. [°/s²]: ");
  // <---- Differential Drive

  // ----> Encoders and reduction
  getParam(
    "encoder.lines", _encLines, _encLines,
    "The counting feature of the encoder [Pulse per Round (PPR) or "
    "lines]. That is CPR/4 [Counts per Round]",
    true, " * Encoder lines [PPR]: ");

  getParam(
    "encoder.gear_ratio", _gearRatio, _gearRatio,
    "The gear ratio of the motor, according to where the encoder is "
    "placed.",
    true);
  RCLCPP_INFO_STREAM(get_logger(), " * Gear ratio: " << _gearRatio << ":1");
  // <---- Encoders and reduction
}

void KangarooX2Component::startMainThread()
{
  // Never overwrite a joinable thread (std::terminate)
  stopMainThread();

  // Reset the flag *before* starting the thread: resetting it inside the
  // thread could overwrite a stop request issued in the meantime.
  _threadStop = false;
  _mainThread = std::thread(&KangarooX2Component::mainThreadFunc, this);
}

void KangarooX2Component::stopMainThread()
{
  _threadStop = true;

  // Always join when joinable: the thread can also exit on its own (e.g. on
  // Ctrl+C), and destroying or overwriting a joinable std::thread calls
  // std::terminate.
  if (_mainThread.joinable() && _mainThread.get_id() != std::this_thread::get_id()) {
    RCLCPP_DEBUG(get_logger(), "Stopping main thread...");
    try {
      _mainThread.join();
      RCLCPP_DEBUG(get_logger(), "... stopped");
    } catch (std::system_error & e) {
      RCLCPP_WARN(get_logger(), "Main thread joining exception: %s", e.what());
    }
  }
}

KangarooError KangarooX2Component::controlChannel(
  KangarooChannel & channel, const char * ch_name, int32_t setpoint,
  int32_t ramp, int32_t desired_units, int32_t machine_units,
  double speed_scale, std::atomic<double> & speed_out,
  std::atomic<int> & err_out, int64_t & last_restart_nsec)
{
  KangarooError err =
    channel.setSpeed(setpoint, ramp, KANGAROO_MOVE_DEFAULT).status().error();

  // A serial timeout of the controller or a power cycle of the controller
  // leave the channel stopped until the next 'start': try to recover.
  // Control errors are not recovered automatically: they must be inspected.
  // Restart attempts are rate limited to avoid flooding the bus and the log.
  const int64_t now_nsec = steadyNowNsec();
  if ((err == KANGAROO_SERIAL_TIMEOUT || err == KANGAROO_NOT_STARTED) &&
    (now_nsec - last_restart_nsec) > RESTART_INTERVAL_NSEC)
  {
    last_restart_nsec = now_nsec;
    RCLCPP_WARN_STREAM(
      get_logger(),
      "Restarting the " << ch_name << " channel after error: " << toString(err));
    err = startChannel(channel, ch_name, desired_units, machine_units);
    if (err == KANGAROO_NO_ERROR) {
      err = channel.setSpeed(setpoint, ramp, KANGAROO_MOVE_DEFAULT).status().error();
    }
  }

  if (err == KANGAROO_NO_ERROR) {
    KangarooStatus status = channel.getSpeed();
    // Note: `valid()` is true also for library errors (e.g. timeout), whose
    // `value()` is the error code and not a speed
    if (status.valid() && status.ok()) {
      speed_out = static_cast<double>(status.value()) / speed_scale;
    } else {
      err = status.valid() ? status.error() : KANGAROO_INVALID_STATUS;
    }
  }

  if (err != KANGAROO_NO_ERROR) {
    RCLCPP_WARN_STREAM_THROTTLE(
      get_logger(), _steadyClock, LOG_THROTTLE_MSEC,
      "Error controlling the " << ch_name << " channel: " << toString(err));
  }

  err_out = err;
  return err;
}

void KangarooX2Component::mainThreadFunc()
{
  RCLCPP_DEBUG(get_logger(), "*** Main thread begin ***");

  using clock = std::chrono::steady_clock;

  // Use a monotonic clock for the loop timing: the node clock can be the
  // simulation time, or jump.
  const auto thread_period = std::chrono::duration_cast<clock::duration>(
    std::chrono::duration<double>(1.0 / _controlFreq));
  const int64_t cmd_vel_timeout_nsec =
    static_cast<int64_t>(_cmdVelTimeout_sec * 1e9);

  auto next_cycle = clock::now();
  auto last_cycle = next_cycle;
  int64_t d_last_restart_nsec = 0;
  int64_t t_last_restart_nsec = 0;

  while (true) {
    // ----> Interruption check
    if (!rclcpp::ok()) {
      RCLCPP_DEBUG(get_logger(), "Ctrl+C received: stopping main thread");
      // Do not leave the robot moving with the last setpoint
      _kx2ChDrive->setSpeed(0, _driveRamp, KANGAROO_MOVE_DEFAULT);
      _kx2ChTurn->setSpeed(0, _turnRamp, KANGAROO_MOVE_DEFAULT);
      break;
    }

    if (_threadStop) {
      RCLCPP_DEBUG(get_logger(), "Main thread stopped");
      break;
    }
    // <---- Interruption check

    // ----> cmd_vel watchdog
    const int64_t last_cmd_nsec = _lastCmdVelTime_nsec.load();
    int32_t d_setpoint = _d_speedSetpoint.load();
    int32_t t_setpoint = _t_speedSetpoint.load();

    bool timed_out = cmd_vel_timeout_nsec > 0 &&
      (steadyNowNsec() - last_cmd_nsec) > cmd_vel_timeout_nsec;
    if (timed_out) {
      if (!_cmdVelTimedOut && (d_setpoint != 0 || t_setpoint != 0)) {
        RCLCPP_WARN(
          get_logger(),
          "No 'cmd_vel' received for more than %.2f sec: stopping the robot",
          _cmdVelTimeout_sec);
      }
      d_setpoint = 0;
      t_setpoint = 0;
    }
    _cmdVelTimedOut = timed_out;
    // <---- cmd_vel watchdog

    // ----> Set and read velocities
    KangarooError d_err = controlChannel(
      *_kx2ChDrive, "DRIVE", d_setpoint, _driveRamp,
      static_cast<int32_t>(_d_dist), static_cast<int32_t>(_d_lines), 1000.,
      _d_speed, _driveErr, d_last_restart_nsec);

    // If the controller does not answer, do not wait for another timeout on
    // the second channel: retry at the next cycle.
    if (d_err != KANGAROO_TIMED_OUT) {
      controlChannel(
        *_kx2ChTurn, "TURN", t_setpoint, _turnRamp,
        360, static_cast<int32_t>(_t_lines), 1.,
        _t_speed, _turnErr, t_last_restart_nsec);
    }

    RCLCPP_DEBUG_STREAM(
      get_logger(),
      " * Drive speed: " << _d_speed.load() << " m/sec");
    RCLCPP_DEBUG_STREAM(
      get_logger(),
      " * Turn speed: " << _t_speed.load() << " °/sec");
    // <---- Set and read velocities

    // ----> Thread sleep
    next_cycle += thread_period;
    auto now = clock::now();
    if (next_cycle < now) {
      // Overrun: do not try to catch up with a burst of cycles
      next_cycle = now;
    }
    std::this_thread::sleep_until(next_cycle);
    // <---- Thread sleep

    // ----> Thread frequency statistics
    now = clock::now();
    double freq_elapsed_sec = std::chrono::duration<double>(now - last_cycle).count();
    last_cycle = now;
    if (_avgMainThreadPeriod_sec) {
      _avgMainThreadPeriod_sec->addValue(freq_elapsed_sec);
    }
    RCLCPP_DEBUG_STREAM(
      get_logger(), " * Thread frequency:"
        << 1.0 / freq_elapsed_sec << " Hz");
    // <---- Thread frequency statistics
  }

  RCLCPP_DEBUG(get_logger(), "*** Main thread end ***");
}

void KangarooX2Component::cmd_vel_callback(
  const geometry_msgs::msg::Twist::SharedPtr msg)
{
  RCLCPP_DEBUG(get_logger(), "*** cmd_vel_callback ***");

  int32_t d_setpoint = 0;
  int32_t t_setpoint = 0;
  if (!toKangarooSpeed(msg->linear.x * 1000., d_setpoint) ||
    !toKangarooSpeed(msg->angular.z * RAD2DEG, t_setpoint))
  {
    RCLCPP_WARN_THROTTLE(
      get_logger(), _steadyClock, LOG_THROTTLE_MSEC,
      "Received a 'cmd_vel' message with invalid values (NaN or inf): ignored");
    return;
  }

  _d_speedSetpoint = d_setpoint;
  _t_speedSetpoint = t_setpoint;
  // Written last: the control thread reads the timestamp first
  _lastCmdVelTime_nsec = steadyNowNsec();

  RCLCPP_DEBUG_STREAM(
    get_logger(), " * New Setpoint: " << d_setpoint
                                      << " mm/sec - "
                                      << t_setpoint << "deg/sec");
}

}  // namespace kx2

#include <rclcpp_components/register_node_macro.hpp>  // NOLINT
RCLCPP_COMPONENTS_REGISTER_NODE(kx2::KangarooX2Component)
