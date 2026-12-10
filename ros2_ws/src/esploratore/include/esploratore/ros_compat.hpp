// Strato di compatibilita' ROS1 -> ROS2 per il codice di EPIC (scritto per ROS1 Noetic).
//
// EPIC usa l'API di ROS1 in ~360 punti, quasi tutti tempo (ros::Time::now, ros::Duration),
// registro (ROS_INFO...), parametri e pubblicatori dei marker di RViz. Invece di riscrivere gli
// algoritmi, qui si ricostruisce quel pezzo di API sopra rclcpp, con UN nodo per processo
// (ros_compat::nodo(), impostato nel main). A mano restano solo il cablaggio con lo stack
// (ingressi, uscite, via, atterraggio) e le poche cose senza equivalente diretto.
//
// Scelte:
//  - tempo: l'orologio del nodo, quindi quello simulato con use_sim_time (come ros::Time in ROS1);
//  - nomi dei parametri: "a/b" di ROS1 diventa "a.b" (in ROS2 '/' non e' ammesso);
//  - topic: quelli assoluti ("/planning/trajectory") diventano relativi al namespace del drone
//    (/drone_N/planning/trajectory), cosi' piu' droni non si parlano addosso. Chi ha bisogno di
//    un topic davvero assoluto lo crea con rclcpp, non da qui;
//  - timer: sull'orologio del nodo (simulato), come in ROS1;
//  - callback uno alla volta, come con lo spinner di ROS1, anche col giro globale in un thread suo
//    (BloccoNodo, qui sotto).
#pragma once

#include <rclcpp/rclcpp.hpp>

#include <builtin_interfaces/msg/duration.hpp>
#include <builtin_interfaces/msg/time.hpp>
#include <c2x_msgs/msg/poly_traj.hpp>
#include <c2x_msgs/msg/position_command.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/color_rgba.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/int32.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <esploratore/cronometro.hpp>

#include <atomic>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>

namespace ros_compat {

// Il nodo del processo: lo imposta il main prima di costruire qualunque modulo di EPIC.
inline rclcpp::Node::SharedPtr& nodo() {
  static rclcpp::Node::SharedPtr n;
  return n;
}

// BLOCCO DEL NODO (10 dicembre 2026). In ROS1 i callback di EPIC giravano uno alla volta (spinner a
// un thread) e il codice lo presuppone: mappa, grafo, frontiere, foto e giro sono condivisi senza
// protezione. Il giro globale ora gira in un thread suo (FastExplorationFSM::cicloGiro), perche'
// sulla Jetson Orin Nano durava fino a 0.9 s e intanto il nodo non ripianificava ne' aggiornava la
// mappa. Ogni callback prende questo blocco: quelli creati da qui (subscribe, createTimer) da
// soli, quelli creati con rclcpp o message_filters con un BloccoNodo all'inizio. Il giro lo prende
// a fasi e fra una e l'altra lo lascia a chi aspetta (cediBloccoNodo): un callback aspetta al
// massimo una fase del giro. Il tempo d'attesa dei callback va nel cronometro come "attesa".
struct StatoBloccoNodo {
  std::mutex m;
  std::atomic<int> in_attesa{0};
};

inline StatoBloccoNodo& statoBloccoNodo() {
  static StatoBloccoNodo s;
  return s;
}

class BloccoNodo {
 public:
  BloccoNodo() {
    auto& s = statoBloccoNodo();
    if (s.m.try_lock()) return;
    ++s.in_attesa;
    {
      cronometro::Misura m("attesa");
      s.m.lock();
    }
    --s.in_attesa;
  }
  ~BloccoNodo() { statoBloccoNodo().m.unlock(); }
  BloccoNodo(const BloccoNodo&) = delete;
  BloccoNodo& operator=(const BloccoNodo&) = delete;
};

// Per il thread del giro, fra una fase e l'altra: lascia il blocco, aspetta che il callback in
// attesa l'abbia preso (il mutex non garantisce chi lo riprende per primo) e torna in coda.
inline void cediBloccoNodo(std::unique_lock<std::mutex>& l) {
  auto& s = statoBloccoNodo();
  l.unlock();
  for (int i = 0; i < 100000 && s.in_attesa.load() > 0; ++i) std::this_thread::yield();
  cronometro::Misura m("giro.attesa");
  l.lock();
}

inline rclcpp::Logger logger() {
  return nodo() ? nodo()->get_logger() : rclcpp::get_logger("esploratore");
}

inline rclcpp::Clock& orologio() {
  static rclcpp::Clock di_riserva(RCL_STEADY_TIME);
  return nodo() ? *nodo()->get_clock() : di_riserva;
}

// Nomi di ROS1 -> ROS2: "~/a/b" o "a/b" -> "a.b" per i parametri, "/a/b" -> "a/b" per i topic.
inline std::string nome_parametro(std::string n) {
  if (n.rfind("~/", 0) == 0) n = n.substr(2);
  while (!n.empty() && n.front() == '/') n.erase(n.begin());
  for (auto& c : n)
    if (c == '/') c = '.';
  return n;
}

inline std::string nome_topic(std::string n) {
  if (n.rfind("~/", 0) == 0) n = n.substr(2);
  while (!n.empty() && n.front() == '/') n.erase(n.begin());
  return n;
}

}  // namespace ros_compat

namespace ros {

class Duration {
 public:
  Duration() = default;
  explicit Duration(double s) : s_(s) {}
  Duration(int32_t sec, int32_t nsec) : s_(sec + nsec * 1e-9) {}
  Duration(const builtin_interfaces::msg::Duration& d) : s_(d.sec + d.nanosec * 1e-9) {}
  Duration(const rclcpp::Duration& d) : s_(d.seconds()) {}

  double toSec() const { return s_; }
  int64_t toNSec() const { return static_cast<int64_t>(std::llround(s_ * 1e9)); }
  // Come in ROS1: sull'orologio del nodo (simulato con use_sim_time).
  bool sleep() const {
    if (s_ <= 0.0) return true;
    return ros_compat::orologio().sleep_for(rclcpp::Duration::from_seconds(s_));
  }
  operator builtin_interfaces::msg::Duration() const {
    return rclcpp::Duration::from_seconds(s_);
  }
  operator rclcpp::Duration() const { return rclcpp::Duration::from_seconds(s_); }

  Duration operator+(const Duration& o) const { return Duration(s_ + o.s_); }
  Duration operator-(const Duration& o) const { return Duration(s_ - o.s_); }
  Duration operator*(double k) const { return Duration(s_ * k); }
  Duration& operator+=(const Duration& o) { s_ += o.s_; return *this; }
  Duration& operator-=(const Duration& o) { s_ -= o.s_; return *this; }
  bool operator<(const Duration& o) const { return s_ < o.s_; }
  bool operator>(const Duration& o) const { return s_ > o.s_; }
  bool operator<=(const Duration& o) const { return s_ <= o.s_; }
  bool operator>=(const Duration& o) const { return s_ >= o.s_; }
  bool operator==(const Duration& o) const { return s_ == o.s_; }
  bool operator!=(const Duration& o) const { return s_ != o.s_; }

 private:
  double s_ = 0.0;
};

class Time {
 public:
  Time() = default;
  explicit Time(double s) : ns_(static_cast<int64_t>(std::llround(s * 1e9))) {}
  Time(uint32_t sec, uint32_t nsec) : ns_(int64_t(sec) * 1000000000LL + nsec) {}
  Time(const builtin_interfaces::msg::Time& t) : ns_(int64_t(t.sec) * 1000000000LL + t.nanosec) {}
  Time(const rclcpp::Time& t) : ns_(t.nanoseconds()) {}

  static Time now() { return Time(ros_compat::orologio().now()); }

  double toSec() const { return ns_ * 1e-9; }
  int64_t toNSec() const { return ns_; }
  bool isZero() const { return ns_ == 0; }
  Time& fromSec(double s) { ns_ = static_cast<int64_t>(std::llround(s * 1e9)); return *this; }

  operator builtin_interfaces::msg::Time() const {
    builtin_interfaces::msg::Time t;
    t.sec = static_cast<int32_t>(ns_ / 1000000000LL);
    t.nanosec = static_cast<uint32_t>(ns_ % 1000000000LL);
    return t;
  }
  operator rclcpp::Time() const {
    return rclcpp::Time(ns_, ros_compat::orologio().get_clock_type());
  }

  Duration operator-(const Time& o) const { return Duration((ns_ - o.ns_) * 1e-9); }
  Time operator+(const Duration& d) const { Time t; t.ns_ = ns_ + d.toNSec(); return t; }
  Time operator-(const Duration& d) const { Time t; t.ns_ = ns_ - d.toNSec(); return t; }
  Time& operator+=(const Duration& d) { ns_ += d.toNSec(); return *this; }
  bool operator<(const Time& o) const { return ns_ < o.ns_; }
  bool operator>(const Time& o) const { return ns_ > o.ns_; }
  bool operator<=(const Time& o) const { return ns_ <= o.ns_; }
  bool operator>=(const Time& o) const { return ns_ >= o.ns_; }
  bool operator==(const Time& o) const { return ns_ == o.ns_; }
  bool operator!=(const Time& o) const { return ns_ != o.ns_; }

 private:
  int64_t ns_ = 0;
};

// TEMPO DI PARETE per i limiti di tempo del CALCOLO (ricerche A* e sul grafo). ros::Time e' l'orologio
// del nodo, simulato con use_sim_time: avanza a scatti di qualche millisecondo (passo della
// simulazione) da un altro thread, e non misura il calcolo. Con ros::Time le ricerche di EPIC coi
// limiti di 0.3-2 ms fallivano per "tempo scaduto" ogni volta che durante il calcolo arrivava uno
// scatto dell'orologio, piu' spesso proprio le ricerche lunghe (1 dicembre 2026): punti di vista
// "irraggiungibili" e collegamenti del grafo mancanti a caso. In MARSIM l'orologio era quello di
// parete.
class WallDuration {
 public:
  explicit WallDuration(double s = 0.0) : s_(s) {}
  double toSec() const { return s_; }

 private:
  double s_ = 0.0;
};

class WallTime {
 public:
  static WallTime now() {
    WallTime t;
    t.ns_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::steady_clock::now().time_since_epoch()).count();
    return t;
  }
  double toSec() const { return ns_ * 1e-9; }
  WallDuration operator-(const WallTime& o) const { return WallDuration((ns_ - o.ns_) * 1e-9); }

 private:
  int64_t ns_ = 0;
};

inline bool ok() { return rclcpp::ok(); }
inline void spinOnce() {
  if (ros_compat::nodo()) rclcpp::spin_some(ros_compat::nodo());
}

struct TimerEvent {
  Time current_real, current_expected, last_real, last_expected;
};

class Timer {
 public:
  Timer() = default;
  explicit Timer(rclcpp::TimerBase::SharedPtr t) : t_(std::move(t)) {}
  void stop() { if (t_) t_->cancel(); }
  void start() { if (t_) t_->reset(); }
  bool hasPending() const { return t_ && !t_->is_canceled(); }

 private:
  rclcpp::TimerBase::SharedPtr t_;
};

class Publisher {
 public:
  Publisher() = default;
  template <class M>
  void publish(const M& m) const {
    if (pub_) std::static_pointer_cast<rclcpp::Publisher<M>>(pub_)->publish(m);
  }
  template <class M>
  void publish(const std::shared_ptr<M>& m) const { if (m) publish(*m); }
  uint32_t getNumSubscribers() const { return conta_ ? static_cast<uint32_t>(conta_()) : 0; }
  std::string getTopic() const { return topic_; }

  std::shared_ptr<void> pub_;
  std::function<size_t()> conta_;
  std::string topic_;
};

class Subscriber {
 public:
  Subscriber() = default;
  explicit Subscriber(std::shared_ptr<void> s) : s_(std::move(s)) {}
  void shutdown() { s_.reset(); }

 private:
  std::shared_ptr<void> s_;
};

struct TransportHints {
  TransportHints& tcpNoDelay(bool = true) { return *this; }
};

namespace detail {

template <class T>
bool converti(const rclcpp::Parameter& p, T& v) {
  using rclcpp::ParameterType;
  if constexpr (std::is_same_v<T, bool>) {
    if (p.get_type() != ParameterType::PARAMETER_BOOL) return false;
    v = p.as_bool();
    return true;
  } else if constexpr (std::is_arithmetic_v<T>) {
    if (p.get_type() == ParameterType::PARAMETER_DOUBLE) { v = static_cast<T>(p.as_double()); return true; }
    if (p.get_type() == ParameterType::PARAMETER_INTEGER) { v = static_cast<T>(p.as_int()); return true; }
    if (p.get_type() == ParameterType::PARAMETER_BOOL) { v = static_cast<T>(p.as_bool()); return true; }
    return false;
  } else if constexpr (std::is_same_v<T, std::string>) {
    if (p.get_type() != ParameterType::PARAMETER_STRING) return false;
    v = p.as_string();
    return true;
  } else if constexpr (std::is_same_v<T, std::vector<double>> || std::is_same_v<T, std::vector<float>> ||
                       std::is_same_v<T, std::vector<int>>) {
    using E = typename T::value_type;
    v.clear();
    if (p.get_type() == ParameterType::PARAMETER_DOUBLE_ARRAY) {
      for (double x : p.as_double_array()) v.push_back(static_cast<E>(x));
      return true;
    }
    if (p.get_type() == ParameterType::PARAMETER_INTEGER_ARRAY) {
      for (int64_t x : p.as_integer_array()) v.push_back(static_cast<E>(x));
      return true;
    }
    return false;
  } else {
    static_assert(sizeof(T) == 0, "tipo di parametro non gestito da ros_compat");
    return false;
  }
}

}  // namespace detail

class NodeHandle {
 public:
  NodeHandle() = default;
  explicit NodeHandle(const std::string& /*ns*/) {}
  NodeHandle(const NodeHandle& /*genitore*/, const std::string& /*ns*/) {}

  template <class T>
  bool getParam(const std::string& nome, T& v) const {
    auto& n = ros_compat::nodo();
    const std::string k = ros_compat::nome_parametro(nome);
    if (!n->has_parameter(k)) {
      rcl_interfaces::msg::ParameterDescriptor d;
      d.dynamic_typing = true;
      n->declare_parameter(k, rclcpp::ParameterValue{}, d);
    }
    rclcpp::Parameter p;
    if (!n->get_parameter(k, p) || p.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET) return false;
    if (!detail::converti(p, v)) {
      RCLCPP_ERROR(n->get_logger(), "parametro %s: tipo %s non convertibile", k.c_str(),
                   rclcpp::to_string(p.get_type()).c_str());
      return false;
    }
    return true;
  }

  template <class T, class D>
  void param(const std::string& nome, T& v, const D& predefinito) const {
    if (!getParam(nome, v)) v = static_cast<T>(predefinito);
  }

  template <class T>
  T param(const std::string& nome, const T& predefinito) const {
    T v;
    param(nome, v, predefinito);
    return v;
  }

  template <class M>
  Publisher advertise(const std::string& topic, uint32_t coda, bool latch = false) const {
    auto& n = ros_compat::nodo();
    rclcpp::QoS qos(rclcpp::KeepLast(std::max<uint32_t>(coda, 1)));
    if (latch) qos.transient_local();
    auto p = n->create_publisher<M>(ros_compat::nome_topic(topic), qos);
    Publisher out;
    out.pub_ = p;
    out.conta_ = [p]() { return p->get_subscription_count(); };
    out.topic_ = p->get_topic_name();
    return out;
  }

  template <class M, class C>
  Subscriber subscribe(const std::string& topic, uint32_t coda,
                       void (C::*fp)(const std::shared_ptr<const M>&), C* obj,
                       const TransportHints& = TransportHints()) const {
    auto& n = ros_compat::nodo();
    auto s = n->create_subscription<M>(
        ros_compat::nome_topic(topic), rclcpp::QoS(rclcpp::KeepLast(std::max<uint32_t>(coda, 1))),
        [obj, fp](typename M::ConstSharedPtr m) {
          ros_compat::BloccoNodo blocco;
          (obj->*fp)(m);
        });
    return Subscriber(s);
  }

  template <class C>
  Timer createTimer(const Duration& periodo, void (C::*fp)(const TimerEvent&), C* obj,
                    bool oneshot = false, bool autostart = true) const {
    auto& n = ros_compat::nodo();
    auto timer = std::make_shared<rclcpp::TimerBase::SharedPtr>();
    auto t = rclcpp::create_timer(
        n, n->get_clock(), rclcpp::Duration::from_seconds(periodo.toSec()),
        [obj, fp, oneshot, timer]() {
          ros_compat::BloccoNodo blocco;
          TimerEvent e;
          e.current_real = e.current_expected = Time::now();
          (obj->*fp)(e);
          if (oneshot && *timer) (*timer)->cancel();
        });
    *timer = t;
    if (!autostart) t->cancel();
    return Timer(t);
  }
};

}  // namespace ros

// ------------------------------------------------------------------ registro
#define ROS_DEBUG(...) RCLCPP_DEBUG(ros_compat::logger(), __VA_ARGS__)
#define ROS_INFO(...) RCLCPP_INFO(ros_compat::logger(), __VA_ARGS__)
#define ROS_WARN(...) RCLCPP_WARN(ros_compat::logger(), __VA_ARGS__)
#define ROS_ERROR(...) RCLCPP_ERROR(ros_compat::logger(), __VA_ARGS__)
#define ROS_DEBUG_STREAM(x) RCLCPP_DEBUG_STREAM(ros_compat::logger(), x)
#define ROS_INFO_STREAM(x) RCLCPP_INFO_STREAM(ros_compat::logger(), x)
#define ROS_WARN_STREAM(x) RCLCPP_WARN_STREAM(ros_compat::logger(), x)
#define ROS_ERROR_STREAM(x) RCLCPP_ERROR_STREAM(ros_compat::logger(), x)
#define ROS_INFO_ONCE(...) RCLCPP_INFO_ONCE(ros_compat::logger(), __VA_ARGS__)
#define ROS_WARN_ONCE(...) RCLCPP_WARN_ONCE(ros_compat::logger(), __VA_ARGS__)
#define ROS_ERROR_ONCE(...) RCLCPP_ERROR_ONCE(ros_compat::logger(), __VA_ARGS__)
#define ROS_INFO_THROTTLE(periodo, ...) \
  RCLCPP_INFO_THROTTLE(ros_compat::logger(), ros_compat::orologio(), int((periodo) * 1000), __VA_ARGS__)
#define ROS_WARN_THROTTLE(periodo, ...) \
  RCLCPP_WARN_THROTTLE(ros_compat::logger(), ros_compat::orologio(), int((periodo) * 1000), __VA_ARGS__)
#define ROS_ERROR_THROTTLE(periodo, ...) \
  RCLCPP_ERROR_THROTTLE(ros_compat::logger(), ros_compat::orologio(), int((periodo) * 1000), __VA_ARGS__)
#define ROS_INFO_STREAM_THROTTLE(periodo, x) \
  RCLCPP_INFO_STREAM_THROTTLE(ros_compat::logger(), ros_compat::orologio(), int((periodo) * 1000), x)
#define ROS_WARN_STREAM_THROTTLE(periodo, x) \
  RCLCPP_WARN_STREAM_THROTTLE(ros_compat::logger(), ros_compat::orologio(), int((periodo) * 1000), x)
#define ROS_ASSERT(c) assert(c)

// ------------------------------------------------------------------ tipi di messaggio
// Nomi di ROS1 (pacchetto::Tipo, pacchetto::TipoConstPtr) sui tipi di ROS2 (pacchetto::msg::Tipo).
namespace std_msgs {
using Empty = msg::Empty;
using EmptyPtr = msg::Empty::SharedPtr;
using EmptyConstPtr = msg::Empty::ConstSharedPtr;
using Bool = msg::Bool;
using Int32 = msg::Int32;
using Float32 = msg::Float32;
using Float64 = msg::Float64;
using ColorRGBA = msg::ColorRGBA;
}  // namespace std_msgs
namespace geometry_msgs {
using Point = msg::Point;
using Pose = msg::Pose;
using PoseStamped = msg::PoseStamped;
using PoseStampedConstPtr = msg::PoseStamped::ConstSharedPtr;
using Quaternion = msg::Quaternion;
using Vector3 = msg::Vector3;
}  // namespace geometry_msgs
namespace sensor_msgs {
using PointCloud2 = msg::PointCloud2;
using PointCloud2ConstPtr = msg::PointCloud2::ConstSharedPtr;
using BatteryState = msg::BatteryState;
using BatteryStateConstPtr = msg::BatteryState::ConstSharedPtr;
}  // namespace sensor_msgs
namespace nav_msgs {
using Odometry = msg::Odometry;
using OdometryConstPtr = msg::Odometry::ConstSharedPtr;
using Path = msg::Path;
using PathConstPtr = msg::Path::ConstSharedPtr;
}  // namespace nav_msgs
namespace visualization_msgs {
using Marker = msg::Marker;
using MarkerArray = msg::MarkerArray;
}  // namespace visualization_msgs
// Messaggi di EPIC: la traiettoria (traj_utils/PolyTraj) sta in c2x_msgs, il riferimento di volo
// (quadrotor_msgs/PositionCommand) e' il PositionCommand del ponte dei comandi.
namespace traj_utils {
using PolyTraj = c2x_msgs::msg::PolyTraj;
using PolyTrajPtr = c2x_msgs::msg::PolyTraj::SharedPtr;
using PolyTrajConstPtr = c2x_msgs::msg::PolyTraj::ConstSharedPtr;
}  // namespace traj_utils
namespace quadrotor_msgs {
using PositionCommand = c2x_msgs::msg::PositionCommand;
}  // namespace quadrotor_msgs

// ------------------------------------------------------------------ tf (solo cio' che usa EPIC)
namespace tf {
inline double getYaw(const geometry_msgs::msg::Quaternion& q) {
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}
struct Quaternion {
  double x = 0.0, y = 0.0, z = 0.0, w = 1.0;
};
inline void quaternionMsgToTF(const geometry_msgs::msg::Quaternion& m, Quaternion& q) {
  q.x = m.x; q.y = m.y; q.z = m.z; q.w = m.w;
}
// Solo getRPY, la conversione che usa EPIC (rollio, beccheggio, imbardata ZYX come in tf).
class Matrix3x3 {
 public:
  explicit Matrix3x3(const Quaternion& q) : q_(q) {}
  void getRPY(double& rollio, double& beccheggio, double& imbardata) const {
    const double w = q_.w, x = q_.x, y = q_.y, z = q_.z;
    rollio = std::atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y));
    const double s = 2.0 * (w * y - z * x);
    beccheggio = std::abs(s) >= 1.0 ? std::copysign(M_PI / 2.0, s) : std::asin(s);
    imbardata = std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
  }

 private:
  Quaternion q_;
};
}  // namespace tf
